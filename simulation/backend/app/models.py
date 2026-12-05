from __future__ import annotations

import json
import logging
import re
import time
from pathlib import Path
from typing import Optional

from pydantic import BaseModel, Field

log = logging.getLogger(__name__)

META_FILE = "meta.json"
CONFIG_FILE = "config.json"


class Hyperparams(BaseModel):
    """PPO hyperparameters."""

    learning_rate: float = 3e-4
    n_steps: int = 1024
    batch_size: int = 512
    n_epochs: int = 10
    gamma: float = 0.99
    gae_lambda: float = 0.95
    clip_range: float = 0.2
    ent_coef: float = 0.01
    vf_coef: float = 0.5
    max_grad_norm: float = 0.5


class StopSpec(BaseModel):
    kind: str = "steps"
    value: float = 200_000


class ResumeRef(BaseModel):
    run: str
    checkpoint: str


class ModelConfig(BaseModel):
    """Everything needed to train one model version."""

    name: str = "model"
    version: str = "1"
    algo: str = "ppo"
    algo_params: dict[str, float | int | str] = Field(default_factory=dict)
    stage: str = "FULL_TRAINING"
    full_training_split: Optional[list[float]] = None
    n_envs: int = 16
    seed: int = 0
    domain_rand: bool = True
    stop: Optional[StopSpec] = None
    hyperparams: Hyperparams = Field(default_factory=Hyperparams)
    net_arch: list[int] = Field(default_factory=lambda: [64, 64])
    reward_weights: dict[str, float] = Field(default_factory=dict)
    reward_profile: str = "pws"
    save_step_checkpoints: bool = False
    resume_from: Optional[ResumeRef] = None
    group: Optional[str] = None


_SAFE = re.compile(r"[^A-Za-z0-9._-]+")


def sanitize_segment(text: str) -> str:
    """Collapse anything unsafe in a single path segment to ``_`` (no separators, no parent refs)."""
    cleaned = _SAFE.sub("_", (text or "").strip()).strip("._-")
    return cleaned or "model"


def run_name_for(name: str, version: str) -> str:
    """Filesystem run name for a (name, version) pair — a single safe segment."""
    return f"{sanitize_segment(name)}_v{sanitize_segment(version)}"


def infer_group(name: str | None, algo: str | None) -> str | None:
    """Group of a run that predates the explicit ``group`` field."""
    if not name or not algo:
        return None
    suffix = f"-{algo}"
    if name.endswith(suffix) and len(name) > len(suffix):
        return name[: -len(suffix)]
    return None


def _meta_path(ckpt_root: Path, run: str) -> Path:
    return ckpt_root / run / META_FILE


def read_meta(ckpt_root: Path, run: str) -> dict | None:
    path = _meta_path(ckpt_root, run)
    try:
        if path.is_file():
            return json.loads(path.read_text())
    except Exception:  # noqa: BLE001
        log.warning("Could not read meta for run %s", run)
    return None


def write_meta(ckpt_root: Path, run: str, meta: dict) -> None:
    """Merge ``meta`` into the run's existing metadata and persist it."""
    run_dir = ckpt_root / run
    try:
        run_dir.mkdir(parents=True, exist_ok=True)
        current = read_meta(ckpt_root, run) or {}
        current.update(meta)
        (run_dir / META_FILE).write_text(json.dumps(current, indent=2))
    except Exception as exc:  # noqa: BLE001
        log.warning("Could not write meta for run %s: %s", run, exc)


def write_config(ckpt_root: Path, run: str, config: dict) -> Path:
    run_dir = ckpt_root / run
    run_dir.mkdir(parents=True, exist_ok=True)
    path = run_dir / CONFIG_FILE
    path.write_text(json.dumps(config, indent=2))
    return path


def best_eval(runs_root: Path, run: str) -> float | None:
    """Best mean eval return from SB3's ``runs/<run>/evaluations.npz`` if present."""
    path = runs_root / run / "evaluations.npz"
    if not path.is_file():
        return None
    try:
        import numpy as np

        with np.load(path) as data:
            results = data["results"]
            if results.size == 0:
                return None
            return float(results.mean(axis=1).max())
    except Exception:  # noqa: BLE001
        return None


def _checkpoint_entries(run_dir: Path) -> list[dict]:
    entries = []
    for f in sorted(run_dir.glob("*.zip")):
        try:
            st = f.stat()
            entries.append({"file": f.name, "size": st.st_size, "mtime": st.st_mtime})
        except OSError:
            continue
    return entries


def model_record(ckpt_root: Path, runs_root: Path, run: str) -> dict | None:
    """Build one enriched model record for a run dir, or ``None`` if it has no checkpoints."""
    run_dir = ckpt_root / run
    checkpoints = _checkpoint_entries(run_dir)
    if not checkpoints:
        return None

    meta = read_meta(ckpt_root, run)
    try:
        created_at = run_dir.stat().st_mtime
    except OSError:
        created_at = None

    if meta is None:
        record = {
            "run": run,
            "name": run,
            "version": None,
            "stage": run.split("_seed")[0] if "_seed" in run else None,
            "status": "legacy",
            "created_at": created_at,
            "created_by": None,
            "has_meta": False,
            "algo": None,
            "group": None,
            "group_inferred": False,
        }
    else:
        cfg = meta.get("config") or {}
        algo = cfg.get("algo") or meta.get("algo")
        explicit = meta.get("group") or cfg.get("group")
        group = explicit or infer_group(meta.get("name", run), algo)
        record = {
            "run": run,
            "name": meta.get("name", run),
            "version": meta.get("version"),
            "stage": meta.get("config", {}).get("stage") or meta.get("stage"),
            "status": meta.get("status"),
            "created_at": meta.get("created_at", created_at),
            "created_by": meta.get("created_by"),
            "timesteps_trained": meta.get("timesteps_trained"),
            "parent": meta.get("parent"),
            "config": meta.get("config"),
            "has_meta": True,
            "algo": algo,
            "group": group,
            "group_inferred": bool(group) and not explicit,
        }
    score = best_eval(runs_root, run)
    if score is None and meta is not None:
        score = meta.get("best_eval")
    record["best_eval"] = score
    record["checkpoints"] = checkpoints
    return record


def list_models(ckpt_root: Path, runs_root: Path) -> list[dict]:
    """All runs with at least one checkpoint, newest first."""
    if not ckpt_root.is_dir():
        return []
    records = []
    for d in ckpt_root.iterdir():
        if not d.is_dir():
            continue
        rec = model_record(ckpt_root, runs_root, d.name)
        if rec:
            records.append(rec)
    records.sort(key=lambda r: r.get("created_at") or 0, reverse=True)
    return records


def launch_meta(config: ModelConfig, run: str, created_by: str) -> dict:
    """Initial metadata written when a run is launched."""
    return {
        "name": config.name,
        "version": config.version,
        "run": run,
        "group": config.group,
        "config": config.model_dump(),
        "status": "training",
        "created_at": time.time(),
        "created_by": created_by,
        "parent": (
            f"{config.resume_from.run}/{config.resume_from.checkpoint}"
            if config.resume_from else None
        ),
    }
