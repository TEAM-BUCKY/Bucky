from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from bucky.selfplay import (
    MATCH_COMPATIBLE_OBS_DIMS,
    SELF_PLAY_OBS_DIM,
    CompatPolicy,
    load_numpy_opponent,
)


@dataclass(frozen=True)
class PolicyRef:
    """A pointer to a trained policy plus a human label for standings/tables."""

    path: str
    label: str = ""
    algo: str | None = None

    @property
    def display(self) -> str:
        return self.label or Path(self.path).parent.name or Path(self.path).stem


def _algo_for_checkpoint(path: Path, override: str | None) -> str:
    if override:
        return override
    run_dir = path.parent
    for name in ("config.json", "meta.json"):
        sidecar = run_dir / name
        if not sidecar.is_file():
            continue
        try:
            data = json.loads(sidecar.read_text())
        except Exception:  # noqa: BLE001
            continue
        cfg = data.get("config", data)
        algo = cfg.get("algo")
        if algo:
            return str(algo)
    return "ppo"


def _load_sb3(path: Path, algo: str | None) -> Any:
    from bucky.algos import registry

    spec = registry.get_spec(_algo_for_checkpoint(path, algo))
    model = spec.load(str(path), device="cpu")
    dim = int(model.observation_space.shape[0])
    if spec.action_kind == "discrete":
        from bucky.policies.discrete import DiscretePolicyAdapter
        return DiscretePolicyAdapter(model, dim)
    if spec.env_wrapper == "residual":
        from bucky.policies.residual import ResidualPolicyAdapter
        return ResidualPolicyAdapter(model)
    if spec.env_wrapper == "fsm_hybrid":
        from bucky.policies.hybrid import HybridPolicy
        return HybridPolicy(model)
    if dim != SELF_PLAY_OBS_DIM and dim in MATCH_COMPATIBLE_OBS_DIMS:
        return CompatPolicy(model, dim)
    return model


def _load_controller(path: Path | None) -> Any:
    from bucky.controllers import ReactiveController, ReactiveParams

    if path is None:
        return ReactiveController()
    data = json.loads(path.read_text())
    return ReactiveController(ReactiveParams(**data))


def load_policy(ref: PolicyRef | str) -> Any:
    """Resolve a :class:`PolicyRef` (or a bare path string) to a ``.predict``-compatible policy."""
    if isinstance(ref, str):
        ref = PolicyRef(ref)
    if ref.path == "classical":
        return _load_controller(None)
    from bucky.controllers import SCRIPTED_CONTROLLERS
    if ref.path in SCRIPTED_CONTROLLERS:
        return SCRIPTED_CONTROLLERS[ref.path]()
    path = Path(ref.path)
    if not path.exists():
        raise FileNotFoundError(f"policy artifact not found: {path}")
    if path.name.endswith(".controller.json"):
        return _load_controller(path)
    if path.name.endswith(".qtable.npz"):
        from bucky.policies.tabular import TabularPolicy
        return TabularPolicy.load(str(path))
    suffix = path.suffix.lower()
    if suffix == ".joblib":
        from bucky.policies.sklearn_policy import SklearnPolicy
        return SklearnPolicy.load(str(path))
    if suffix == ".d3":
        from bucky.policies.offline_policy import D3rlpyPolicy
        return D3rlpyPolicy.load(str(path))
    if suffix == ".npz":
        keys = set(np.load(str(path)).files)
        if "q_table" in keys:
            from bucky.policies.tabular import TabularPolicy
            return TabularPolicy.load(str(path))
        if "n_hidden" in keys:
            return load_numpy_opponent(str(path))
        raise ValueError(f"unrecognized .npz policy artifact {path.name!r} (keys: {sorted(keys)})")
    if suffix == ".zip":
        return _load_sb3(path, ref.algo)
    raise ValueError(f"unsupported policy artifact {path.name!r} (extension {suffix!r})")
