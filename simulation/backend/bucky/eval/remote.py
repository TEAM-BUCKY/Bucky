"""Pull trained models from a remote Bucky deployment so they can enter a local tournament.

The coordinator (e.g. ``https://rcj.koen1711.nl``) lists every run publicly at
``GET /api/models`` (run name, config incl. ``algo``, checkpoint files + sizes). Downloading a
checkpoint (``GET /api/models/{run}/{ckpt}/download``) is a control action, gated by HTTP Basic
``APP_USERNAME``/``APP_PASSWORD`` when OAuth is off on that server.

:func:`fetch_models` mirrors the selected checkpoints into ``<dest>/<run>/`` and writes a
``meta.json`` sidecar from the public metadata, so :func:`bucky.policies.load_policy` picks the
right algorithm class (c51 / dsac / fsm_sac …) exactly as it does for locally trained runs.

Credentials come from ``RCJ_REMOTE_USER`` / ``RCJ_REMOTE_PASSWORD`` (or a ``.env.remote`` file
with those keys); they are only ever placed in the Authorization header, never logged.
"""
from __future__ import annotations

import base64
import fnmatch
import json
import os
import urllib.error
import urllib.parse
import urllib.request
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

USER_ENV = "RCJ_REMOTE_USER"
PASSWORD_ENV = "RCJ_REMOTE_PASSWORD"
ENV_FILE = ".env.remote"

# (url, headers) -> response bytes. Swappable so tests never touch the network.
Fetcher = Callable[[str, dict], bytes]


class RemoteError(RuntimeError):
    pass


def _http_get(url: str, headers: dict) -> bytes:
    req = urllib.request.Request(url, headers={"User-Agent": "bucky-tournament", **headers})
    try:
        with urllib.request.urlopen(req, timeout=120) as resp:
            return resp.read()
    except urllib.error.HTTPError as e:
        if e.code == 401:
            raise RemoteError(f"401 Unauthorized for {url} — set {USER_ENV}/{PASSWORD_ENV} "
                              f"(the server's APP_USERNAME/APP_PASSWORD)") from None
        raise RemoteError(f"HTTP {e.code} for {url}") from None


def credentials_from_env(env_file: str | os.PathLike | None = ENV_FILE) -> tuple[str, str] | None:
    """Basic-auth (user, password) from the environment, else from ``env_file`` (KEY=VALUE)."""
    user, pw = os.environ.get(USER_ENV), os.environ.get(PASSWORD_ENV)
    if (not user or not pw) and env_file and Path(env_file).is_file():
        vals = {}
        for line in Path(env_file).read_text().splitlines():
            line = line.strip()
            if line and not line.startswith("#") and "=" in line:
                k, _, v = line.partition("=")
                vals[k.strip()] = v.strip().strip('"').strip("'")
        user = user or vals.get(USER_ENV)
        pw = pw or vals.get(PASSWORD_ENV)
    if user and pw:
        return user, pw
    return None


def _auth_header(auth: tuple[str, str] | None) -> dict:
    if not auth:
        return {}
    token = base64.b64encode(f"{auth[0]}:{auth[1]}".encode()).decode()
    return {"Authorization": f"Basic {token}"}


def list_remote_models(base_url: str, *, fetch: Fetcher = _http_get) -> list[dict]:
    """The public run catalogue of a deployment (``GET /api/models``)."""
    data = json.loads(fetch(base_url.rstrip("/") + "/api/models", {}))
    return list(data.get("models", []))


@dataclass
class FetchResult:
    paths: list[Path] = field(default_factory=list)       # local checkpoint paths, in run order
    downloaded: list[str] = field(default_factory=list)   # "run/ckpt" freshly downloaded
    skipped: list[str] = field(default_factory=list)      # "run/ckpt" already present
    missing: list[str] = field(default_factory=list)      # runs without the wanted checkpoint


def _matches(run: str, run_filter: str | None) -> bool:
    if not run_filter:
        return True
    pats = [p.strip() for p in run_filter.split(",") if p.strip()]
    return any(fnmatch.fnmatch(run, p) if any(c in p for c in "*?[") else p in run for p in pats)


def fetch_models(base_url: str, dest: str | os.PathLike, *,
                 checkpoint: str = "best_model.zip", run_filter: str | None = None,
                 auth: tuple[str, str] | None = None, fetch: Fetcher = _http_get,
                 log: Callable[[str], None] = lambda _m: None) -> FetchResult:
    """Mirror ``checkpoint`` of every remote run matching ``run_filter`` into ``dest/<run>/``.

    ``run_filter`` is a comma-separated list of substrings or globs (``RCJ-PWS``,
    ``*-sac_*``). A file already on disk with the remote size is reused; a local run directory
    whose ``meta.json`` says it's a *different* run (other algo/stage) is never overwritten.
    """
    dest = Path(dest)
    base = base_url.rstrip("/")
    headers = _auth_header(auth)
    out = FetchResult()
    for model in list_remote_models(base, fetch=fetch):
        run = str(model.get("run", ""))
        if not run or not _matches(run, run_filter):
            continue
        if "/" in run or run.startswith("."):
            raise RemoteError(f"refusing unsafe run name from server: {run!r}")
        ck = next((c for c in model.get("checkpoints", []) if c.get("file") == checkpoint), None)
        if ck is None:
            out.missing.append(run)
            continue
        run_dir = dest / run
        meta_path = run_dir / "meta.json"
        remote_cfg = model.get("config") or {}
        if meta_path.is_file():
            try:
                local_cfg = json.loads(meta_path.read_text()).get("config") or {}
            except Exception:  # noqa: BLE001
                local_cfg = {}
            for key in ("algo", "stage"):
                if local_cfg.get(key) and remote_cfg.get(key) and local_cfg[key] != remote_cfg[key]:
                    raise RemoteError(f"local {run_dir} is a different run ({key} "
                                      f"{local_cfg[key]!r} ≠ remote {remote_cfg[key]!r}); "
                                      f"not overwriting")
        target = run_dir / checkpoint
        tag = f"{run}/{checkpoint}"
        if target.is_file() and target.stat().st_size == int(ck.get("size", -1)):
            out.skipped.append(tag)
            log(f"  have      {tag}")
        else:
            url = (f"{base}/api/models/{urllib.parse.quote(run)}/"
                   f"{urllib.parse.quote(checkpoint)}/download")
            log(f"  download  {tag}  ({int(ck.get('size', 0)) // 1024} KiB)")
            blob = fetch(url, headers)
            run_dir.mkdir(parents=True, exist_ok=True)
            tmp = target.with_suffix(target.suffix + ".part")
            tmp.write_bytes(blob)
            tmp.replace(target)
            out.downloaded.append(tag)
        if not meta_path.is_file():
            meta = {k: model.get(k) for k in ("name", "version", "stage", "status", "created_at",
                                              "created_by", "timesteps_trained", "parent",
                                              "best_eval", "config")}
            meta["source"] = base
            run_dir.mkdir(parents=True, exist_ok=True)
            meta_path.write_text(json.dumps(meta, indent=2))
        out.paths.append(target)
    return out
