from __future__ import annotations

import asyncio
import json
import logging
import os
import secrets
import signal
import subprocess
import sys
import time
from pathlib import Path

from bucky.curriculum import Stage

from .broadcast import Broadcaster
from .config import Settings
from .db import Database
from .devices import DeviceRegistry
from .models import (
    ModelConfig,
    launch_meta,
    list_models,
    read_meta,
    run_name_for,
    write_config,
    write_meta,
)

LEASE_TTL = 120.0
MAX_LEASE_ATTEMPTS = 3

GAME_CODE_ALPHABET = "ABCDEFGHJKMNPQRSTUVWXYZ23456789"
GAME_CODE_LEN = 4
ROOM_IDLE_TTL = 120.0
MAX_ROOMS = 20

log = logging.getLogger(__name__)


def _detect_preload_allocator() -> str | None:
    import ctypes.util

    for path in (
        "/usr/lib/x86_64-linux-gnu/libtcmalloc_minimal.so.4",
        "/usr/lib/x86_64-linux-gnu/libtcmalloc.so.4",
        "/usr/lib/x86_64-linux-gnu/libjemalloc.so.2",
        "/usr/lib/libtcmalloc_minimal.so.4",
        "/usr/lib/libjemalloc.so.2",
    ):
        if os.path.exists(path):
            return path
    for name in ("tcmalloc_minimal", "tcmalloc", "jemalloc"):
        found = ctypes.util.find_library(name)
        if found:
            return found
    return None


_PRELOAD_ALLOCATOR = _detect_preload_allocator()

VALID_STAGES = {s.value for s in Stage}
EVAL_STAGES = {
    Stage.APPROACH_STATIC_BALL.value,
    Stage.PUSH_TO_EMPTY_GOAL.value,
    Stage.AIM_AND_KICK.value,
    Stage.SELF_PLAY_1V1.value,
}


class JobManager:
    """Spawns one job at a time and relays its frames/status to the broadcaster."""

    def __init__(
        self,
        broadcaster: Broadcaster,
        settings: Settings,
        base_dir: str | None = None,
        db: Database | None = None,
    ) -> None:
        self._bc = broadcaster
        self._settings = settings
        self._base_dir = Path(base_dir) if base_dir else Path(__file__).resolve().parent.parent
        if db is None:
            db_path = Path(settings.db_path)
            if not db_path.is_absolute():
                db_path = self._base_dir / db_path
            db = Database(db_path)
        self._db = db
        self._launch_lock = asyncio.Lock()
        self._active: dict[str, dict] = {}
        self._eval_active: dict[str, dict] = {}
        self._ingest_conns = 0
        self._tasks: list[asyncio.Task] = []

        self._control_sinks: dict = {}

        self._rooms: dict[str, dict] = {}
        self._rooms_by_run: dict[str, str] = {}
        self._rooms_lock = asyncio.Lock()

        self._state_dir = self._base_dir / "state"
        self._devices = DeviceRegistry(self._db)
        self._devices.import_legacy_json(self._state_dir / "devices.json")
        self._lease_lock = asyncio.Lock()

        self._queue: list[dict] = []
        self._queue_seq = 0
        self._load_queue()

        self._dist: dict[str, dict] = {}
        self._dist_lock = asyncio.Lock()

        self._tournaments: dict[str, dict] = {}
        self._tournament_stops: set[str] = set()

    @property
    def ingest_token(self) -> str:
        return self._settings.ingest_token

    @property
    def devices(self) -> DeviceRegistry:
        return self._devices

    @property
    def db(self) -> Database:
        return self._db

    def _audit(
        self,
        action: str,
        run: str | None = None,
        actor: str | None = None,
        source: str = "server",
        detail: str | None = None,
    ) -> None:
        try:
            self._db.execute(
                "INSERT INTO jobs (ts, action, run, actor, source, detail) "
                "VALUES (?, ?, ?, ?, ?, ?)",
                (time.time(), action, run, actor, source, detail),
            )
        except Exception:  # noqa: BLE001
            log.warning("Could not write audit row for %s", action, exc_info=True)

    def recent_activity(self, limit: int = 50) -> list[dict]:
        """Most recent audit rows, newest first (for the activity panel)."""
        rows = self._db.query(
            "SELECT ts, action, run, actor, source, detail FROM jobs "
            "ORDER BY id DESC LIMIT ?",
            (int(limit),),
        )
        return [dict(r) for r in rows]

    def start_background(self) -> None:
        self._tasks = [
            asyncio.create_task(self._heartbeat_task()),
            asyncio.create_task(self._monitor_task()),
            asyncio.create_task(self._scheduler_task()),
            asyncio.create_task(self._lease_reaper_task()),
        ]

    async def shutdown(self) -> None:
        for t in self._tasks:
            t.cancel()
        loop = asyncio.get_running_loop()
        for entry in [*self._local_active(), *self._eval_active.values()]:
            proc = entry.get("proc")
            if proc is not None and proc.poll() is None:
                await loop.run_in_executor(None, self._terminate, proc)

    def _local_active(self) -> list[dict]:
        return [e for e in self._active.values() if e.get("device") == "server"]

    @staticmethod
    def _public_run(entry: dict) -> dict:
        return {k: v for k, v in entry.items() if k != "proc"}

    def active_runs_msg(self) -> dict:
        return {
            "type": "active_runs",
            "runs": [self._public_run(e) for e in self._active.values()],
            "local_slots": self._settings.local_slots,
            "local_active": len(self._local_active()),
        }

    async def on_ingest_connect(self) -> None:
        self._ingest_conns += 1
        log.info("Trainer connected to /api/ingest (%d open)", self._ingest_conns)
        await self._bc.broadcast(self.status_msg())

    async def on_ingest_disconnect(self) -> None:
        self._ingest_conns = max(0, self._ingest_conns - 1)
        log.info("Trainer disconnected from /api/ingest (%d open)", self._ingest_conns)
        await self._bc.broadcast(self.status_msg())

    async def handle_ingest_raw(self, raw: str, device: str = "server", run: str = "") -> None:
        """Relay a trainer frame to browsers, tagged with its source device/run."""
        try:
            msg = json.loads(raw)
        except (json.JSONDecodeError, TypeError):
            return

        eval_entry = self._eval_active.get(run)
        if eval_entry is not None and msg.get("type") == "trainer_status":
            if msg.get("phase") is not None:
                eval_entry["phase"] = msg["phase"]
            if "message" in msg:
                eval_entry["message"] = msg["message"]
            await self._bc.broadcast(self.eval_status_msg())
            return

        entry = self._active.get(run)
        if msg.get("type") == "trainer_status":
            if entry is not None:
                if msg.get("phase") is not None:
                    entry["phase"] = msg.get("phase")
                if "num_timesteps" in msg:
                    entry["num_timesteps"] = msg["num_timesteps"]
                if "message" in msg:
                    entry["message"] = msg["message"]
                if msg.get("run_type"):
                    entry["run_type"] = msg["run_type"]
            await self._bc.broadcast(self.status_msg())
            await self._bc.broadcast(self.active_runs_msg())
            if device != "server":
                await self._bc.broadcast({
                    "type": "remote_status", "device": device, "run": run,
                    "phase": msg.get("phase"), "num_timesteps": msg.get("num_timesteps"),
                })
                self._devices.touch(device)
            return

        msg["device"] = device
        msg["run"] = run
        if device != "server":
            self._devices.touch(device)
        if entry is not None and isinstance(msg.get("num_timesteps"), (int, float)):
            entry["num_timesteps"] = int(msg["num_timesteps"])
            if msg.get("type") == "metrics":
                await self._bc.broadcast(self.active_runs_msg())
        await self._bc.broadcast(msg)

    def register_control_sink(self, run: str, ws) -> None:
        """A play.py subprocess subscribed to receive manual control for ``run``."""
        self._control_sinks[run] = ws
        log.info("Control sink connected for %s", run)

    def unregister_control_sink(self, run: str, ws) -> None:
        if self._control_sinks.get(run) is ws:
            del self._control_sinks[run]
            log.info("Control sink disconnected for %s", run)

    async def push_control(self, run: str, msg: dict) -> dict:
        """Forward a browser control message to the match's play.py sink (best-effort)."""
        ws = self._control_sinks.get(run)
        if ws is None:
            return {"ok": False, "message": "No manual match is accepting control."}
        try:
            await ws.send_text(json.dumps(msg))
        except Exception:  # noqa: BLE001
            return {"ok": False, "message": "Control channel is not connected."}
        return {"ok": True}

    def _new_game_code(self) -> str:
        for _ in range(50):
            code = "".join(secrets.choice(GAME_CODE_ALPHABET) for _ in range(GAME_CODE_LEN))
            if code not in self._rooms:
                return code
        raise RuntimeError("could not allocate a unique game code")

    def _default_policy(self) -> dict | None:
        ckpt_root = self._base_dir / "checkpoints"
        if not ckpt_root.is_dir():
            return None
        candidates = []
        for d in ckpt_root.iterdir():
            if not d.is_dir() or not (d / "opponent_snapshot.zip").is_file():
                continue
            for name in ("final_model.zip", "best_model.zip"):
                if (d / name).is_file():
                    candidates.append((d.stat().st_mtime, d.name, name))
                    break
        if not candidates:
            return None
        candidates.sort(reverse=True)
        _mtime, run, ckpt = candidates[0]
        return {"run": run, "checkpoint": ckpt}

    def _claim_slot(self, room: dict, side: str) -> str:
        token = secrets.token_urlsafe(18)
        room["slots"][side].update(token=token, claimed=True, last_seen=time.time())
        room["last_active"] = time.time()
        return token

    async def create_game(self, mode: str = "casual", seed: int = 0,
                          claim_side: str | None = "a", policy_a: dict | None = None,
                          policy_b: dict | None = None, actor: str | None = None) -> dict:
        """Spawn a match and register a shareable game-code room for it."""
        if mode not in ("casual", "match"):
            return self._reject("Unknown game mode.")
        if claim_side not in ("a", "b", None):
            return self._reject("Invalid side.")
        if len(self._rooms) >= MAX_ROOMS:
            return self._reject("Too many games are running right now; try again shortly.")
        pol_a = policy_a or self._default_policy()
        pol_b = policy_b or self._default_policy()
        if not pol_a or not pol_b:
            return self._reject("No trained model is available to host a game yet.")
        cfg = {"mode": "play", "seed": seed, "policy_a": pol_a, "policy_b": pol_b,
               "control": True, "game_mode": mode}
        result = await self.launch(cfg, actor=actor)
        if not result.get("ok"):
            return result
        run_name = result.get("run_name")
        if not run_name:
            return self._reject("Game launch did not report a run name.")
        async with self._rooms_lock:
            code = self._new_game_code()
            now = time.time()
            room = {
                "code": code, "run_name": run_name, "mode": mode,
                "created_at": now, "last_active": now,
                "slots": {s: {"token": None, "claimed": False, "last_seen": None}
                          for s in ("a", "b")},
            }
            self._rooms[code] = room
            self._rooms_by_run[run_name] = code
            your_side, side_token = None, None
            if claim_side in ("a", "b"):
                side_token = self._claim_slot(room, claim_side)
                your_side = claim_side
        self._audit("game_created", run_name, actor, detail=f"code={code} mode={mode}")
        return {"ok": True, "code": code, "run_name": run_name, "mode": mode,
                "your_side": your_side, "side_token": side_token}

    async def join_game(self, code: str, side: str | None = None,
                        actor: str | None = None) -> dict:
        """Claim a free side in a game by its code (or become a spectator if full)."""
        code = (code or "").strip().upper()
        if side not in ("a", "b", None):
            return {"ok": False, "status": 400, "message": "Invalid side."}
        async with self._rooms_lock:
            room = self._rooms.get(code)
            if room is None:
                return {"ok": False, "status": 404, "message": "Game not found."}
            slots = room["slots"]
            if side is None:
                side = ("a" if not slots["a"]["claimed"]
                        else "b" if not slots["b"]["claimed"] else None)
            if side is None or slots[side]["claimed"]:
                return {"ok": True, "spectator": True, "run_name": room["run_name"],
                        "mode": room["mode"]}
            token = self._claim_slot(room, side)
            opp = "b" if side == "a" else "a"
            opponent_present = slots[opp]["claimed"]
            run_name, game_mode = room["run_name"], room["mode"]
        self._audit("game_joined", run_name, actor, detail=f"code={code} side={side}")
        return {"ok": True, "run_name": run_name, "your_side": side, "side_token": token,
                "mode": game_mode, "opponent_present": opponent_present}

    def verify_game_token(self, code: str, side: str, token: str) -> bool:
        """True iff ``token`` is the live join token for ``side`` of ``code`` (constant-time)."""
        room = self._rooms.get((code or "").strip().upper())
        if room is None or side not in ("a", "b") or not token:
            return False
        stored = room["slots"][side].get("token")
        if not stored or not secrets.compare_digest(stored, token):
            return False
        room["slots"][side]["last_seen"] = time.time()
        room["last_active"] = time.time()
        return True

    def game_run(self, code: str) -> str | None:
        room = self._rooms.get((code or "").strip().upper())
        return room["run_name"] if room else None

    def game_state(self, code: str, touch: bool = True) -> dict | None:
        """Public room view (no tokens) for the lobby/spectator."""
        room = self._rooms.get((code or "").strip().upper())
        if room is None:
            return None
        if touch:
            room["last_active"] = time.time()
        return {
            "code": room["code"], "run_name": room["run_name"], "mode": room["mode"],
            "slots": {s: {"claimed": room["slots"][s]["claimed"]} for s in ("a", "b")},
        }

    async def leave_game(self, code: str, side: str, token: str,
                        actor: str | None = None) -> dict:
        code = (code or "").strip().upper()
        async with self._rooms_lock:
            room = self._rooms.get(code)
            if room is None:
                return {"ok": True}
            if not self.verify_game_token(code, side, token):
                return {"ok": False, "status": 403, "message": "Invalid game credentials."}
            room["slots"][side].update(token=None, claimed=False, last_seen=None)
            room["last_active"] = time.time()
            run_name = room["run_name"]
        self._audit("game_left", run_name, actor, detail=f"code={code} side={side}")
        return {"ok": True}

    def _drop_room_for_run(self, run_name: str) -> str | None:
        code = self._rooms_by_run.pop(run_name, None)
        if code is not None:
            self._rooms.pop(code, None)
        return code

    async def launch(self, cfg: dict, actor: str | None = None) -> dict:
        dist = cfg.get("distributed")
        if str(cfg.get("mode", "train")) == "train" and dist and int(dist.get("shards") or 1) > 1:
            return await self._enqueue_distributed(cfg, dist, None, actor=actor)

        async with self._launch_lock:
            if len(self._local_active()) >= self._settings.local_slots:
                return self._reject("All local training slots are busy.")

            if str(cfg.get("mode", "train")) == "play":
                return await self._launch_play(cfg, actor=actor)

            stage = str(cfg.get("stage") or "APPROACH_STATIC_BALL")
            if stage not in VALID_STAGES:
                return self._reject(f"Unknown stage: {stage}")
            try:
                timesteps = max(1, int(cfg.get("timesteps") or 200_000))
                n_envs = max(1, int(cfg.get("n_envs") or 16))
                seed = int(cfg.get("seed") or 0)
            except (TypeError, ValueError):
                return self._reject("Invalid numeric config.")
            dr = cfg.get("domain_rand")
            domain_rand = True if dr is None else bool(dr)

            resume_path = None
            resume = cfg.get("resume_from")
            if resume:
                src_run = str(resume.get("run", ""))
                src_ckpt = str(resume.get("checkpoint", ""))
                if not self._is_safe_name(src_run) or not self._is_safe_name(src_ckpt):
                    return self._reject("Invalid checkpoint reference.")
                cand = self._base_dir / "checkpoints" / src_run / src_ckpt
                if not cand.is_file():
                    return self._reject(f"Checkpoint not found: {src_run}/{src_ckpt}")
                resume_path = cand

            stop_args, stop_meta = self._resolve_stop(cfg.get("stop"), timesteps)
            if stop_args is None:
                return self._reject(stop_meta)

            name = (cfg.get("name") or "").strip()
            version = (cfg.get("version") or "1").strip() or "1"
            if name:
                run_name = self._unique_run_name(run_name_for(name, version))
            else:
                base_name = f"{stage}_seed{seed}"
                run_name = self._unique_run_name(f"{base_name}_cont") if resume_path else base_name

            model_cfg = self._model_config(
                cfg, name=name or run_name, version=version, stage=stage,
                n_envs=n_envs, seed=seed, domain_rand=domain_rand,
                resume_from=resume if resume_path else None,
            )
            ckpt_root = self._base_dir / "checkpoints"
            config_path = write_config(ckpt_root, run_name, model_cfg.model_dump())
            write_meta(ckpt_root, run_name, launch_meta(model_cfg, run_name, created_by="server"))

            args = [
                sys.executable, "scripts/train.py",
                "--stage", stage,
                "--n-envs", str(n_envs),
                "--seed", str(seed),
                "--run-name", run_name,
                "--config", str(config_path),
                "--stream-url", self._ingest_url(run_name),
                *stop_args,
            ]
            if not domain_rand:
                args.append("--no-domain-rand")
            device = str(cfg.get("device") or os.getenv("BUCKY_DEVICE") or "cpu")
            if device not in ("cpu", "cuda", "auto"):
                device = "cpu"
            args += ["--device", device]
            viz = bool(cfg.get("viz"))
            if viz:
                args.append("--viz")
            dist_group = cfg.get("dist_group")
            if dist_group:
                args += [
                    "--fed-server", f"http://localhost:{self._settings.port}/api",
                    "--fed-token", self._settings.ingest_token,
                    "--fed-group", str(dist_group),
                    "--fed-every", str(int(cfg.get("dist_sync_every") or 50_000)),
                    "--fed-shards", str(int(cfg.get("dist_shards") or 1)),
                ]
            if resume_path:
                args += ["--resume-from", str(resume_path)]

            entry = {
                "run_name": run_name, "device": "server", "stage": stage,
                "run_type": "train", "state": "launching",
                "model_name": model_cfg.name, "model_version": version,
                "n_envs": n_envs, "seed": seed, "domain_rand": domain_rand, "viz": viz,
                "phase": "launching", "num_timesteps": 0,
                "started_at": time.time(), "cancel_requested": False,
                "dist_group": cfg.get("dist_group"),
                "resumed_from": f"{resume['run']}/{resume['checkpoint']}" if resume_path else None,
                **stop_meta,
            }
            proc, spawn_err = self._spawn(args)
            if spawn_err is not None:
                return self._reject(f"Launch failed: {spawn_err}")
            entry["proc"] = proc
            entry["state"] = "running"
            self._active[run_name] = entry
            log.info("Launched %s (pid %d)", run_name, proc.pid)
            self._audit("launch", run_name, actor, source="server",
                        detail=f"stage={stage} seed={seed}")
            await self._bc.broadcast(self.status_msg())
            await self._bc.broadcast(self.active_runs_msg())
            return {"ok": True, "message": "launched", "status": self.status_msg()}

    async def _launch_play(self, cfg: dict, actor: str | None = None) -> dict:
        try:
            seed = int(cfg.get("seed") or 0)
        except (TypeError, ValueError):
            return self._reject("Invalid seed.")
        dr = cfg.get("domain_rand")
        domain_rand = False if dr is None else bool(dr)

        resolved = {}
        for key in ("policy_a", "policy_b"):
            pol = cfg.get(key) or {}
            run, ckpt = str(pol.get("run", "")), str(pol.get("checkpoint", ""))
            if not self._is_safe_name(run) or not self._is_safe_name(ckpt):
                return self._reject(f"Invalid {key} reference.")
            cand = self._base_dir / "checkpoints" / run / ckpt
            if not cand.is_file():
                return self._reject(f"Checkpoint not found: {run}/{ckpt}")
            resolved[key] = (cand, f"{run}/{ckpt}")

        run_name = "match"
        i = 2
        while run_name in self._active:
            run_name, i = f"match{i}", i + 1

        manual_red = bool(cfg.get("manual_red"))
        control_enabled = bool(cfg.get("control")) or manual_red
        game_mode = "casual" if str(cfg.get("game_mode")) == "casual" else "match"

        args = [
            sys.executable, "scripts/play.py",
            "--policy-a", str(resolved["policy_a"][0]),
            "--policy-b", str(resolved["policy_b"][0]),
            "--seed", str(seed),
            "--mode", game_mode,
            "--stream-url", self._ingest_url(run_name),
        ]
        if domain_rand:
            args.append("--domain-rand")
        if control_enabled:
            args += ["--control-url", self._control_url(run_name)]
        if manual_red:
            args.append("--manual-red")

        entry = {
            "run_name": run_name, "device": "server", "mode": "play",
            "run_type": "match", "state": "launching",
            "policy_a": resolved["policy_a"][1], "policy_b": resolved["policy_b"][1],
            "seed": seed, "domain_rand": domain_rand, "manual_red": manual_red,
            "game_mode": game_mode,
            "phase": "launching", "num_timesteps": 0,
            "started_at": time.time(), "cancel_requested": False,
        }
        proc, spawn_err = self._spawn(args)
        if spawn_err is not None:
            return self._reject(f"Launch failed: {spawn_err}")
        entry["proc"] = proc
        entry["state"] = "running"
        self._active[run_name] = entry
        log.info("Launched %s (pid %d): %s vs %s", run_name, proc.pid,
                 resolved["policy_a"][1], resolved["policy_b"][1])
        self._audit("launch", run_name, actor, source="server", detail="mode=play")
        await self._bc.broadcast(self.status_msg())
        await self._bc.broadcast(self.active_runs_msg())
        return {"ok": True, "message": "launched", "status": self.status_msg(),
                "run_name": run_name}

    async def kill(self, run_name: str | None = None, actor: str | None = None) -> dict:
        """Stop a run by name."""
        if run_name is None:
            local = self._local_active()
            if not local:
                return {"ok": True, "message": "No active run."}
            run_name = local[0]["run_name"]

        entry = self._active.get(run_name)
        if entry is None:
            return {"ok": False, "message": "No such active run."}

        if entry.get("device") == "server":
            proc = entry.get("proc")
            if proc is None or proc.poll() is not None:
                return {"ok": True, "message": "No active run."}
            entry["state"] = "stopping"
            self._audit("stop", run_name, actor, source="server")
            await self._bc.broadcast(self.status_msg())
            await self._bc.broadcast(self.active_runs_msg())
            await asyncio.get_running_loop().run_in_executor(None, self._terminate, proc)
            return {"ok": True, "message": "stopping"}

        entry["cancel_requested"] = True
        entry["state"] = "stopping"
        self._audit("stop", run_name, actor, source="device")
        async with self._lease_lock:
            for q in self._queue:
                if q.get("run_name") == run_name:
                    q["cancel_requested"] = True
            self._save_queue()
        await self._bc.broadcast(self.active_runs_msg())
        return {"ok": True, "message": "cancel requested"}

    def eval_status_msg(self) -> dict:
        """The current eval drill (or null) — drives the /eval page and recovers an in-flight eval after a page reload."""
        entry = next(iter(self._eval_active.values()), None)
        return {"type": "eval_status",
                "eval": self._public_run(entry) if entry is not None else None}

    async def launch_eval(self, cfg: dict, actor: str | None = None) -> dict:
        """Run a checkpoint through a drill (curriculum stage), streaming the reward build-up."""
        async with self._launch_lock:
            if len(self._eval_active) >= self._settings.eval_slots:
                return self._reject("An evaluation is already running.")

            stage = str(cfg.get("stage") or "")
            if stage not in EVAL_STAGES:
                return self._reject(f"Eval stage must be one of {sorted(EVAL_STAGES)}.")

            run = str(cfg.get("run", ""))
            checkpoint = str(cfg.get("checkpoint", ""))
            path = self.checkpoint_path(run, checkpoint)
            if path is None:
                return self._reject(f"Checkpoint not found: {run}/{checkpoint}")

            try:
                n_episodes = min(100, max(1, int(cfg.get("n_episodes") or 10)))
                seed = int(cfg.get("seed") or 999)
            except (TypeError, ValueError):
                return self._reject("Invalid numeric config.")
            deterministic = cfg.get("deterministic")
            deterministic = True if deterministic is None else bool(deterministic)

            run_name = f"eval_{run}_{int(time.time())}"
            i = 2
            while run_name in self._eval_active or run_name in self._active:
                run_name, i = f"eval_{run}_{int(time.time())}_{i}", i + 1

            args = [
                sys.executable, "scripts/eval_drill.py",
                "--checkpoint", str(path),
                "--stage", stage,
                "--n-episodes", str(n_episodes),
                "--seed", str(seed),
                "--stream-url", self._ingest_url(run_name),
                "--control-url", self._control_url(run_name),
                "--deterministic" if deterministic else "--no-deterministic",
            ]
            entry = {
                "run_name": run_name, "device": "server", "run_type": "eval",
                "state": "running", "stage": stage,
                "checkpoint": f"{run}/{checkpoint}", "n_episodes": n_episodes,
                "seed": seed, "deterministic": deterministic,
                "phase": "launching", "started_at": time.time(),
            }
            proc, spawn_err = self._spawn(args)
            if spawn_err is not None:
                return self._reject(f"Eval launch failed: {spawn_err}")
            entry["proc"] = proc
            self._eval_active[run_name] = entry
            log.info("Launched eval %s (pid %d): %s on %s", run_name, proc.pid,
                     entry["checkpoint"], stage)
            self._audit("eval", run_name, actor, source="server", detail=f"stage={stage}")
            await self._bc.broadcast(self.eval_status_msg())
            return {"ok": True, "message": "launched", "run_name": run_name}

    async def stop_eval(self, run_name: str | None = None, actor: str | None = None) -> dict:
        """Stop the running eval drill (targeted SIGINT, never a broad kill)."""
        if run_name is None:
            entry = next(iter(self._eval_active.values()), None)
        else:
            entry = self._eval_active.get(run_name)
        if entry is None:
            return {"ok": True, "message": "No active evaluation."}
        proc = entry.get("proc")
        if proc is None or proc.poll() is not None:
            return {"ok": True, "message": "No active evaluation."}
        entry["state"] = "stopping"
        self._audit("eval_stop", entry["run_name"], actor, source="server")
        await self._bc.broadcast(self.eval_status_msg())
        await asyncio.get_running_loop().run_in_executor(None, self._terminate, proc)
        return {"ok": True, "message": "stopping"}

    async def eval_control(self, control: dict, run_name: str | None = None) -> dict:
        """Live transport for the running eval — playback ``speed``, ``paused``, and single-``step`` — forwarded over..."""
        if run_name is None:
            entry = next(iter(self._eval_active.values()), None)
        else:
            entry = self._eval_active.get(run_name)
        if entry is None:
            return {"ok": False, "message": "No active evaluation."}
        msg: dict = {}
        if "speed" in control and control["speed"] is not None:
            msg["speed"] = float(control["speed"])
        if "paused" in control and control["paused"] is not None:
            msg["paused"] = bool(control["paused"])
        if "step" in control and control["step"] is not None:
            msg["step"] = int(control["step"])
        if not msg:
            return {"ok": False, "message": "Nothing to send."}
        return await self.push_control(entry["run_name"], msg)

    def _ingest_url(self, run_name: str) -> str:
        return (
            f"ws://localhost:{self._settings.port}/api/ingest"
            f"?token={self._settings.ingest_token}&run={run_name}"
        )

    def _control_url(self, run_name: str) -> str:
        return (
            f"ws://localhost:{self._settings.port}/api/control_sink"
            f"?token={self._settings.ingest_token}&run={run_name}"
        )

    def _spawn(self, args: list[str]) -> tuple[subprocess.Popen | None, str | None]:
        env = os.environ.copy()
        if _PRELOAD_ALLOCATOR and "LD_PRELOAD" not in env:
            env["LD_PRELOAD"] = _PRELOAD_ALLOCATOR
            log.info("LD_PRELOAD=%s for %s", _PRELOAD_ALLOCATOR, args[:2])
        try:
            proc = subprocess.Popen(
                args, cwd=str(self._base_dir), start_new_session=True, env=env
            )
        except OSError as exc:
            return None, str(exc)
        return proc, None

    @staticmethod
    def _terminate(proc: subprocess.Popen) -> None:
        if proc.poll() is None:
            try:
                proc.send_signal(signal.SIGINT)
            except ProcessLookupError:
                return
            try:
                proc.wait(timeout=10)
                return
            except subprocess.TimeoutExpired:
                pass

        try:
            pgid = os.getpgid(proc.pid)
        except ProcessLookupError:
            return
        for sig in (signal.SIGTERM, signal.SIGKILL):
            if proc.poll() is not None:
                return
            try:
                os.killpg(pgid, sig)
            except ProcessLookupError:
                return
            try:
                proc.wait(timeout=5)
                return
            except subprocess.TimeoutExpired:
                continue

    async def _monitor_task(self) -> None:
        while True:
            await asyncio.sleep(0.5)
            exited: list[tuple[str, int | None]] = []
            for run_name, entry in list(self._active.items()):
                if entry.get("device") != "server":
                    continue
                proc = entry.get("proc")
                if proc is not None and proc.poll() is not None and entry.get("state") in (
                    "launching", "running", "stopping"
                ):
                    code = proc.returncode
                    entry["proc"] = None
                    del self._active[run_name]
                    self._drop_dist_group_if_idle(entry.get("dist_group"))
                    self._drop_room_for_run(run_name)
                    exited.append((run_name, code))
            if exited:
                for run_name, code in exited:
                    log.info("Job %s exited with code %s", run_name, code)
                    await self._bc.broadcast({"type": "run_exited", "run": run_name, "code": code})
                await self._bc.broadcast(self.status_msg())
                await self._bc.broadcast(self.active_runs_msg())
                await self._bc.broadcast(self.runs_msg())
                await self._bc.broadcast(self.models_msg())

            eval_exited: list[tuple[str, int | None]] = []
            for run_name, entry in list(self._eval_active.items()):
                proc = entry.get("proc")
                if proc is not None and proc.poll() is not None:
                    entry["proc"] = None
                    del self._eval_active[run_name]
                    eval_exited.append((run_name, proc.returncode))
            if eval_exited:
                for run_name, code in eval_exited:
                    log.info("Eval %s exited with code %s", run_name, code)
                    await self._bc.broadcast({"type": "run_exited", "run": run_name, "code": code})
                await self._bc.broadcast(self.eval_status_msg())

            now = time.time()
            idle_runs = [r["run_name"] for r in list(self._rooms.values())
                         if now - r["last_active"] > ROOM_IDLE_TTL]
            for run_name in idle_runs:
                log.info("Reaping idle game room for %s", run_name)
                self._drop_room_for_run(run_name)
                await self.kill(run_name)

    async def _heartbeat_task(self) -> None:
        while True:
            await asyncio.sleep(1.5)
            await self._bc.broadcast({
                "type": "heartbeat",
                "t": time.time(),
                "clients": self._bc.count,
                "trainer_connected": self._ingest_conns > 0,
            })

    def _reject(self, message: str) -> dict:
        return {"ok": False, "message": message, "status": self.status_msg(message=message)}

    @staticmethod
    def _is_safe_name(name: str) -> bool:
        return bool(name) and "/" not in name and "\\" not in name and ".." not in name

    def _unique_run_name(self, base: str) -> str:
        ckpt_root = self._base_dir / "checkpoints"
        runs_root = self._base_dir / "runs"
        name, i = base, 2
        while (ckpt_root / name).exists() or (runs_root / name).exists():
            name, i = f"{base}{i}", i + 1
        return name

    _STEP_SENTINEL = 2_000_000_000

    def _resolve_stop(self, stop: dict | None, default_timesteps: int):
        if not stop:
            return (["--timesteps", str(default_timesteps)],
                    {"stop_kind": "steps", "timesteps": default_timesteps})
        kind = str(stop.get("kind", "steps"))
        try:
            value = float(stop.get("value"))
        except (TypeError, ValueError):
            return (None, "Invalid stop value.")

        if kind == "steps":
            ts = max(1, int(value))
            return (["--timesteps", str(ts)], {"stop_kind": "steps", "timesteps": ts})

        if kind == "duration":
            if value < 1:
                return (None, "Duration must be at least 1 second.")
            deadline = time.time() + value
        elif kind == "until":
            if value <= time.time() + 1:
                return (None, "Stop time is in the past.")
            deadline = value
        else:
            return (None, f"Unknown stop kind: {kind}")

        return (["--until", repr(deadline), "--timesteps", str(self._STEP_SENTINEL)],
                {"stop_kind": kind, "deadline": deadline})

    def queue_msg(self) -> dict:
        return {"type": "queue", "items": self._queue}

    def _import_legacy_queue(self) -> None:
        if self._db.query_one("SELECT COUNT(*) AS c FROM queue")["c"] > 0:
            return
        path = self._state_dir / "queue.json"
        if not path.is_file():
            return
        try:
            data = json.loads(path.read_text())
        except (OSError, json.JSONDecodeError):
            return
        self._queue = [q for q in data.get("items", []) if isinstance(q, dict)]
        self._queue_seq = int(data.get("seq", 0))
        if self._queue:
            self._save_queue()
            log.info("Imported %d queue item(s) from legacy %s", len(self._queue), path)

    def _load_queue(self) -> None:
        try:
            self._import_legacy_queue()
            rows = self._db.query("SELECT data, seq FROM queue ORDER BY position")
            self._queue = []
            self._queue_seq = 0
            for r in rows:
                try:
                    item = json.loads(r["data"])
                except (TypeError, json.JSONDecodeError):
                    continue
                if item.get("status") == "running" and item.get("leased_by"):
                    item["lease_deadline"] = time.time() + LEASE_TTL
                elif item.get("status") == "running":
                    item["status"] = "pending"
                self._queue.append(item)
                self._queue_seq = max(self._queue_seq, int(r["seq"] or 0))
        except Exception:  # noqa: BLE001
            log.warning("Could not read queue from DB; starting with an empty queue")
            self._queue = []

    def _save_queue(self) -> None:
        try:
            with self._db.transaction() as conn:
                conn.execute("DELETE FROM queue")
                conn.executemany(
                    "INSERT INTO queue (id, position, seq, status, target, data) "
                    "VALUES (?, ?, ?, ?, ?, ?)",
                    [
                        (
                            it["id"], pos, self._queue_seq,
                            it.get("status", "pending"), it.get("target"),
                            json.dumps(it),
                        )
                        for pos, it in enumerate(self._queue)
                    ],
                )
        except Exception as exc:  # noqa: BLE001
            log.warning("Could not persist queue: %s", exc)

    def _next_queue_id(self) -> str:
        self._queue_seq += 1
        return f"q{self._queue_seq}"

    @staticmethod
    def _validate_queue_cfg(cfg: dict) -> str | None:
        mode = str(cfg.get("mode", "train"))
        if mode not in ("train", "play"):
            return f"Unknown mode: {mode}"
        stop = cfg.get("stop")
        if stop:
            kind = str(stop.get("kind", "steps"))
            try:
                value = float(stop.get("value"))
            except (TypeError, ValueError):
                return "Invalid stop value."
            if kind == "until" and value <= time.time():
                return "Stop time is in the past."
            if kind == "duration" and value < 1:
                return "Duration must be at least 1 second."
            if kind == "steps" and value < 1:
                return "Step count must be positive."
        return None

    @staticmethod
    def _is_distributed(cfg: dict) -> bool:
        dist = cfg.get("distributed")
        return str(cfg.get("mode", "train")) == "train" and bool(dist) and (
            len(dist.get("devices") or []) > 1 or int(dist.get("shards") or 1) > 1
        )

    async def enqueue_batch(self, cfgs: list[dict], start_at: float | None,
                            actor: str | None = None) -> dict:
        """Queue several runs as one batch (e.g."""
        if not cfgs:
            return {"ok": False, "message": "Empty batch."}
        for cfg in cfgs:
            err = self._validate_queue_cfg(cfg)
            if err:
                return {"ok": False, "message": err}
        batch = {"id": secrets.token_hex(6), "size": len(cfgs)}
        items = []
        for cfg in cfgs:
            if self._is_distributed(cfg):
                await self._enqueue_distributed(cfg, cfg["distributed"], start_at, actor=actor)
                continue
            item = self._make_queue_item(cfg, start_at)
            item["batch"] = dict(batch)
            self._queue.append(item)
            items.append(item)
        self._save_queue()
        self._audit("enqueue", batch["id"], actor, source="queue",
                    detail=f"batch of {len(cfgs)}")
        await self._bc.broadcast(self.queue_msg())
        return {"ok": True, "items": items, "batch": batch}

    def _batch_stop(self, item: dict, lanes: int, now: float | None = None) -> dict | None:
        cfg = item["config"]
        batch = item.get("batch")
        stop = cfg.get("stop") or {}
        if not batch or str(stop.get("kind")) != "until":
            return cfg
        now = time.time() if now is None else now
        try:
            end = float(stop.get("value"))
        except (TypeError, ValueError):
            return cfg
        if end <= now + 1:
            return None
        unstarted = 1 + sum(
            1 for q in self._queue
            if q is not item and q.get("status") == "pending"
            and (q.get("batch") or {}).get("id") == batch.get("id")
        )
        waves = -(-unstarted // max(1, int(lanes)))
        deadline = min(end, now + (end - now) / waves)
        return {**cfg, "stop": {"kind": "until", "value": deadline}}

    def _expire_item(self, item: dict) -> None:
        item["status"] = "expired"
        item["message"] = "Group window ended before this run could start."
        log.info("Queued item %s expired (batch window over)", item["id"])

    async def enqueue(self, cfg: dict, start_at: float | None, actor: str | None = None) -> dict:
        mode = str(cfg.get("mode", "train"))
        err = self._validate_queue_cfg(cfg)
        if err:
            return {"ok": False, "message": err}

        if self._is_distributed(cfg):
            return await self._enqueue_distributed(cfg, cfg["distributed"], start_at, actor=actor)

        item = self._make_queue_item(cfg, start_at)
        self._queue.append(item)
        self._save_queue()
        self._audit("enqueue", item["id"], actor, source="queue", detail=f"mode={mode}")
        await self._bc.broadcast(self.queue_msg())
        return {"ok": True, "item": item}

    def _make_queue_item(self, cfg: dict, start_at: float | None) -> dict:
        return {
            "id": self._next_queue_id(),
            "mode": str(cfg.get("mode", "train")),
            "config": cfg,
            "start_at": float(start_at) if start_at else None,
            "status": "pending",
            "enqueued_at": time.time(),
            "target": cfg.get("target") or None,
        }

    async def _enqueue_distributed(
        self, cfg: dict, dist: dict, start_at: float | None, actor: str | None = None
    ) -> dict:
        sync_every = max(1, int(dist.get("sync_every") or 50_000))
        base = (cfg.get("name") or cfg.get("stage") or "dist").strip() or "dist"
        group = self._unique_run_name(f"{base}_dist")
        self._dist.setdefault(group, {"rounds": {}})

        base_seed = int(cfg.get("seed") or 0)
        base_name = (cfg.get("name") or "").strip()

        devices = [
            d for d in (dist.get("devices") or [])
            if int(d.get("n_envs") or 0) >= 1
        ]
        if len(devices) > 1:
            assignments = [(d.get("target") or "any", int(d["n_envs"])) for d in devices]
        else:
            shards = max(2, int(dist.get("shards") or 2))
            assignments = [(cfg.get("target") or "any", int(cfg.get("n_envs") or 16))
                           for _ in range(shards)]
        shards = len(assignments)

        items = []
        for i, (target, n_envs) in enumerate(assignments):
            shard_cfg = {k: v for k, v in cfg.items() if k != "distributed"}
            shard_cfg["dist_group"] = group
            shard_cfg["dist_sync_every"] = sync_every
            shard_cfg["dist_shards"] = shards
            shard_cfg["seed"] = base_seed + i
            shard_cfg["target"] = target
            shard_cfg["n_envs"] = n_envs
            if base_name:
                shard_cfg["name"] = f"{base_name}_shard{i}"
                shard_cfg["version"] = cfg.get("version") or "1"
            else:
                shard_cfg["name"] = f"{group}_shard{i}"
            items.append(self._make_queue_item(shard_cfg, start_at))

        self._queue.extend(items)
        self._save_queue()
        self._audit("enqueue", group, actor, source="queue",
                    detail=f"distributed shards={shards}")
        await self._bc.broadcast(self.queue_msg())
        return {"ok": True, "group": group, "shards": shards, "items": items}

    async def remove_queue_item(self, item_id: str) -> dict:
        self._queue = [q for q in self._queue if q["id"] != item_id]
        self._save_queue()
        await self._bc.broadcast(self.queue_msg())
        return {"ok": True}

    async def clear_queue(self) -> dict:
        self._queue = []
        self._save_queue()
        await self._bc.broadcast(self.queue_msg())
        return {"ok": True}

    def _next_ready_item(self) -> dict | None:
        now = time.time()
        for q in self._queue:
            if q.get("status") != "pending":
                continue
            start_at = q.get("start_at")
            if start_at and start_at > now:
                return None
            if q.get("target") not in (None, "any", "server"):
                continue
            return q
        return None

    async def _scheduler_task(self) -> None:
        while True:
            await asyncio.sleep(1.0)
            if not self._settings.enable_local_worker:
                continue
            while len(self._local_active()) < self._settings.local_slots:
                item = self._next_ready_item()
                if item is None:
                    break
                launch_cfg = self._batch_stop(item, self._settings.local_slots)
                if launch_cfg is None:
                    self._expire_item(item)
                    self._save_queue()
                    await self._bc.broadcast(self.queue_msg())
                    continue
                item["status"] = "running"
                self._save_queue()
                await self._bc.broadcast(self.queue_msg())
                result = await self.launch(launch_cfg, actor=f"queue:{item['id']}")
                if result.get("ok"):
                    self._queue = [q for q in self._queue if q["id"] != item["id"]]
                else:
                    item["status"] = "failed"
                    item["message"] = result.get("message", "launch failed")
                    log.warning("Queued item %s failed to launch: %s", item["id"], item["message"])
                    self._save_queue()
                    await self._bc.broadcast(self.queue_msg())
                    break
                self._save_queue()
                await self._bc.broadcast(self.queue_msg())

    def devices_msg(self) -> dict:
        return {"type": "devices", "devices": self._devices.list_public()}

    @staticmethod
    def _model_config(cfg: dict, *, name: str, version: str, stage: str, n_envs: int,
                      seed: int, domain_rand: bool, resume_from) -> ModelConfig:
        return ModelConfig(
            name=name,
            version=version,
            algo=cfg.get("algo") or "ppo",
            algo_params=cfg.get("algo_params") or {},
            stage=stage,
            full_training_split=cfg.get("full_training_split"),
            n_envs=n_envs,
            seed=seed,
            domain_rand=domain_rand,
            stop=cfg.get("stop"),
            hyperparams=cfg.get("hyperparams") or {},
            net_arch=cfg.get("net_arch") or [64, 64],
            reward_weights=cfg.get("reward_weights") or {},
            reward_profile=cfg.get("reward_profile") or "pws",
            save_step_checkpoints=bool(cfg.get("save_step_checkpoints", False)),
            resume_from=resume_from,
            group=(str(cfg.get("group")).strip() or None) if cfg.get("group") else None,
        )

    def _prepare_run(self, config: dict, created_by: str) -> tuple[str, Path, ModelConfig]:
        stage = str(config.get("stage") or "APPROACH_STATIC_BALL")
        name = (config.get("name") or "").strip()
        version = (config.get("version") or "1").strip() or "1"
        if name:
            run_name = self._unique_run_name(run_name_for(name, version))
        else:
            run_name = self._unique_run_name(f"{stage}_seed{int(config.get('seed') or 0)}")
        dr = config.get("domain_rand")
        model_cfg = self._model_config(
            config, name=name or run_name, version=version, stage=stage,
            n_envs=int(config.get("n_envs") or 16),
            seed=int(config.get("seed") or 0),
            domain_rand=True if dr is None else bool(dr),
            resume_from=config.get("resume_from"),
        )
        ckpt_root = self._base_dir / "checkpoints"
        config_path = write_config(ckpt_root, run_name, model_cfg.model_dump())
        write_meta(ckpt_root, run_name, launch_meta(model_cfg, run_name, created_by))
        return run_name, config_path, model_cfg

    async def lease_for_worker(
        self, device_id: str, *, cores: int | None = None, capacity: int | None = None,
        features: set[str] | frozenset[str] = frozenset(),
    ) -> dict | None:
        """Atomically hand the next ready *train* job to a guest device."""
        async with self._lease_lock:
            now = time.time()
            self._devices.touch(device_id, cores=cores, capacity=capacity)
            await self._bc.broadcast(self.devices_msg())
            pub = self._devices.public(device_id) if device_id else None
            dev = pub["name"] if pub else "device"
            effective = pub["effective_slots"] if pub else 1
            if pub and len(pub["current_jobs"]) >= effective:
                return None
            for q in self._queue:
                if q.get("status") != "pending":
                    continue
                start_at = q.get("start_at")
                if start_at and start_at > now:
                    return None
                if str(q.get("mode", "train")) != "train":
                    continue
                if q.get("orphan_run") and q.get("orphan_until", 0) > now:
                    continue
                target = q.get("target")
                if target not in (None, "any") and target != device_id:
                    continue
                resume = q["config"].get("resume_from")
                if resume:
                    if "resume" not in features:
                        continue
                    if self.checkpoint_path(str(resume.get("run", "")),
                                            str(resume.get("checkpoint", ""))) is None:
                        q["status"] = "failed"
                        q["message"] = (f"Checkpoint not found: "
                                        f"{resume.get('run')}/{resume.get('checkpoint')}")
                        self._save_queue()
                        await self._bc.broadcast(self.queue_msg())
                        continue
                launch_cfg = self._batch_stop(q, effective, now=now)
                if launch_cfg is None:
                    self._expire_item(q)
                    self._save_queue()
                    await self._bc.broadcast(self.queue_msg())
                    continue
                run_name, _path, model_cfg = self._prepare_run(launch_cfg, created_by=dev)
                stop_args, _meta = self._resolve_stop(launch_cfg.get("stop"),
                                                      model_cfg.stop.value if model_cfg.stop else 200_000)
                if stop_args is None:
                    stop_args = ["--timesteps", "200000"]
                q["status"] = "running"
                q["leased_by"] = device_id
                q["lease_deadline"] = now + LEASE_TTL
                q["run_name"] = run_name
                q.pop("orphan_run", None)
                q.pop("orphan_device", None)
                q.pop("orphan_until", None)
                self._save_queue()
                write_meta(self._base_dir / "checkpoints", run_name, {"device_id": device_id})
                self._devices.touch(device_id, add_job=run_name)
                self._active[run_name] = self._leased_active_entry(
                    q, run_name, device_id, model_cfg, now)
                self._audit("launch", run_name, dev, source="device")
                await self._bc.broadcast(self.queue_msg())
                await self._bc.broadcast(self.devices_msg())
                await self._bc.broadcast(self.models_msg())
                await self._bc.broadcast(self.active_runs_msg())
                job = {
                    "run_name": run_name,
                    "config": model_cfg.model_dump(),
                    "stop_args": stop_args,
                    "viz": bool(q["config"].get("viz")),
                    "max_slots": effective,
                }
                if resume:
                    job["resume_from"] = {"run": str(resume["run"]),
                                          "checkpoint": str(resume["checkpoint"])}
                if q["config"].get("dist_group"):
                    job["fed"] = {
                        "group": q["config"]["dist_group"],
                        "every": int(q["config"].get("dist_sync_every") or 50_000),
                        "shards": int(q["config"].get("dist_shards") or 1),
                    }
                return job
            return None

    async def worker_heartbeat(self, device_id: str, run_name: str) -> dict:
        """Renew a lease and tell the worker whether its run has been asked to stop."""
        cancel = False
        leased = False
        async with self._lease_lock:
            for q in self._queue:
                if (q.get("run_name") == run_name and q.get("leased_by") == device_id
                        and q.get("status") == "running"):
                    q["lease_deadline"] = time.time() + LEASE_TTL
                    cancel = bool(q.get("cancel_requested"))
                    leased = True
                    self._save_queue()
                    break
            else:
                for q in self._queue:
                    if (q.get("status") == "pending" and q.get("orphan_run") == run_name
                            and q.get("orphan_device") == device_id):
                        q["status"] = "running"
                        q["leased_by"] = device_id
                        q["run_name"] = run_name
                        q["lease_deadline"] = time.time() + LEASE_TTL
                        q.pop("orphan_run", None)
                        q.pop("orphan_device", None)
                        q.pop("orphan_until", None)
                        leased = True
                        self._save_queue()
                        log.info("Device %s reclaimed lease for %s", device_id, run_name)
                        break
            if leased and run_name not in self._active:
                q_item = next(q for q in self._queue if q.get("run_name") == run_name
                              and q.get("leased_by") == device_id)
                model_cfg = self._model_config_for_run(run_name)
                if model_cfg is not None:
                    self._active[run_name] = self._leased_active_entry(
                        q_item, run_name, device_id, model_cfg, time.time())
        if not leased and not self._device_owns_run(run_name, device_id):
            return {"ok": False, "leased": False, "cancel": False,
                    "message": "Run is not leased by this device."}
        self._devices.touch(device_id, add_job=run_name)
        entry = self._active.get(run_name)
        if entry is not None and cancel:
            entry["state"] = "stopping"
        await self._bc.broadcast(self.devices_msg())
        effective = self._devices.public(device_id)["effective_slots"] if device_id else 1
        return {"ok": True, "leased": leased, "cancel": cancel, "max_slots": effective}

    def _leased_active_entry(self, q: dict, run_name: str, device_id: str,
                             model_cfg: ModelConfig, started_at: float) -> dict:
        return {
            "run_name": run_name, "device": device_id, "run_type": "train",
            "state": "running", "phase": "leased", "num_timesteps": 0,
            "stage": model_cfg.stage, "model_name": model_cfg.name,
            "model_version": model_cfg.version, "n_envs": model_cfg.n_envs,
            "seed": model_cfg.seed, "domain_rand": model_cfg.domain_rand,
            "viz": bool(q["config"].get("viz")),
            "started_at": started_at, "cancel_requested": False,
            "dist_group": q["config"].get("dist_group"),
        }

    def _model_config_for_run(self, run_name: str) -> ModelConfig | None:
        try:
            cfg = json.loads((self._base_dir / "checkpoints" / run_name / "config.json").read_text())
            return ModelConfig(**cfg)
        except Exception:  # noqa: BLE001
            return None

    def _device_owns_run(self, run: str, device_id: str) -> bool:
        if not device_id or not self._is_safe_name(run):
            return False
        if self._is_run_leased_by(run, device_id):
            return True
        if any(q.get("run_name") == run and q.get("status") == "running"
               for q in self._queue):
            return False
        if run in self._active and self._active[run].get("device") not in (None, device_id):
            return False
        meta = read_meta(self._base_dir / "checkpoints", run) or {}
        owner = meta.get("device_id")
        if owner:
            return owner == device_id
        pub = self._devices.public(device_id)
        return bool(pub and meta.get("created_by") and meta.get("created_by") == pub.get("name"))

    def _is_run_leased_by(self, run: str, device_id: str) -> bool:
        return any(
            q.get("run_name") == run and q.get("leased_by") == device_id
            and q.get("status") == "running"
            for q in self._queue
        )

    async def worker_complete(
        self, device_id: str, run_name: str, status: str,
        timesteps_trained: int | None = None, best_eval: float | None = None,
    ) -> dict:
        """A guest finished (or failed) a leased job: finalise metadata + free the slot."""
        if not self._is_safe_name(run_name):
            return {"ok": False, "message": "Invalid run name."}
        if not self._device_owns_run(run_name, device_id):
            return {"ok": False, "message": "Run is not leased by this device."}
        ckpt_root = self._base_dir / "checkpoints"
        meta = {"status": status}
        if timesteps_trained is not None:
            meta["timesteps_trained"] = int(timesteps_trained)
        if best_eval is not None:
            meta["best_eval"] = float(best_eval)
        write_meta(ckpt_root, run_name, meta)
        async with self._lease_lock:
            self._queue = [
                q for q in self._queue
                if not (q.get("run_name") == run_name and q.get("leased_by") == device_id)
                and not (q.get("status") in ("pending", "failed")
                         and q.get("orphan_run") == run_name)
            ]
            self._save_queue()
        gone = self._active.pop(run_name, None)
        if gone is not None:
            self._drop_dist_group_if_idle(gone.get("dist_group"))
        self._devices.touch(device_id, remove_job=run_name)
        self._audit("complete", run_name, device_id, source="device", detail=f"status={status}")
        await self._bc.broadcast(self.queue_msg())
        await self._bc.broadcast(self.devices_msg())
        await self._bc.broadcast(self.models_msg())
        await self._bc.broadcast(self.runs_msg())
        await self._bc.broadcast(self.active_runs_msg())
        return {"ok": True}

    async def save_uploaded_checkpoint(
        self, device_id: str, run: str, filename: str, data: bytes
    ) -> dict:
        """Store a checkpoint uploaded by the guest worker that holds the run's lease."""
        if not self._is_safe_name(run) or not self._is_safe_name(filename):
            return {"ok": False, "message": "Invalid reference."}
        if not filename.endswith(".zip"):
            return {"ok": False, "message": "Only .zip checkpoints may be uploaded."}
        if not self._device_owns_run(run, device_id):
            return {"ok": False, "message": "Run is not leased by this device."}
        run_dir = self._base_dir / "checkpoints" / run
        run_dir.mkdir(parents=True, exist_ok=True)
        try:
            (run_dir / filename).write_bytes(data)
        except OSError as exc:
            return {"ok": False, "message": str(exc)}
        await self._bc.broadcast(self.models_msg())
        await self._bc.broadcast(self.runs_msg())
        return {"ok": True}

    async def _lease_reaper_task(self) -> None:
        while True:
            await asyncio.sleep(5.0)
            await self._reap_expired_leases(time.time())

    async def _reap_expired_leases(self, now: float) -> None:
        changed = False
        async with self._lease_lock:
            for q in self._queue:
                leased_by = q.get("leased_by")
                if (q.get("status") == "running" and leased_by
                        and q.get("lease_deadline", 0) < now):
                    q["attempts"] = q.get("attempts", 0) + 1
                    run_name = q.pop("run_name", None)
                    if run_name:
                        q["orphan_run"] = run_name
                        q["orphan_device"] = leased_by
                        q["orphan_until"] = now + LEASE_TTL
                    q.pop("leased_by", None)
                    q.pop("lease_deadline", None)
                    q.pop("cancel_requested", None)
                    if q["attempts"] >= MAX_LEASE_ATTEMPTS:
                        q["status"] = "failed"
                        q["message"] = "Lease expired (worker went away)."
                    else:
                        q["status"] = "pending"
                    if run_name:
                        gone = self._active.pop(run_name, None)
                        if gone is not None:
                            self._drop_dist_group_if_idle(gone.get("dist_group"))
                    self._devices.touch(leased_by, remove_job=run_name)
                    log.info("Reclaimed lease for %s from device %s", run_name, leased_by)
                    changed = True
            if changed:
                self._save_queue()
        if changed:
            await self._bc.broadcast(self.queue_msg())
            await self._bc.broadcast(self.devices_msg())
            await self._bc.broadcast(self.active_runs_msg())

    DIST_ROUND_TIMEOUT = 120.0

    async def dist_push(
        self, group: str, rnd: int, shard: str, shards: int, data: bytes, weight: float = 1.0
    ) -> dict:
        """Store one shard's weights for a round; average once the quorum has arrived."""
        from bucky import fedavg

        async with self._dist_lock:
            g = self._dist.setdefault(group, {"rounds": {}})
            for old in [r for r in g["rounds"] if r < rnd - 1]:
                g["rounds"].pop(old, None)
            rs = g["rounds"].setdefault(
                rnd, {"pushes": {}, "averaged": None, "first_at": time.time()}
            )
            if rs["averaged"] is None:
                rs["pushes"][shard] = (fedavg.from_npz_bytes(data), float(weight))
                if len(rs["pushes"]) >= max(1, shards):
                    rs["averaged"] = fedavg.to_npz_bytes(self._average_round(rs["pushes"]))
                    rs["pushes"] = {}
        return {"ok": True}

    @staticmethod
    def _average_round(pushes: dict) -> dict:
        from bucky import fedavg

        states = [arrays for arrays, _w in pushes.values()]
        weights = [w for _a, w in pushes.values()]
        return fedavg.average_arrays(states, weights=weights)

    async def dist_pull(self, group: str, rnd: int) -> bytes | None:
        """Return the round's averaged weights, or None if not ready yet."""
        from bucky import fedavg

        async with self._dist_lock:
            g = self._dist.get(group)
            if not g:
                return None
            rs = g["rounds"].get(rnd)
            if not rs:
                return None
            if rs["averaged"] is not None:
                return rs["averaged"]
            if rs["pushes"] and time.time() - rs["first_at"] > self.DIST_ROUND_TIMEOUT:
                rs["averaged"] = fedavg.to_npz_bytes(self._average_round(rs["pushes"]))
                rs["pushes"] = {}
                return rs["averaged"]
            return None

    def _drop_dist_group_if_idle(self, group: str | None) -> None:
        if not group:
            return
        if any(e.get("dist_group") == group for e in self._active.values()):
            return
        self._dist.pop(group, None)

    def runs_msg(self) -> dict:
        """List existing runs and their .zip checkpoints (for the resume picker)."""
        runs = []
        ckpt_root = self._base_dir / "checkpoints"
        if ckpt_root.is_dir():
            for d in sorted(ckpt_root.iterdir()):
                if d.is_dir():
                    files = sorted(f.name for f in d.glob("*.zip"))
                    if files:
                        runs.append({"run": d.name, "checkpoints": files})
        return {"type": "runs", "runs": runs}

    def models_msg(self) -> dict:
        """Enriched model list (name/version/config/best-eval) for the admin panel."""
        return {
            "type": "models",
            "models": list_models(self._base_dir / "checkpoints", self._base_dir / "runs"),
        }

    async def delete_model(self, run: str, actor: str | None = None) -> dict:
        """Delete a whole run directory (all checkpoints + sidecars)."""
        if not self._is_safe_name(run):
            return {"ok": False, "message": "Invalid run name."}
        run_dir = self._base_dir / "checkpoints" / run
        if not run_dir.is_dir():
            return {"ok": False, "message": "Run not found."}
        import shutil
        shutil.rmtree(run_dir, ignore_errors=True)
        shutil.rmtree(self._base_dir / "runs" / run, ignore_errors=True)
        self._audit("delete", run, actor, source="server")
        await self._bc.broadcast(self.models_msg())
        await self._bc.broadcast(self.runs_msg())
        return {"ok": True}

    async def delete_checkpoint(self, run: str, checkpoint: str) -> dict:
        """Delete a single checkpoint file within a run."""
        if not self._is_safe_name(run) or not self._is_safe_name(checkpoint):
            return {"ok": False, "message": "Invalid reference."}
        path = self._base_dir / "checkpoints" / run / checkpoint
        if not path.is_file():
            return {"ok": False, "message": "Checkpoint not found."}
        try:
            path.unlink()
        except OSError as exc:
            return {"ok": False, "message": str(exc)}
        await self._bc.broadcast(self.models_msg())
        await self._bc.broadcast(self.runs_msg())
        return {"ok": True}

    async def prune_step_checkpoints(self, run: str) -> dict:
        """Delete the periodic ``*_steps.zip`` snapshots in a run, keeping the best/final/opponent checkpoints."""
        if not self._is_safe_name(run):
            return {"ok": False, "message": "Invalid run name."}
        run_dir = self._base_dir / "checkpoints" / run
        if not run_dir.is_dir():
            return {"ok": False, "message": "Run not found."}
        removed = 0
        for f in run_dir.glob("*_steps.zip"):
            try:
                f.unlink()
                removed += 1
            except OSError:
                pass
        await self._bc.broadcast(self.models_msg())
        await self._bc.broadcast(self.runs_msg())
        return {"ok": True, "removed": removed}

    def checkpoint_path(self, run: str, checkpoint: str) -> Path | None:
        """Resolve a checkpoint to an absolute path, or None if unsafe/missing."""
        if not self._is_safe_name(run) or not self._is_safe_name(checkpoint):
            return None
        path = self._base_dir / "checkpoints" / run / checkpoint
        return path if path.is_file() else None

    def _row_to_tournament(self, row) -> dict:
        return {
            "id": row["id"], "created_at": row["created_at"], "created_by": row["created_by"],
            "status": row["status"], "config": json.loads(row["config"]),
            "standings": json.loads(row["standings"]) if row["standings"] else None,
            "progress": json.loads(row["progress"]) if row["progress"] else None,
        }

    def _tournament_row(self, tid: str) -> dict | None:
        row = self._db.query_one("SELECT * FROM tournaments WHERE id=?", (tid,))
        return self._row_to_tournament(row) if row else None

    def get_tournament(self, tid: str) -> dict | None:
        """Live in-memory state if the tournament is running, else the persisted row."""
        return self._tournaments.get(tid) or self._tournament_row(tid)

    def list_tournaments(self, limit: int = 20) -> list[dict]:
        rows = self._db.query(
            "SELECT * FROM tournaments ORDER BY created_at DESC LIMIT ?", (int(limit),))
        return [self._row_to_tournament(r) for r in rows]

    def tournament_status_msg(self, tid: str | None = None) -> dict:
        """Latest tournament state for the stream."""
        if tid is not None:
            state = self.get_tournament(tid)
        elif self._tournaments:
            state = max(self._tournaments.values(), key=lambda t: t.get("created_at", 0))
        else:
            row = self._db.query_one("SELECT * FROM tournaments ORDER BY created_at DESC LIMIT 1")
            state = self._row_to_tournament(row) if row else None
        return {"type": "tournament_status", "tournament": state}

    def _persist_tournament(self, state: dict) -> None:
        self._db.execute(
            "INSERT INTO tournaments (id, created_at, created_by, status, config, standings, "
            "progress) VALUES (?,?,?,?,?,?,?) "
            "ON CONFLICT(id) DO UPDATE SET status=excluded.status, standings=excluded.standings, "
            "progress=excluded.progress",
            (state["id"], state["created_at"], state.get("created_by"), state["status"],
             json.dumps(state["config"]),
             json.dumps(state["standings"]) if state.get("standings") else None,
             json.dumps(state.get("progress")) if state.get("progress") else None),
        )

    def stop_tournament(self, tid: str, actor: str | None = None) -> dict:
        if self.get_tournament(tid) is None:
            return {"ok": False, "message": "Tournament not found."}
        self._tournament_stops.add(tid)
        self._audit("tournament_stop", tid, actor)
        return {"ok": True}

    def _resolve_entrant(self, ent: dict) -> tuple[str, str]:
        run = str(ent.get("run", "")).strip()
        ckpt = str(ent.get("checkpoint", "")).strip()
        label = str(ent.get("label") or "").strip()
        if run in ("classical", "fsm", "apf", "bt"):
            return (label or run, run)
        path = self.checkpoint_path(run, ckpt)
        if path is None:
            raise ValueError(f"checkpoint not found: {run}/{ckpt}")
        return (label or run, str(path))

    async def launch_tournament(self, cfg: dict, actor: str | None = None) -> dict:
        """Start a headless round-robin over the entrants; stream standings as they roll in."""
        import secrets

        entrants = cfg.get("entrants") or []
        if len(entrants) < 2:
            return {"ok": False, "message": "Need at least 2 entrants."}
        try:
            resolved = [self._resolve_entrant(e) for e in entrants]
        except ValueError as e:
            return {"ok": False, "message": str(e)}
        seen: dict[str, int] = {}
        uniq: list[dict] = []
        for label, path in resolved:
            if label in seen:
                seen[label] += 1
                label = f"{label}#{seen[label]}"
            else:
                seen[label] = 0
            uniq.append({"label": label, "path": path})

        tid = secrets.token_hex(6)
        config = {
            "entrants": uniq,
            "matches_per_pairing": max(1, int(cfg.get("matches_per_pairing", 5))),
            "seed": int(cfg.get("seed", 0)),
            "max_steps": int(cfg.get("max_steps", 200_000)),
            "workers": max(1, min(int(cfg.get("workers", 1) or 1),
                                  max(1, (os.cpu_count() or 2) // 2))),
        }
        state = {"id": tid, "created_at": time.time(), "created_by": actor, "status": "running",
                 "config": config, "standings": None,
                 "progress": {"match": 0, "total": 0, "pairing": ""}}
        self._tournaments[tid] = state
        self._persist_tournament(state)
        self._audit("tournament_launch", tid, actor, detail=f"{len(uniq)} entrants")
        self._tasks.append(asyncio.create_task(self._run_tournament(tid)))
        await self._bc.broadcast(self.tournament_status_msg(tid))
        return {"ok": True, "id": tid}

    async def _run_tournament(self, tid: str) -> None:
        state = self._tournaments[tid]
        cfg = state["config"]
        loop = asyncio.get_running_loop()

        def _work() -> dict:
            from bucky.eval.tournament import run_round_robin
            from bucky.policies import PolicyRef, load_policy

            workers = int(cfg.get("workers", 1) or 1)
            refs = [(e["label"], PolicyRef(path=e["path"], label=e["label"]))
                    for e in cfg["entrants"]]
            entrants = refs if workers > 1 else [(lbl, load_policy(r)) for lbl, r in refs]

            def _emit():
                asyncio.create_task(self._bc.broadcast(self.tournament_status_msg(tid)))

            def on_update(live, progress):
                state["standings"] = live.to_dict()
                state["progress"] = progress
                loop.call_soon_threadsafe(_emit)

            result = run_round_robin(
                entrants, matches_per_pairing=cfg["matches_per_pairing"], seed=cfg["seed"],
                max_steps=cfg["max_steps"], workers=workers, on_update=on_update,
                should_stop=lambda: tid in self._tournament_stops)
            return result.to_dict()

        try:
            state["standings"] = await asyncio.to_thread(_work)
            state["status"] = "stopped" if tid in self._tournament_stops else "done"
        except Exception as exc:  # noqa: BLE001
            log.exception("tournament %s failed", tid)
            state["status"] = "error"
            state["error"] = str(exc)
        finally:
            self._tournament_stops.discard(tid)
            self._persist_tournament(state)
            await self._bc.broadcast(self.tournament_status_msg(tid))

    def status_msg(self, message: str | None = None) -> dict:
        """Legacy single-run status: surfaces a *primary* run (a local server run if any, else the first active run)..."""
        local = self._local_active()
        primary = local[0] if local else next(iter(self._active.values()), None)
        if primary is None:
            msg = {"type": "status", "state": "idle",
                   "trainer_connected": self._ingest_conns > 0}
        else:
            msg = {"type": "status", "trainer_connected": self._ingest_conns > 0,
                   **self._public_run(primary)}
            msg.setdefault("state", "running")
        if message is not None:
            msg["message"] = message
        return msg
