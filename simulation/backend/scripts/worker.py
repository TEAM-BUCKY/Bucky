#!/usr/bin/env python
from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import requests

BASE_DIR = Path(__file__).resolve().parent.parent
POLL_INTERVAL = 5.0
HEARTBEAT_INTERVAL = 5.0
UPLOAD_ATTEMPTS = 3


def _api_base(server: str) -> str:
    base = server.rstrip("/")
    if not base.endswith("/api"):
        base += "/api"
    return base


def _ws_ingest(api_base: str, run: str) -> str:
    ws = api_base.replace("https://", "wss://").replace("http://", "ws://")
    return f"{ws}/ingest?run={run}"


class Worker:
    def __init__(self, server: str, token: str, slots: int | None = None,
                 device: str = "cpu") -> None:
        self.api = _api_base(server)
        self.token = token
        self.cores = os.cpu_count() or 1
        self.capacity = max(1, self.cores // 8)
        self.headers = {
            "X-Device-Token": token,
            "X-Worker-Cores": str(self.cores),
            "X-Worker-Capacity": str(self.capacity),
            "X-Worker-Features": "resume",
        }
        self.slots_ceiling = max(1, slots) if slots else self.cores
        self._server_slots: int | None = None
        self.device = device

    def _effective_slots(self) -> int:
        budget = self._server_slots if self._server_slots else self.capacity
        return max(1, min(self.slots_ceiling, budget))

    def lease(self) -> dict | None:
        r = requests.post(f"{self.api}/worker/lease", headers=self.headers, timeout=30)
        if r.status_code == 204:
            return None
        r.raise_for_status()
        return r.json()

    def heartbeat(self, run_name: str) -> dict | None:
        """Renew the lease; return the server's response ({'cancel': bool}) or None."""
        try:
            r = requests.post(f"{self.api}/worker/heartbeat", headers=self.headers,
                              json={"run_name": run_name}, timeout=15)
            return r.json() if r.ok else None
        except (requests.RequestException, ValueError):
            return None

    def complete(self, run_name: str, status: str, steps, best_eval) -> None:
        requests.post(f"{self.api}/worker/complete", headers=self.headers, json={
            "run_name": run_name, "status": status,
            "timesteps_trained": steps, "best_eval": best_eval,
        }, timeout=30)

    def upload(self, run_name: str, path: Path) -> None:
        for attempt in range(1, UPLOAD_ATTEMPTS + 1):
            try:
                with path.open("rb") as fh:
                    r = requests.post(
                        f"{self.api}/models/{run_name}/upload",
                        headers=self.headers,
                        files={"file": (path.name, fh, "application/octet-stream")},
                        data={"filename": path.name},
                        timeout=300,
                    )
                if r.status_code == 400:
                    try:
                        detail = r.json().get("detail")
                    except ValueError:
                        detail = r.text
                    raise requests.HTTPError(f"400 {detail}", response=r)
                r.raise_for_status()
                return
            except requests.HTTPError:
                raise
            except requests.RequestException:
                if attempt == UPLOAD_ATTEMPTS:
                    raise
                time.sleep(2.0 * attempt)

    def fetch_checkpoint(self, run: str, checkpoint: str) -> Path:
        """Download a server checkpoint to resume from."""
        dest_dir = BASE_DIR / "state" / "resume_cache"
        dest_dir.mkdir(parents=True, exist_ok=True)
        dest = dest_dir / f"{run}__{checkpoint}"
        tmp = dest.with_suffix(dest.suffix + ".part")
        with requests.get(f"{self.api}/worker/checkpoint/{run}/{checkpoint}",
                          headers=self.headers, stream=True, timeout=300) as r:
            r.raise_for_status()
            with tmp.open("wb") as fh:
                for chunk in r.iter_content(chunk_size=1 << 20):
                    fh.write(chunk)
        tmp.replace(dest)
        return dest

    def run_job(self, job: dict) -> None:
        run_name = job["run_name"]
        config = job["config"]
        stop_args = job.get("stop_args") or ["--timesteps", "200000"]
        print(f"[worker] leased job {run_name}", flush=True)

        run_dir = BASE_DIR / "checkpoints" / run_name
        run_dir.mkdir(parents=True, exist_ok=True)
        cfg_path = run_dir / "config.json"
        cfg_path.write_text(json.dumps(config, indent=2))

        ingest = _ws_ingest(self.api, run_name)
        args = [
            sys.executable, "scripts/train.py",
            "--config", str(cfg_path),
            "--run-name", run_name,
            "--stream-url", ingest,
            "--stream-token", self.token,
            "--device", self.device,
            *stop_args,
        ]
        if job.get("viz"):
            args.append("--viz")
        resume_path: Path | None = None
        resume = job.get("resume_from")
        if resume:
            try:
                resume_path = self.fetch_checkpoint(str(resume["run"]), str(resume["checkpoint"]))
            except (requests.RequestException, OSError) as exc:
                print(f"[worker] resume download failed for {run_name}: {exc}", flush=True)
                try:
                    self.complete(run_name, "failed", 0, None)
                except requests.RequestException:
                    pass
                return
            args += ["--resume-from", str(resume_path)]
        fed = job.get("fed")
        if fed:
            args += [
                "--fed-server", self.api,
                "--fed-token", self.token,
                "--fed-group", str(fed["group"]),
                "--fed-every", str(fed.get("every", 50000)),
                "--fed-shards", str(fed.get("shards", 1)),
            ]
        proc = subprocess.Popen(args, cwd=str(BASE_DIR), start_new_session=True)

        stop_hb = threading.Event()
        cancelled = threading.Event()
        lease_warned = threading.Event()

        def _beat() -> None:
            while not stop_hb.wait(HEARTBEAT_INTERVAL):
                resp = self.heartbeat(run_name)
                if resp and resp.get("leased") is False and not lease_warned.is_set():
                    lease_warned.set()
                    print(f"[worker] server no longer lists {run_name} as leased to this "
                          f"device; will still deliver its checkpoints", flush=True)
                if resp and resp.get("max_slots"):
                    self._server_slots = int(resp["max_slots"])
                if resp and resp.get("cancel") and not cancelled.is_set():
                    cancelled.set()
                    print(f"[worker] stop requested for {run_name}; signalling trainer", flush=True)
                    try:
                        proc.send_signal(signal.SIGINT)
                    except ProcessLookupError:
                        pass

        hb = threading.Thread(target=_beat, daemon=True)
        hb.start()
        try:
            code = proc.wait()
            if cancelled.is_set():
                status = "stopped"
            else:
                status = "done" if code == 0 else "failed"
            self._finish(run_name, run_dir, status, upload=(code == 0))
        finally:
            stop_hb.set()
            if resume_path is not None:
                resume_path.unlink(missing_ok=True)
        print(f"[worker] job {run_name} finished ({status})", flush=True)

    def _finish(self, run_name: str, run_dir: Path, status: str, *, upload: bool) -> bool:
        steps, best = self._read_local_meta(run_dir)
        ok = True
        if upload:
            ok = self._upload_checkpoints(run_name, run_dir)
        try:
            r = requests.post(f"{self.api}/worker/complete", headers=self.headers, json={
                "run_name": run_name, "status": status,
                "timesteps_trained": steps, "best_eval": best,
            }, timeout=30)
            body = r.json() if r.ok else {}
            if not r.ok or body.get("ok") is False:
                ok = False
                print(f"[worker] complete refused for {run_name}: "
                      f"{body.get('message') or r.status_code}", flush=True)
        except (requests.RequestException, ValueError) as exc:
            ok = False
            print(f"[worker] complete failed for {run_name}: {exc}", flush=True)
        return ok

    def deliver(self, run_name: str) -> bool:
        """Re-send a finished local run's checkpoints + completion to the server."""
        run_dir = BASE_DIR / "checkpoints" / run_name
        if not any(run_dir.glob("*.zip")):
            print(f"[worker] no checkpoints found in {run_dir}", flush=True)
            return False
        try:
            status = json.loads((run_dir / "meta.json").read_text()).get("status") or "done"
        except Exception:  # noqa: BLE001
            status = "done"
        if status == "training":
            status = "stopped"
        ok = self._finish(run_name, run_dir, status, upload=True)
        print(f"[worker] deliver {run_name}: {'ok' if ok else 'INCOMPLETE'}", flush=True)
        return ok

    def _read_local_meta(self, run_dir: Path):
        try:
            meta = json.loads((run_dir / "meta.json").read_text())
            return meta.get("timesteps_trained"), meta.get("best_eval")
        except Exception:  # noqa: BLE001
            return None, None

    def _upload_checkpoints(self, run_name: str, run_dir: Path) -> bool:
        ok = True
        for zip_path in sorted(run_dir.glob("*.zip")):
            try:
                self.upload(run_name, zip_path)
                print(f"[worker] uploaded {zip_path.name}", flush=True)
            except requests.RequestException as exc:
                ok = False
                print(f"[worker] upload failed for {zip_path.name}: {exc}", flush=True)
        if not ok:
            print(f"[worker] retry later with: uv run python scripts/worker.py "
                  f"--server <url> --token <token> --deliver {run_name}", flush=True)
        return ok

    def _safe_run(self, job: dict) -> None:
        try:
            self.run_job(job)
        except Exception as exc:  # noqa: BLE001
            print(f"[worker] job error: {exc}", flush=True)

    def serve_forever(self) -> None:
        print(f"[worker] polling {self.api} for jobs… "
              f"({self.cores} cores, recommend {self.capacity} slot(s); "
              f"local ceiling {self.slots_ceiling}; server sets the live cap)",
              flush=True)
        active: dict[str, threading.Thread] = {}
        while True:
            for rn in [rn for rn, t in active.items() if not t.is_alive()]:
                del active[rn]

            if len(active) >= self._effective_slots():
                time.sleep(POLL_INTERVAL)
                continue

            try:
                job = self.lease()
            except requests.RequestException as exc:
                print(f"[worker] lease error: {exc}; retrying", flush=True)
                time.sleep(POLL_INTERVAL)
                continue
            if job is None:
                time.sleep(POLL_INTERVAL)
                continue

            if job.get("max_slots"):
                self._server_slots = int(job["max_slots"])

            run_name = job["run_name"]
            t = threading.Thread(target=self._safe_run, args=(job,), daemon=True)
            active[run_name] = t
            t.start()


def main() -> None:
    parser = argparse.ArgumentParser(description="Bucky distributed training worker")
    parser.add_argument("--server", default=os.getenv("BUCKY_SERVER", ""),
                        help="Server base URL, e.g. https://bucky.example.com")
    parser.add_argument("--token", default=os.getenv("BUCKY_DEVICE_TOKEN", ""),
                        help="Device token from the admin panel (Devices tab)")
    parser.add_argument("--slots", type=int, default=int(os.getenv("BUCKY_SLOTS", "0") or "0"),
                        help="Local hard ceiling on concurrent jobs (a safety cap for this "
                             "machine). Default 0 = no extra cap (use the core count); the "
                             "admin's per-device slider on the server is the primary, live "
                             "control and is honoured up to this ceiling.")
    parser.add_argument("--device", default=os.getenv("BUCKY_DEVICE", "cpu"),
                        choices=["cpu", "cuda", "auto"],
                        help="Torch device for this machine's trainer (default cpu, or "
                             "BUCKY_DEVICE). 'cuda'/'auto' opt this worker's GPU in — note "
                             "that for the tiny [64,64] MLP the GPU is often *slower* than "
                             "CPU because per-step host<->device copies dominate; benchmark "
                             "before relying on it.")
    parser.add_argument("--deliver", nargs="+", metavar="RUN",
                        help="Don't poll for work: re-upload the checkpoints of these "
                             "finished local runs (e.g. after a failed upload) and exit.")
    args = parser.parse_args()
    if not args.server or not args.token:
        sys.exit("Set --server and --token (or BUCKY_SERVER / BUCKY_DEVICE_TOKEN).")

    if args.deliver:
        w = Worker(args.server, args.token, slots=args.slots, device=args.device)
        sys.exit(0 if all([w.deliver(r) for r in args.deliver]) else 1)

    try:
        Worker(args.server, args.token, slots=args.slots, device=args.device).serve_forever()
    except KeyboardInterrupt:
        print("\n[worker] stopped.", flush=True)


if __name__ == "__main__":
    main()
