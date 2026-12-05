from __future__ import annotations

import hashlib
import json
import logging
import secrets
import time
from pathlib import Path

from .db import Database

log = logging.getLogger(__name__)

ONLINE_TTL = 30.0


def _hash(token: str) -> str:
    return hashlib.sha256(token.encode()).hexdigest()


class DeviceRegistry:
    def __init__(self, db: Database) -> None:
        self._db = db

    def _row_to_dict(self, row) -> dict:
        d = dict(row)
        try:
            d["current_jobs"] = json.loads(d.get("current_jobs") or "[]")
        except (TypeError, json.JSONDecodeError):
            d["current_jobs"] = []
        return d

    def _get(self, device_id: str) -> dict | None:
        row = self._db.query_one("SELECT * FROM devices WHERE id=?", (device_id,))
        return self._row_to_dict(row) if row else None

    def register(self, name: str) -> tuple[dict, str]:
        """Create a device and return ``(public_record, plaintext_token)``."""
        device_id = secrets.token_urlsafe(8)
        token = secrets.token_urlsafe(24)
        self._db.execute(
            """
            INSERT INTO devices (id, name, token_hash, created_at, last_seen, current_jobs)
            VALUES (?, ?, ?, ?, NULL, '[]')
            """,
            (device_id, (name or "device").strip() or "device", _hash(token), time.time()),
        )
        return self.public(device_id), token

    def revoke(self, device_id: str) -> bool:
        cur = self._db.execute("DELETE FROM devices WHERE id=?", (device_id,))
        return cur.rowcount > 0

    def rotate(self, device_id: str) -> str | None:
        """Issue a fresh token for an existing device, returning the plaintext."""
        if not self._get(device_id):
            return None
        token = secrets.token_urlsafe(24)
        self._db.execute(
            "UPDATE devices SET token_hash=? WHERE id=?", (_hash(token), device_id)
        )
        return token

    def verify(self, token: str) -> str | None:
        """Return the device id for a valid token, else ``None``."""
        if not token:
            return None
        h = _hash(token)
        for row in self._db.query("SELECT id, token_hash FROM devices"):
            if secrets.compare_digest(row["token_hash"], h):
                return row["id"]
        return None

    def touch(
        self,
        device_id: str,
        *,
        add_job: str | None = None,
        remove_job: str | None = None,
        cores: int | None = None,
        capacity: int | None = None,
    ) -> None:
        """Record a check-in (``last_seen``) and optionally add/remove a current job."""
        dev = self._get(device_id)
        if not dev:
            return
        jobs = set(dev.get("current_jobs") or [])
        if add_job:
            jobs.add(add_job)
        if remove_job:
            jobs.discard(remove_job)
        new_cores = int(cores) if cores else dev.get("reported_cores")
        new_capacity = int(capacity) if capacity else dev.get("reported_capacity")
        self._db.execute(
            "UPDATE devices SET last_seen=?, current_jobs=?, "
            "reported_cores=?, reported_capacity=? WHERE id=?",
            (time.time(), json.dumps(sorted(jobs)), new_cores, new_capacity, device_id),
        )

    def set_max_slots(self, device_id: str, n: int | None) -> bool:
        """Set the admin concurrency cap for a device (``None`` clears it)."""
        dev = self._get(device_id)
        if not dev:
            return False
        if n is not None:
            n = max(1, int(n))
            ceiling = dev.get("reported_cores")
            if ceiling:
                n = min(n, int(ceiling))
        self._db.execute(
            "UPDATE devices SET max_slots=? WHERE id=?", (n, device_id)
        )
        return True

    def public(self, device_id: str) -> dict:
        dev = self._get(device_id)
        if not dev:
            raise KeyError(device_id)
        last_seen = dev.get("last_seen")
        online = bool(last_seen and (time.time() - last_seen) < ONLINE_TTL)
        jobs = list(dev.get("current_jobs") or [])
        max_slots = dev.get("max_slots")
        reported_cores = dev.get("reported_cores")
        reported_capacity = dev.get("reported_capacity")
        effective_slots = int(max_slots) if max_slots else int(reported_capacity or 1)
        return {
            "id": dev["id"],
            "name": dev["name"],
            "created_at": dev["created_at"],
            "last_seen": last_seen,
            "current_jobs": jobs,
            "current_job": jobs[0] if jobs else None,
            "online": online,
            "max_slots": int(max_slots) if max_slots else None,
            "reported_cores": int(reported_cores) if reported_cores else None,
            "reported_capacity": int(reported_capacity) if reported_capacity else None,
            "effective_slots": effective_slots,
        }

    def list_public(self) -> list[dict]:
        return [
            self.public(row["id"])
            for row in self._db.query("SELECT id FROM devices ORDER BY created_at")
        ]

    def import_legacy_json(self, path: Path) -> int:
        """Import an old ``devices.json`` once, if the table is empty."""
        if self._db.query_one("SELECT COUNT(*) AS c FROM devices")["c"] > 0:
            return 0
        if not path.is_file():
            return 0
        try:
            data = json.loads(path.read_text())
        except (OSError, json.JSONDecodeError):
            return 0
        rows = []
        for d in data.get("devices", []):
            if "id" not in d or "token_hash" not in d:
                continue
            jobs = d.get("current_jobs")
            if jobs is None:
                old = d.get("current_job")
                jobs = [old] if old else []
            rows.append((
                d["id"], d.get("name", "device"), d["token_hash"],
                d.get("created_at") or time.time(), d.get("last_seen"),
                json.dumps(jobs),
            ))
        if rows:
            self._db.executemany(
                "INSERT OR IGNORE INTO devices "
                "(id, name, token_hash, created_at, last_seen, current_jobs) "
                "VALUES (?, ?, ?, ?, ?, ?)",
                rows,
            )
            log.info("Imported %d device(s) from legacy %s", len(rows), path)
        return len(rows)
