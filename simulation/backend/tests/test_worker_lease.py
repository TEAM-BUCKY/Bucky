"""Regression tests for the distributed-worker lease/online tracking.

A guest worker polls ``/worker/lease`` every few seconds even when the queue is
empty. Each poll is a check-in and must keep the device marked *online* — otherwise
the admin panel reports a happily-polling worker as "never online".
"""
import asyncio
import time

import pytest

from app.broadcast import Broadcaster
from app.config import Settings
from app.jobs import JobManager


@pytest.fixture
def manager(tmp_path):
    return JobManager(Broadcaster(), Settings(), base_dir=str(tmp_path))


def test_idle_lease_marks_device_online(manager):
    """Polling an empty queue must register a check-in (last_seen → online)."""
    _record, token = manager.devices.register("test-pc")
    device_id = manager.devices.verify(token)
    assert manager.devices.public(device_id)["online"] is False  # never polled yet

    job = asyncio.run(manager.lease_for_worker(device_id))

    assert job is None  # empty queue, nothing leased
    assert manager.devices.public(device_id)["last_seen"] is not None
    assert manager.devices.public(device_id)["online"] is True


# ── lost-lease recovery ─────────────────────────────────────────────────────────
# A worker whose lease lapses (missed heartbeats, server restart) must still be able
# to deliver its checkpoints, and must not end up training the same job twice.

def _leased_job(manager, name="pc"):
    _record, token = manager.devices.register(name)
    device_id = manager.devices.verify(token)
    res = asyncio.run(manager.enqueue({"mode": "train", "stage": "APPROACH_STATIC_BALL",
                                       "name": "lease-test"}, None))
    assert res.get("ok") is not False, res
    job = asyncio.run(manager.lease_for_worker(device_id))
    assert job is not None
    return device_id, job["run_name"]


def _expire(manager):
    for q in manager._queue:
        if q.get("status") == "running":
            q["lease_deadline"] = 0
    asyncio.run(manager._reap_expired_leases(time.time()))


def test_upload_after_reaped_lease_is_accepted(manager):
    device_id, run = _leased_job(manager)
    _expire(manager)
    assert not manager._is_run_leased_by(run, device_id)

    res = asyncio.run(manager.save_uploaded_checkpoint(device_id, run, "final_model.zip", b"x"))
    assert res["ok"], res
    done = asyncio.run(manager.worker_complete(device_id, run, "done"))
    assert done["ok"], done
    # The re-queued copy of the job is dropped, so it is not trained a second time.
    assert not any(q.get("orphan_run") == run for q in manager._queue)


def test_heartbeat_reclaims_reaped_lease(manager):
    device_id, run = _leased_job(manager)
    _expire(manager)
    # Not handed to anyone else during the reclaim window.
    assert asyncio.run(manager.lease_for_worker(device_id)) is None

    resp = asyncio.run(manager.worker_heartbeat(device_id, run))
    assert resp["leased"] is True
    assert manager._is_run_leased_by(run, device_id)
    assert run in manager._active


def test_other_device_cannot_upload(manager):
    _device_id, run = _leased_job(manager, "pc")
    _rec, other_token = manager.devices.register("intruder")
    other = manager.devices.verify(other_token)
    _expire(manager)
    res = asyncio.run(manager.save_uploaded_checkpoint(other, run, "final_model.zip", b"x"))
    assert not res["ok"]


def test_lease_survives_server_restart(tmp_path):
    m1 = JobManager(Broadcaster(), Settings(), base_dir=str(tmp_path))
    device_id, run = _leased_job(m1)

    m2 = JobManager(Broadcaster(), Settings(), base_dir=str(tmp_path))
    assert m2._is_run_leased_by(run, device_id)
    resp = asyncio.run(m2.worker_heartbeat(device_id, run))
    assert resp["leased"] is True
    res = asyncio.run(m2.save_uploaded_checkpoint(device_id, run, "final_model.zip", b"x"))
    assert res["ok"], res
