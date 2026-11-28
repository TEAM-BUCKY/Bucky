"""Model groups, batch queueing (fair "until X" split) and remote resume leasing."""
import asyncio
import json
import time

import pytest

from app.broadcast import Broadcaster
from app.config import Settings
from app.jobs import JobManager
from app.models import ModelConfig, infer_group, launch_meta, model_record


# ── group inference ────────────────────────────────────────────────────────────
@pytest.mark.parametrize("name,algo,group", [
    ("RCJ-PWS-dsac", "dsac", "RCJ-PWS"),
    ("RCJ-PWS-FULL-c51", "c51", "RCJ-PWS-FULL"),
    ("RCJ-PWS-fsm_ppo", "fsm_ppo", "RCJ-PWS"),
    ("RCJ-PWS-fsm_ppo", "ppo", None),   # "-ppo" must not match "fsm_ppo"
    ("ppo", "ppo", None),               # no prefix → no group
    ("-ppo", "ppo", None),
    ("RCJ-Auto-26-6-2026_v23", "ppo", None),
    ("anything", None, None),
])
def test_infer_group(name, algo, group):
    assert infer_group(name, algo) == group


def _write_run(root, run, meta=None, ckpt="best_model.zip"):
    d = root / run
    d.mkdir(parents=True)
    (d / ckpt).write_bytes(b"zip")
    if meta is not None:
        (d / "meta.json").write_text(json.dumps(meta))


def test_record_inferred_group(tmp_path):
    _write_run(tmp_path, "RCJ-PWS-dsac_v14",
               {"name": "RCJ-PWS-dsac", "version": "14", "config": {"algo": "dsac"}})
    rec = model_record(tmp_path, tmp_path / "runs", "RCJ-PWS-dsac_v14")
    assert rec["group"] == "RCJ-PWS"
    assert rec["group_inferred"] is True
    assert rec["algo"] == "dsac"


def test_record_explicit_group_wins(tmp_path):
    _write_run(tmp_path, "x_v1", {"name": "RCJ-PWS-dsac", "group": "mine",
                                  "config": {"algo": "dsac"}})
    rec = model_record(tmp_path, tmp_path / "runs", "x_v1")
    assert rec["group"] == "mine"
    assert rec["group_inferred"] is False


def test_record_legacy_has_no_group(tmp_path):
    _write_run(tmp_path, "SELF_PLAY_1V1_seed0")  # no meta.json
    rec = model_record(tmp_path, tmp_path / "runs", "SELF_PLAY_1V1_seed0")
    assert rec["group"] is None and rec["algo"] is None


def test_launch_meta_and_config_carry_group():
    cfg = ModelConfig(name="RCJ-PWS-sac", algo="sac", group="RCJ-PWS")
    meta = launch_meta(cfg, "RCJ-PWS-sac_v1", "me")
    assert meta["group"] == "RCJ-PWS"
    assert meta["config"]["group"] == "RCJ-PWS"
    assert ModelConfig().group is None  # old configs load unchanged


# ── batch queue + fair until-X split ──────────────────────────────────────────
@pytest.fixture
def manager(tmp_path):
    return JobManager(Broadcaster(), Settings(), base_dir=str(tmp_path))


def _cfg(algo, stop):
    return {"mode": "train", "stage": "FULL_TRAINING", "algo": algo,
            "name": f"g-{algo}", "group": "g", "stop": stop}


def test_enqueue_batch_shares_one_id(manager):
    until = {"kind": "until", "value": time.time() + 3600}
    res = asyncio.run(manager.enqueue_batch([_cfg(a, until) for a in ("ppo", "sac", "c51")], None))
    assert res["ok"]
    ids = {q["batch"]["id"] for q in manager._queue}
    assert len(ids) == 1 and len(manager._queue) == 3
    assert all(q["batch"]["size"] == 3 for q in manager._queue)


def test_enqueue_batch_all_or_nothing(manager):
    good = {"kind": "steps", "value": 1000}
    bad = {"kind": "until", "value": time.time() - 10}
    res = asyncio.run(manager.enqueue_batch([_cfg("ppo", good), _cfg("sac", bad)], None))
    assert not res["ok"]
    assert manager._queue == []


def _queue_batch(manager, n, end):
    stop = {"kind": "until", "value": end}
    asyncio.run(manager.enqueue_batch([_cfg(f"a{i}", stop) for i in range(n)], None))
    return manager._queue


def test_fair_split_one_lane(manager):
    now = time.time()
    end = now + 4 * 3600
    items = _queue_batch(manager, 4, end)
    # First member: 4 unstarted, 1 lane → 4 waves → a quarter of the window.
    cfg = manager._batch_stop(items[0], lanes=1, now=now)
    assert cfg["stop"]["value"] == pytest.approx(now + 3600)
    assert items[0]["config"]["stop"]["value"] == end  # queue item itself untouched

    # It finished early (30 min); the leftover is re-split over the 3 remaining.
    items[0]["status"] = "running"
    t = now + 1800
    cfg = manager._batch_stop(items[1], lanes=1, now=t)
    assert cfg["stop"]["value"] == pytest.approx(t + (end - t) / 3)

    # The last member always gets X.
    for q in items[:3]:
        q["status"] = "running"
    cfg = manager._batch_stop(items[3], lanes=1, now=now + 3 * 3600)
    assert cfg["stop"]["value"] == pytest.approx(end)


def test_fair_split_enough_lanes_all_run_until_x(manager):
    now = time.time()
    end = now + 3600
    items = _queue_batch(manager, 4, end)
    assert manager._batch_stop(items[0], lanes=4, now=now)["stop"]["value"] == pytest.approx(end)


def test_fair_split_expired(manager):
    now = time.time()
    items = _queue_batch(manager, 2, now + 3600)
    assert manager._batch_stop(items[0], lanes=1, now=now + 7200) is None


def test_non_batch_and_steps_untouched(manager):
    item = {"config": {"stop": {"kind": "until", "value": 5.0}}}
    assert manager._batch_stop(item, lanes=1, now=10.0) is item["config"]
    item = {"config": {"stop": {"kind": "steps", "value": 5}}, "batch": {"id": "x"}}
    assert manager._batch_stop(item, lanes=1) is item["config"]


# ── remote resume leasing ──────────────────────────────────────────────────────
def _device(manager):
    _rec, token = manager.devices.register("pc")
    return manager.devices.verify(token)


def _queue_resume(manager, tmp_path, exists=True):
    if exists:
        _write_run(tmp_path / "checkpoints", "src_v1",
                   {"name": "src", "config": {"algo": "sac"}})
    cfg = {"mode": "train", "stage": "FULL_TRAINING", "algo": "sac", "name": "src",
           "version": "2", "stop": {"kind": "steps", "value": 1000},
           "resume_from": {"run": "src_v1", "checkpoint": "best_model.zip"}}
    asyncio.run(manager.enqueue(cfg, None))


def test_old_worker_skips_resume_job(manager, tmp_path):
    _queue_resume(manager, tmp_path)
    dev = _device(manager)
    assert asyncio.run(manager.lease_for_worker(dev)) is None
    assert manager._queue[0]["status"] == "pending"  # left for the server / a newer worker


def test_new_worker_gets_resume_from(manager, tmp_path):
    _queue_resume(manager, tmp_path)
    dev = _device(manager)
    job = asyncio.run(manager.lease_for_worker(dev, features={"resume"}))
    assert job["resume_from"] == {"run": "src_v1", "checkpoint": "best_model.zip"}
    assert job["config"]["algo"] == "sac"


def test_missing_resume_checkpoint_fails_item(manager, tmp_path):
    _queue_resume(manager, tmp_path, exists=False)
    dev = _device(manager)
    assert asyncio.run(manager.lease_for_worker(dev, features={"resume"})) is None
    assert manager._queue[0]["status"] == "failed"


# ── worker checkpoint download route ───────────────────────────────────────────
def test_worker_checkpoint_route_requires_device_token(tmp_path):
    from fastapi.testclient import TestClient

    from tests.test_auth_flow import build_app

    app, manager = build_app(tmp_path)
    _write_run(tmp_path / "checkpoints", "src_v1", {"name": "src", "config": {"algo": "sac"}})
    client = TestClient(app)
    url = "/api/worker/checkpoint/src_v1/best_model.zip"
    assert client.get(url).status_code == 401
    assert client.get(url, headers={"X-Device-Token": "nope"}).status_code == 401

    _rec, token = manager.devices.register("pc")
    ok = client.get(url, headers={"X-Device-Token": token})
    assert ok.status_code == 200 and ok.content == b"zip"
    missing = client.get("/api/worker/checkpoint/src_v1/nope.zip",
                         headers={"X-Device-Token": token})
    assert missing.status_code == 404
