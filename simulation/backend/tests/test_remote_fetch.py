"""Remote model mirroring (bucky.eval.remote) against a stubbed HTTP layer — no network."""
import json

import pytest

from bucky.eval import remote as R

CATALOGUE = {"type": "models", "models": [
    {"run": "RCJ-PWS-sac_v14", "name": "RCJ-PWS-sac", "stage": "FULL_TRAINING",
     "config": {"algo": "sac", "stage": "FULL_TRAINING"},
     "checkpoints": [{"file": "best_model.zip", "size": 5}, {"file": "final_model.zip", "size": 5}]},
    {"run": "RCJ-PWS-c51_v14", "config": {"algo": "c51"},
     "checkpoints": [{"file": "final_model.zip", "size": 5}]},
    {"run": "Other_v1", "config": {"algo": "ppo"},
     "checkpoints": [{"file": "best_model.zip", "size": 5}]},
]}


class Stub:
    def __init__(self):
        self.calls = []

    def __call__(self, url, headers):
        self.calls.append((url, headers))
        if url.endswith("/api/models"):
            return json.dumps(CATALOGUE).encode()
        return b"ZIPPY"


def test_fetch_filters_downloads_and_writes_sidecar(tmp_path):
    stub = Stub()
    res = R.fetch_models("https://x.test/", tmp_path, run_filter="RCJ-PWS", auth=("u", "p"),
                         fetch=stub)
    assert [p.parent.name for p in res.paths] == ["RCJ-PWS-sac_v14"]
    assert res.missing == ["RCJ-PWS-c51_v14"]
    assert (tmp_path / "RCJ-PWS-sac_v14" / "best_model.zip").read_bytes() == b"ZIPPY"
    meta = json.loads((tmp_path / "RCJ-PWS-sac_v14" / "meta.json").read_text())
    assert meta["config"]["algo"] == "sac"            # load_policy reads the algo from here
    dl = [c for c in stub.calls if c[0].endswith("/download")]
    assert dl[0][0] == "https://x.test/api/models/RCJ-PWS-sac_v14/best_model.zip/download"
    assert dl[0][1]["Authorization"].startswith("Basic ")

    # Second run: same size on disk → reused, no download.
    stub2 = Stub()
    res2 = R.fetch_models("https://x.test", tmp_path, run_filter="RCJ-PWS", fetch=stub2)
    assert res2.skipped == ["RCJ-PWS-sac_v14/best_model.zip"] and not res2.downloaded
    assert not any(c[0].endswith("/download") for c in stub2.calls)


def test_refuses_to_clobber_a_different_local_run(tmp_path):
    d = tmp_path / "RCJ-PWS-sac_v14"
    d.mkdir()
    (d / "meta.json").write_text(json.dumps({"config": {"algo": "ppo"}}))
    with pytest.raises(R.RemoteError, match="different run"):
        R.fetch_models("https://x.test", tmp_path, run_filter="sac", fetch=Stub())


def test_credentials_from_env_file(tmp_path, monkeypatch):
    monkeypatch.delenv(R.USER_ENV, raising=False)
    monkeypatch.delenv(R.PASSWORD_ENV, raising=False)
    f = tmp_path / ".env.remote"
    f.write_text(f"# c\n{R.USER_ENV}=admin\n{R.PASSWORD_ENV}='s3cret'\n")
    assert R.credentials_from_env(f) == ("admin", "s3cret")
    assert R.credentials_from_env(tmp_path / "nope") is None
