"""Golden-trajectory regression test for the training envs.

Pins the exact obs / reward / termination / info stream of fixed-seed rollouts so that pure
performance refactors of the env hot path (obs building, physics, referee, rewards) are provably
behaviour-preserving. Any change here means training dynamics changed — investigate before
regenerating.

Regenerate (only after a deliberate behaviour change):
    BUCKY_REGEN_GOLDEN=1 uv run pytest tests/test_env_golden.py
"""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path

import numpy as np
import pytest

from bucky.envs.bucky_selfplay import BuckySelfPlayEnv
from bucky.envs.bucky_single import BuckySingleEnv
from bucky.selfplay import NumpyOpponent

GOLDEN_PATH = Path(__file__).parent / "golden" / "env_golden.json"
N_STEPS = 2000

SCENARIOS = {
    # name: (env class, stage, domain_rand, with learned opponent)
    "single_aim_and_kick": (BuckySingleEnv, "AIM_AND_KICK", True, False),
    "single_approach": (BuckySingleEnv, "APPROACH_STATIC_BALL", False, False),
    "selfplay_defender": (BuckySelfPlayEnv, "SHOOT_AROUND_DEFENDER", True, False),
    "selfplay_1v1": (BuckySelfPlayEnv, "SELF_PLAY_1V1", True, True),
    "selfplay_1v1_norand": (BuckySelfPlayEnv, "SELF_PLAY_1V1", False, True),
}


def _canon(x):
    """Deterministic, exact (bit-level) serialisation of info values."""
    if isinstance(x, dict):
        return {str(k): _canon(v) for k, v in sorted(x.items(), key=lambda kv: str(kv[0]))}
    if isinstance(x, (list, tuple)):
        return [_canon(v) for v in x]
    if isinstance(x, np.ndarray):
        return {"nd": str(x.dtype), "shape": list(x.shape), "hex": x.tobytes().hex()}
    if isinstance(x, (bool, np.bool_)):
        return bool(x)
    if isinstance(x, (int, np.integer)):
        return int(x)
    if isinstance(x, (float, np.floating)):
        return float(x).hex()
    if x is None or isinstance(x, str):
        return x
    if hasattr(x, "__dict__"):
        return {"obj": type(x).__name__, **_canon(vars(x))}
    return repr(x)


def _policy(seed: int, obs_dim: int, act_dim: int):
    """A fixed, obs-dependent linear policy (so the trajectory is sensitive to the exact obs)
    with a kick bias, plus seeded noise to visit varied states."""
    rng = np.random.default_rng(seed)
    w = rng.normal(0, 0.6, (act_dim, obs_dim)).astype(np.float32)
    b = rng.normal(0, 0.2, act_dim).astype(np.float32)
    noise_rng = np.random.default_rng(seed + 1)

    def act(obs):
        a = np.tanh(w @ obs + b) + 0.3 * noise_rng.standard_normal(act_dim)
        return np.clip(a, -1.0, 1.0).astype(np.float32)
    return act


def _opponent(obs_dim: int, act_dim: int) -> NumpyOpponent:
    rng = np.random.default_rng(1234)
    hidden = [(rng.normal(0, 0.3, (32, obs_dim)).astype(np.float32),
               rng.normal(0, 0.1, 32).astype(np.float32))]
    return NumpyOpponent(hidden, rng.normal(0, 0.5, (act_dim, 32)).astype(np.float32),
                         rng.normal(0, 0.1, act_dim).astype(np.float32))


def _rollout_digest(name: str) -> dict:
    cls, stage, domain_rand, with_opp = SCENARIOS[name]
    env = cls(stage=stage, domain_rand=domain_rand)
    obs_dim = env.observation_space.shape[0]
    act_dim = env.action_space.shape[0]
    if with_opp:
        opp = _opponent(obs_dim, act_dim)
        env._opponent_pool = [opp]
        env._opponent = opp
    pol = _policy(7, obs_dim, act_dim)
    h = hashlib.sha256()
    obs, info = env.reset(seed=42)
    h.update(np.asarray(obs).tobytes())
    h.update(json.dumps(_canon(info)).encode())
    episodes, total_r = 0, 0.0
    for t in range(N_STEPS):
        obs, r, term, trunc, info = env.step(pol(obs))
        h.update(np.asarray(obs).tobytes())
        h.update(float(r).hex().encode())
        h.update(bytes([int(term), int(trunc)]))
        h.update(json.dumps(_canon(info)).encode())
        total_r += float(r)
        if term or trunc:
            episodes += 1
            obs, info = env.reset(seed=42 + episodes)
            h.update(np.asarray(obs).tobytes())
    env.close()
    return {"sha256": h.hexdigest(), "episodes": episodes, "total_reward": round(total_r, 6)}


@pytest.mark.parametrize("name", sorted(SCENARIOS))
def test_env_golden(name):
    got = _rollout_digest(name)
    if os.environ.get("BUCKY_REGEN_GOLDEN"):
        data = json.loads(GOLDEN_PATH.read_text()) if GOLDEN_PATH.exists() else {}
        data[name] = got
        GOLDEN_PATH.parent.mkdir(parents=True, exist_ok=True)
        GOLDEN_PATH.write_text(json.dumps(data, indent=2, sort_keys=True) + "\n")
        pytest.skip("golden regenerated")
    data = json.loads(GOLDEN_PATH.read_text())
    assert name in data, f"no golden for {name}; run with BUCKY_REGEN_GOLDEN=1"
    assert got == data[name], f"{name}: env trajectory changed (episodes/reward: {got} vs {data[name]})"
