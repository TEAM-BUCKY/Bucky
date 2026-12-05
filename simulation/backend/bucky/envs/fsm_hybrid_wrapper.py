from __future__ import annotations

import gymnasium as gym
import numpy as np

from bucky.controllers.fsm import STATES, FSMController

N_MODES = len(STATES)


def mode_onehot(state) -> np.ndarray:
    v = np.zeros(N_MODES, dtype=np.float32)
    v[STATES.index(state)] = 1.0
    return v


class FSMHybridObsWrapper(gym.ObservationWrapper):
    def __init__(self, env: gym.Env) -> None:
        super().__init__(env)
        base = env.observation_space
        self.fsm = FSMController(obs_dim=base.shape[0])
        low = np.concatenate([np.zeros(N_MODES, np.float32), base.low.astype(np.float32)])
        high = np.concatenate([np.ones(N_MODES, np.float32), base.high.astype(np.float32)])
        self.observation_space = gym.spaces.Box(low, high, dtype=np.float32)

    def reset(self, **kwargs):
        self.fsm.reset()
        return super().reset(**kwargs)

    def observation(self, obs):
        state, _ = self.fsm.step_state(obs)
        return np.concatenate([mode_onehot(state), np.asarray(obs, dtype=np.float32)])
