from __future__ import annotations

import gymnasium as gym
import numpy as np

from bucky.controllers import ReactiveController

RESIDUAL_SCALE: float = 0.5


class ResidualActionWrapper(gym.Wrapper):
    """Interpret the agent's action as a residual on the classical controller's action."""

    def __init__(self, env: gym.Env, base: ReactiveController | None = None,
                 scale: float = RESIDUAL_SCALE) -> None:
        super().__init__(env)
        self._base = base or ReactiveController(obs_dim=env.observation_space.shape[0])
        self._scale = scale
        self._obs: np.ndarray | None = None

    def reset(self, **kwargs):
        obs, info = self.env.reset(**kwargs)
        self._obs = np.asarray(obs, dtype=np.float32)
        return obs, info

    def step(self, residual):
        base_action, _ = self._base.predict(self._obs, deterministic=True)
        residual = np.asarray(residual, dtype=np.float32)
        final = np.clip(base_action + self._scale * residual, -1.0, 1.0)
        obs, reward, terminated, truncated, info = self.env.step(final.astype(np.float32))
        self._obs = np.asarray(obs, dtype=np.float32)
        return obs, reward, terminated, truncated, info
