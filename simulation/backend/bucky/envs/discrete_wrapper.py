from __future__ import annotations

import math

import gymnasium as gym
import numpy as np
from gymnasium import spaces


def _build_action_table() -> np.ndarray:
    actions: list[tuple[float, float, float, float]] = []
    for k in range(8):
        ang = 2.0 * math.pi * k / 8.0
        actions.append((math.cos(ang), math.sin(ang), 0.0, 0.0))
    actions.append((1.0, 0.0, +0.6, 0.0))
    actions.append((1.0, 0.0, -0.6, 0.0))
    actions.append((0.0, 0.0, +1.0, 0.0))
    actions.append((0.0, 0.0, -1.0, 0.0))
    actions.append((1.0, 0.0, 0.0, 1.0))
    actions.append((0.0, 0.0, 0.0, 1.0))
    actions.append((0.0, 0.0, 0.0, 0.0))
    return np.array(actions, dtype=np.float32)


DISCRETE_ACTIONS: np.ndarray = _build_action_table()
N_DISCRETE_ACTIONS: int = int(DISCRETE_ACTIONS.shape[0])


class DiscreteActionWrapper(gym.ActionWrapper):
    """Expose a ``Discrete(N)`` action space over a continuous ``Box(4)`` Bucky env."""

    def __init__(self, env: gym.Env) -> None:
        super().__init__(env)
        self.action_space = spaces.Discrete(N_DISCRETE_ACTIONS)

    def action(self, action):
        return DISCRETE_ACTIONS[int(action)]
