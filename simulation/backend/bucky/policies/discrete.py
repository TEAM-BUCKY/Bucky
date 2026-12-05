from __future__ import annotations

from typing import Any

import numpy as np

from bucky.envs.discrete_wrapper import DISCRETE_ACTIONS


class DiscretePolicyAdapter:
    def __init__(self, model: Any, obs_dim: int | None = None) -> None:
        self._model = model
        if obs_dim is None:
            space = getattr(model, "observation_space", None)
            obs_dim = int(space.shape[0]) if space is not None else None
        self._dim = obs_dim

    @property
    def observation_space(self):
        return getattr(self._model, "observation_space", None)

    def predict(self, obs, deterministic: bool = True, **_):
        x = np.asarray(obs, dtype=np.float32).reshape(-1)
        if self._dim is not None and x.shape[0] > self._dim:
            x = x[:self._dim]
        idx, _ = self._model.predict(x, deterministic=deterministic)
        return DISCRETE_ACTIONS[int(idx)].copy(), None
