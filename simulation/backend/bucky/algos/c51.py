from __future__ import annotations

from typing import Any, ClassVar

import numpy as np
import torch as th
from stable_baselines3 import DQN
from stable_baselines3.common.policies import BasePolicy
from stable_baselines3.common.torch_layers import create_mlp
from stable_baselines3.dqn.policies import DQNPolicy, QNetwork
from torch import nn
from torch.nn import functional as F

DEFAULT_ATOMS = 51
DEFAULT_V_MIN = -20.0
DEFAULT_V_MAX = 20.0


def categorical_projection(next_probs: th.Tensor, rewards: th.Tensor, dones: th.Tensor,
                           gamma: th.Tensor | float, support: th.Tensor) -> th.Tensor:
    """Project the distribution r + γ·(1 − done)·z onto the fixed ``support`` (Bellemare 2017, Alg."""
    n_atoms = support.shape[0]
    v_min, v_max = float(support[0]), float(support[-1])
    delta_z = (v_max - v_min) / (n_atoms - 1)

    tz = (rewards + (1.0 - dones) * gamma * support.unsqueeze(0)).clamp(v_min, v_max)
    b = (tz - v_min) / delta_z
    lower, upper = b.floor().long(), b.ceil().long()
    lower[(upper > 0) & (lower == upper)] -= 1
    upper[(lower < n_atoms - 1) & (lower == upper)] += 1

    proj = th.zeros_like(next_probs)
    proj.scatter_add_(1, lower, next_probs * (upper.float() - b))
    proj.scatter_add_(1, upper, next_probs * (b - lower.float()))
    return proj


class CategoricalQNetwork(QNetwork):
    """Outputs per-action atom logits."""

    def __init__(self, *args, n_atoms: int = DEFAULT_ATOMS, v_min: float = DEFAULT_V_MIN,
                 v_max: float = DEFAULT_V_MAX, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        self.n_atoms, self.v_min, self.v_max = int(n_atoms), float(v_min), float(v_max)
        n_actions = int(self.action_space.n)
        self.q_net = nn.Sequential(*create_mlp(self.features_dim, n_actions * self.n_atoms,
                                               self.net_arch, self.activation_fn))
        self.register_buffer("support", th.linspace(self.v_min, self.v_max, self.n_atoms))

    def logits(self, obs) -> th.Tensor:
        out = self.q_net(self.extract_features(obs, self.features_extractor))
        return out.view(-1, int(self.action_space.n), self.n_atoms)

    def probs(self, obs) -> th.Tensor:
        return F.softmax(self.logits(obs), dim=-1)

    def forward(self, obs) -> th.Tensor:
        return (self.probs(obs) * self.support).sum(dim=-1)

    def _get_constructor_parameters(self) -> dict[str, Any]:
        data = super()._get_constructor_parameters()
        data.update(n_atoms=self.n_atoms, v_min=self.v_min, v_max=self.v_max)
        return data


class C51Policy(DQNPolicy):
    def __init__(self, *args, n_atoms: int = DEFAULT_ATOMS, v_min: float = DEFAULT_V_MIN,
                 v_max: float = DEFAULT_V_MAX, **kwargs) -> None:
        self.n_atoms, self.v_min, self.v_max = int(n_atoms), float(v_min), float(v_max)
        super().__init__(*args, **kwargs)

    def make_q_net(self) -> CategoricalQNetwork:
        net_args = self._update_features_extractor(self.net_args, features_extractor=None)
        return CategoricalQNetwork(**net_args, n_atoms=self.n_atoms, v_min=self.v_min,
                                   v_max=self.v_max).to(self.device)

    def _get_constructor_parameters(self) -> dict[str, Any]:
        data = super()._get_constructor_parameters()
        data.update(n_atoms=self.n_atoms, v_min=self.v_min, v_max=self.v_max)
        return data


class C51(DQN):
    policy_aliases: ClassVar[dict[str, type[BasePolicy]]] = {"MlpPolicy": C51Policy}
    q_net: CategoricalQNetwork
    q_net_target: CategoricalQNetwork

    def train(self, gradient_steps: int, batch_size: int = 100) -> None:
        self.policy.set_training_mode(True)
        self._update_learning_rate(self.policy.optimizer)

        losses = []
        for _ in range(gradient_steps):
            data = self.replay_buffer.sample(batch_size, env=self._vec_normalize_env)  # type: ignore[union-attr]
            discounts = data.discounts if data.discounts is not None else self.gamma
            support = self.q_net.support

            with th.no_grad():
                next_probs = self.q_net_target.probs(data.next_observations)
                next_q = (next_probs * support).sum(-1)
                best = next_q.argmax(dim=1)
                next_best = next_probs[th.arange(batch_size, device=best.device), best]
                target = categorical_projection(next_best, data.rewards, data.dones,
                                                discounts, support)

            logits = self.q_net.logits(data.observations)
            idx = data.actions.long().view(-1)
            log_p = F.log_softmax(logits[th.arange(batch_size, device=idx.device), idx], dim=-1)
            loss = -(target * log_p).sum(dim=-1).mean()
            losses.append(loss.item())

            self.policy.optimizer.zero_grad()
            loss.backward()
            th.nn.utils.clip_grad_norm_(self.policy.parameters(), self.max_grad_norm)
            self.policy.optimizer.step()

        self._n_updates += gradient_steps
        self.logger.record("train/n_updates", self._n_updates, exclude="tensorboard")
        self.logger.record("train/loss", np.mean(losses))
