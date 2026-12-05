from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from bucky.controllers import skills
from bucky.controllers.perception import OWN_GOAL, WorldView, decode_obs
from bucky.game.field import HALF_H, HALF_W, PENALTY_DEPTH, ROBOT_RADIUS


@dataclass
class APFParams:
    k_attract: float = 3.0
    k_opponent: float = 0.04
    rho_opponent: float = 0.40
    k_wall: float = 0.004
    rho_wall: float = 0.15
    k_own_goal: float = 0.02
    rho_own_goal: float = 0.55
    stall_force: float = 0.15
    stall_steps: int = 10
    k_escape: float = 0.8


def repulse(point: np.ndarray, obstacle: np.ndarray, k: float, rho0: float,
            min_rho: float = 0.02) -> np.ndarray:
    """Khatib repulsion from ``obstacle`` acting on ``point`` (0 outside ``rho0``)."""
    d = np.asarray(point, dtype=float) - np.asarray(obstacle, dtype=float)
    rho = max(float(np.linalg.norm(d)), min_rho)
    if rho >= rho0:
        return np.zeros(2)
    return k * (1.0 / rho - 1.0 / rho0) / rho ** 2 * (d / rho)


class APFController:
    name = "apf"

    def __init__(self, params: APFParams | None = None, obs_dim: int = 43) -> None:
        from gymnasium import spaces
        self.params = params or APFParams()
        self.observation_space = spaces.Box(-3.0, 3.0, (obs_dim,), np.float32)
        self._stalled = 0

    def reset(self) -> None:
        self._stalled = 0

    def goal_point(self, view: WorldView) -> np.ndarray:
        aim = skills.aim_point(view)
        if skills.behind_ball(view, 30.0) and view.ball_dist < 0.25:
            return view.ball_pos + 0.3 * skills.unit(aim - view.ball_pos)
        return skills.approach_point(view, aim=aim)

    def attractive(self, view: WorldView, goal: np.ndarray) -> np.ndarray:
        return skills.clip_norm(self.params.k_attract * (goal - view.robot_pos), 1.0)

    def repulsive(self, view: WorldView) -> np.ndarray:
        p, pos = self.params, view.robot_pos
        f = np.zeros(2)
        if view.opponent_pos is not None:
            f += repulse(pos, view.opponent_pos, p.k_opponent, p.rho_opponent + ROBOT_RADIUS)
        x, y = pos
        for wall in (np.array([HALF_W, y]), np.array([-HALF_W, y]),
                     np.array([x, HALF_H]), np.array([x, -HALF_H])):
            f += repulse(pos, wall, p.k_wall, p.rho_wall)
        if np.linalg.norm(view.ball_pos - OWN_GOAL) > PENALTY_DEPTH + 0.1:
            f += repulse(pos, OWN_GOAL, p.k_own_goal, p.rho_own_goal)
        return f

    def total_force(self, view: WorldView) -> np.ndarray:
        goal = self.goal_point(view)
        f = self.attractive(view, goal) + self.repulsive(view)
        far_from_goal = np.linalg.norm(goal - view.robot_pos) > 0.05
        self._stalled = self._stalled + 1 if (np.linalg.norm(f) < self.params.stall_force
                                              and far_from_goal) else 0
        if self._stalled >= self.params.stall_steps:
            to_goal = skills.unit(goal - view.robot_pos)
            f = f + self.params.k_escape * np.array([-to_goal[1], to_goal[0]])
        return skills.clip_norm(f, 1.0)

    def predict(self, obs, deterministic: bool = True, **_):
        view = decode_obs(obs)
        if view.ball_out:
            return skills.act_recover(view), None
        f = self.total_force(view)
        on_ball = view.ball_dist < 0.3
        face = skills.aim_point(view) if on_ball and skills.behind_ball(view, 45.0) else view.ball_pos
        return skills.action(view.to_body(f), skills.turn_toward(view, face),
                             skills.should_kick(view)), None
