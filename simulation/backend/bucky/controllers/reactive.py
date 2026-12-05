from __future__ import annotations

import math
from dataclasses import asdict, astuple, dataclass, fields

import numpy as np

from bucky.game.field import FIELD_H, FIELD_W

_FIELD_DIAG = math.hypot(FIELD_W, FIELD_H)


@dataclass
class ReactiveParams:
    """Tunable parameters for :class:`ReactiveController` (all distances in metres)."""

    approach_offset: float = 0.18
    approach_gain: float = 3.0
    min_speed: float = 0.15
    orbit_radius: float = 0.40
    orbit_gain: float = 0.9
    behind_cone_deg: float = 55.0
    aim_goal_dist: float = 0.55
    turn_gain: float = 2.0
    wall_proximity: float = 0.85
    wall_avoid_gain: float = 0.7
    kick_distance: float = 0.22
    kick_align_deg: float = 22.0

    def to_vector(self) -> np.ndarray:
        return np.array(astuple(self), dtype=np.float64)

    @classmethod
    def from_vector(cls, vec) -> "ReactiveParams":
        names = [f.name for f in fields(cls)]
        return cls(**{n: float(v) for n, v in zip(names, np.asarray(vec, dtype=float))})

    def to_dict(self) -> dict:
        return asdict(self)


def _unit(v: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-9 else np.zeros_like(v)


def _clip_norm(v: np.ndarray, m: float = 1.0) -> np.ndarray:
    n = float(np.linalg.norm(v))
    return v * (m / n) if n > m else v


class ReactiveController:
    """Deterministic striker policy; a drop-in for a learned model (``predict`` + ``observation_space``)."""

    def __init__(self, params: ReactiveParams | None = None, obs_dim: int = 43) -> None:
        self.params = params or ReactiveParams()
        from gymnasium import spaces
        self.observation_space = spaces.Box(-3.0, 3.0, (obs_dim,), np.float32)

    def predict(self, obs, deterministic: bool = True, **_):
        o = np.asarray(obs, dtype=np.float64).reshape(-1)
        p = self.params

        bearing = math.atan2(o[0], o[1])
        ball_dist = float(o[2]) * _FIELD_DIAG
        ball_rel = ball_dist * np.array([math.cos(bearing), math.sin(bearing)])
        ball_to_goal = o[35:37] * _FIELD_DIAG
        g = _unit(ball_to_goal)
        to_ball = _unit(ball_rel)

        aim_point = ball_rel - p.approach_offset * g
        dist_aim = float(np.linalg.norm(aim_point))
        move = _unit(aim_point) * min(1.0, p.approach_gain * dist_aim + p.min_speed)

        behind_ball = float(np.dot(to_ball, g)) > math.cos(math.radians(p.behind_cone_deg))
        if ball_dist < p.orbit_radius and not behind_ball:
            perp = np.array([-g[1], g[0]])
            side = 1.0 if float(np.dot(perp, ball_rel)) >= 0 else -1.0
            move = _clip_norm(move + side * perp * p.orbit_gain, 1.0)

        aim = g if ball_dist < p.aim_goal_dist else to_ball
        omega = float(np.clip(p.turn_gain * math.atan2(aim[1], aim[0]) / math.pi, -1.0, 1.0))

        if float(o[12]) > p.wall_proximity:
            edge_bearing = math.atan2(o[10], o[11])
            away = -np.array([math.cos(edge_bearing), math.sin(edge_bearing)])
            move = _clip_norm(move + p.wall_avoid_gain * away, 1.0)

        aligned = float(np.dot(to_ball, g)) > math.cos(math.radians(p.kick_align_deg))
        kick_ready = float(o[17]) > 0.5
        predicted_goal = float(o[23]) > 0.5
        kick = 1.0 if (kick_ready and ball_dist < p.kick_distance
                       and (predicted_goal or aligned)) else 0.0

        move = _clip_norm(move, 1.0)
        return np.array([move[0], move[1], omega, kick], dtype=np.float32), None
