from __future__ import annotations

import numpy as np

from bucky.game.field import (
    ARENA_HALF_X,
    ARENA_HALF_Y,
    BALL_RADIUS,
    COLLISION_DIST,
    GOAL_HALF_WIDTH,
    HALF_W,
)

N_KICK_PRED_FEATURES = 12

_WALL_HX = ARENA_HALF_X - BALL_RADIUS
_WALL_HY = ARENA_HALF_Y - BALL_RADIUS
_EPS = 1e-9


def _ray_circle(pos: np.ndarray, d: np.ndarray, center: np.ndarray, radius: float) -> float | None:
    oc = pos - center
    b = float(np.dot(oc, d))
    c = float(np.dot(oc, oc)) - radius * radius
    disc = b * b - c
    if disc < 0.0:
        return None
    sq = float(np.sqrt(disc))
    t1, t2 = -b - sq, -b + sq
    if t1 > _EPS:
        return t1
    if t2 > _EPS:
        return t2
    return None


def _first_contact(pos: np.ndarray, d: np.ndarray, opponent_pos: np.ndarray | None):
    best_t = np.inf
    best_kind: str | None = None
    best_axis = -1

    if abs(d[0]) > _EPS:
        for sign in (1.0, -1.0):
            line = sign * HALF_W
            t = (line - pos[0]) / d[0]
            if _EPS < t < best_t:
                y = pos[1] + t * d[1]
                if abs(y) < GOAL_HALF_WIDTH:
                    best_t, best_kind, best_axis = t, "goal", -1

    for axis, half in ((0, _WALL_HX), (1, _WALL_HY)):
        if abs(d[axis]) <= _EPS:
            continue
        other = 1 - axis
        other_half = _WALL_HY if other == 1 else _WALL_HX
        for bound in (half, -half):
            t = (bound - pos[axis]) / d[axis]
            if _EPS < t < best_t:
                if abs(pos[other] + t * d[other]) <= other_half + 1e-6:
                    best_t, best_kind, best_axis = t, "wall", axis

    if opponent_pos is not None:
        t = _ray_circle(pos, d, np.asarray(opponent_pos, dtype=float), COLLISION_DIST)
        if t is not None and _EPS < t < best_t:
            best_t, best_kind, best_axis = t, "robot", -1

    if best_kind is None:
        return None, None, None, -1
    return best_t, best_kind, pos + best_t * d, best_axis


_KIND_SLOT = {"goal": 0, "robot": 1, "wall": 2}


def predict_kick_outcome(
    ball_pos: np.ndarray,
    robot_heading: float,
    R: np.ndarray,
    robot_pos: np.ndarray,
    opponent_pos: np.ndarray | None = None,
    *,
    field_diag: float,
) -> np.ndarray:
    """Predict the first two contacts of a kick fired from ``ball_pos`` along ``robot_heading``."""
    out = np.zeros(N_KICK_PRED_FEATURES, dtype=np.float32)
    pos = np.asarray(ball_pos, dtype=float).copy()
    d = np.array([np.cos(robot_heading), np.sin(robot_heading)], dtype=float)
    robot_pos = np.asarray(robot_pos, dtype=float)
    total_dist = 0.0

    for i in range(2):
        t, kind, point, axis = _first_contact(pos, d, opponent_pos)
        if kind is None:
            break
        total_dist += t
        base = i * 6
        out[base + _KIND_SLOT[kind]] = 1.0
        rel = R @ (point - robot_pos)
        out[base + 3] = rel[0] / field_diag
        out[base + 4] = rel[1] / field_diag
        out[base + 5] = total_dist / field_diag
        if kind != "wall":
            break
        d = d.copy()
        d[axis] = -d[axis]
        pos = point + d * 1e-6
    return out
