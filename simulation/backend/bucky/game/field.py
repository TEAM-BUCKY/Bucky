from __future__ import annotations

import math

import numpy as np

FIELD_W = 1.83
FIELD_H = 1.22
HALF_W = FIELD_W / 2
HALF_H = FIELD_H / 2

GOAL_WIDTH = 0.45
GOAL_HALF_WIDTH = GOAL_WIDTH / 2

WALL_BAND = 0.30
ARENA_HALF_X = HALF_W + WALL_BAND
ARENA_HALF_Y = HALF_H + WALL_BAND

ROBOT_RADIUS = 0.11
BALL_RADIUS = 0.021
COLLISION_DIST = ROBOT_RADIUS + BALL_RADIUS

PENALTY_DEPTH = 0.45
PENALTY_HALF_WIDTH = GOAL_HALF_WIDTH

OPP_GOAL = np.array([HALF_W, 0.0])

_PEN_INNER_X = HALF_W - PENALTY_DEPTH
NEUTRAL_SPOTS = np.array([
    [0.0, 0.0],
    [_PEN_INNER_X, PENALTY_HALF_WIDTH],
    [_PEN_INNER_X, -PENALTY_HALF_WIDTH],
    [-_PEN_INNER_X, PENALTY_HALF_WIDTH],
    [-_PEN_INNER_X, -PENALTY_HALF_WIDTH],
])
CENTER_SPOT = NEUTRAL_SPOTS[0]


def in_goal_mouth(ball_pos) -> bool:
    """True if the ball's lateral position lies within the goal opening."""
    return abs(float(ball_pos[1])) < GOAL_HALF_WIDTH


def is_goal(ball_pos) -> tuple[bool, bool]:
    """(goal_for_plus_x, goal_for_minus_x): ball wholly over a goal line, in the mouth."""
    x = float(ball_pos[0])
    mouth = in_goal_mouth(ball_pos)
    return (x > HALF_W and mouth, x < -HALF_W and mouth)


def ball_out_of_play(ball_pos) -> bool:
    """True if the ball has crossed the white line (and is not in a goal mouth)."""
    x, y = float(ball_pos[0]), float(ball_pos[1])
    past = abs(x) > HALF_W or abs(y) > HALF_H
    return past and not in_goal_mouth(ball_pos)


def robot_fully_out(robot_pos) -> bool:
    """True once the whole robot body has crossed the white line."""
    return (abs(float(robot_pos[0])) > HALF_W + ROBOT_RADIUS or
            abs(float(robot_pos[1])) > HALF_H + ROBOT_RADIUS)


def robot_in_goal(pos) -> bool:
    """True if the robot centre is inside *either* goal box (behind a goal line, within the mouth)."""
    x, y = float(pos[0]), float(pos[1])
    return abs(x) > HALF_W and abs(y) < GOAL_HALF_WIDTH


def in_penalty_area(pos, goal_sign: int) -> bool:
    """True if ``pos`` is inside the penalty area in front of the ``goal_sign`` goal."""
    x, y = float(pos[0]), float(pos[1])
    if goal_sign > 0:
        in_x = x > HALF_W - PENALTY_DEPTH
    else:
        in_x = x < -(HALF_W - PENALTY_DEPTH)
    return in_x and abs(y) <= PENALTY_HALF_WIDTH


_NEUTRAL_XY = tuple((float(p[0]), float(p[1])) for p in NEUTRAL_SPOTS)


def _occupied(spot, occupied, clearance: float) -> bool:
    for o in occupied:
        if o is None:
            continue
        if float(np.linalg.norm(spot - np.asarray(o, dtype=float))) < clearance:
            return True
    return False


def nearest_neutral_spot(pos, occupied=(), clearance: float = 0.0):
    """Nearest neutral spot to ``pos`` that is not within ``clearance`` of any ``occupied`` position."""
    if not occupied:
        px, py = float(pos[0]), float(pos[1])
        best_i, best_d = 0, math.inf
        for i, (sx, sy) in enumerate(_NEUTRAL_XY):
            dx, dy = sx - px, sy - py
            d = math.sqrt(dx * dx + dy * dy)
            if d < best_d:
                best_i, best_d = i, d
        return NEUTRAL_SPOTS[best_i].copy()
    pos = np.asarray(pos, dtype=float)
    order = sorted(range(len(NEUTRAL_SPOTS)),
                   key=lambda i: float(np.linalg.norm(NEUTRAL_SPOTS[i] - pos)))
    for i in order:
        if not _occupied(NEUTRAL_SPOTS[i], occupied, clearance):
            return NEUTRAL_SPOTS[i].copy()
    return NEUTRAL_SPOTS[order[0]].copy()


def nearest_neutral_to_goal(defended_goal_sign: int, ball_pos=None,
                            occupied=(), clearance: float = 0.0):
    """Re-entry spot for a robot: the neutral spot nearest the goal it defends, but not the one directly opposite..."""
    goal = np.array([defended_goal_sign * HALF_W, 0.0])
    candidates = [s for s in NEUTRAL_SPOTS
                  if np.sign(s[0]) == np.sign(defended_goal_sign) and s[0] != 0.0]
    candidates.sort(key=lambda s: float(np.linalg.norm(s - goal)))

    def opposite_ball(spot) -> bool:
        if ball_pos is None:
            return False
        return np.sign(spot[1]) == np.sign(float(ball_pos[1])) and abs(float(ball_pos[1])) > 0.05

    for s in candidates:
        if not opposite_ball(s) and not _occupied(s, occupied, clearance):
            return s.copy()
    for s in candidates:
        if not _occupied(s, occupied, clearance):
            return s.copy()
    return candidates[0].copy() if candidates else CENTER_SPOT.copy()
