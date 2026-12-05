from __future__ import annotations

import numpy as np

from bucky.game.field import ball_out_of_play

POSSESSION_RADIUS = 0.14
NEAR_RADIUS = 0.25
RELEASE_RADIUS = 0.20
ESTABLISH_STEPS = 3
LOSS_WINDOW = 60
TURN_MIN_DEG = 30.0
TURN_MIN_SPEED = 0.3
TURN_HOLD_STEPS = 10
TURN_COOLDOWN = 50
TURN_MAX_PER_EP = 3

_TURN_MIN_COS = float(np.cos(np.radians(TURN_MIN_DEG)))


def _heading_vec(heading: float) -> np.ndarray:
    return np.array([np.cos(heading), np.sin(heading)])


def ball_control(state) -> tuple[bool, bool, float]:
    """(owns, near, distance) for ``state``'s robot."""
    delta = np.asarray(state.ball_pos, float) - np.asarray(state.robot_pos, float)
    dist = float(np.linalg.norm(delta))
    if dist < 1e-9:
        return True, True, dist
    in_front = float(np.dot(_heading_vec(state.robot_heading), delta)) > 0.0
    return (in_front and dist < POSSESSION_RADIUS), (in_front and dist < NEAR_RADIUS), dist


class PossessionTracker:
    """Per-episode possession state."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self._owned_steps = 0
        self._possessed = False
        self._pending_loss = 0
        self._ref_dir: np.ndarray | None = None
        self._hold = 0
        self._turn_dir: np.ndarray | None = None
        self._cooldown = 0
        self._turns = 0

    @property
    def possessed(self) -> bool:
        return self._possessed

    def update(self, state, *, kicked: bool = False, goal_scored: bool = False,
               ball_out_raw: bool | None = None, lack_of_progress: bool = False,
               opp_state=None) -> dict:
        owns, near, dist = ball_control(state)
        if ball_out_raw is None:
            ball_out_raw = bool(ball_out_of_play(state.ball_pos))
        out = {"ball_lost": False, "direction_change": False}
        if self._cooldown > 0:
            self._cooldown -= 1

        self._owned_steps = self._owned_steps + 1 if owns else 0
        was_possessed = self._possessed
        if not self._possessed:
            if self._owned_steps >= ESTABLISH_STEPS:
                self._possessed = True
        else:
            ball_behind = float(np.dot(_heading_vec(state.robot_heading),
                                       np.asarray(state.ball_pos) - np.asarray(state.robot_pos))) <= 0.0
            if dist > RELEASE_RADIUS or ball_behind or kicked:
                self._possessed = False

        if self._possessed and not was_possessed:
            self._pending_loss = 0
            self._ref_dir = None
            self._hold = 0
        elif was_possessed and not self._possessed:
            self._pending_loss = LOSS_WINDOW
            self._ref_dir = None
            self._hold = 0

        if self._pending_loss > 0:
            opp_owns = opp_state is not None and ball_control(opp_state)[0]
            if goal_scored or lack_of_progress:
                self._pending_loss = 0
            elif opp_owns or ball_out_raw:
                out["ball_lost"] = True
                self._pending_loss = 0
            else:
                self._pending_loss -= 1
                if self._pending_loss == 0:
                    out["ball_lost"] = True

        if self._possessed:
            vel = np.asarray(state.robot_vel, float)
            speed = float(np.linalg.norm(vel))
            cur = vel / speed if speed >= TURN_MIN_SPEED else None
            if self._hold > 0:
                self._hold -= 1
                if self._hold == 0:
                    if self._cooldown == 0 and self._turns < TURN_MAX_PER_EP:
                        out["direction_change"] = True
                        self._turns += 1
                        self._cooldown = TURN_COOLDOWN
                    self._ref_dir = self._turn_dir
            elif cur is not None:
                if self._ref_dir is None:
                    self._ref_dir = cur
                elif float(np.dot(cur, self._ref_dir)) <= _TURN_MIN_COS:
                    self._hold = TURN_HOLD_STEPS
                    self._turn_dir = cur

        out["in_possession"] = self._possessed
        out["near_possession"] = bool(near)
        return out
