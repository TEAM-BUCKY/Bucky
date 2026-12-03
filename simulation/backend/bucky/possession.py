"""Ball possession tracking for the PWS cycle-3 reward terms (PWS §9.3.3).

The cycle-2 ``facing`` term paid for looking at *either* the ball or the opponent goal. The
cycle-2 evaluation (§9.3.2.3) found that this let the robot stare at the goal all the time,
which lost the ball and slowed down capturing it. Cycle 3 makes the look terms depend on
possession, and adds a direction-change reward and a ball-loss penalty. All of those need to
know who has the ball, so the logic lives here:

* :func:`ball_control` — stateless: does the robot control the ball right now / is it close?
* :class:`PossessionTracker` — stateful, one per env: possession with hysteresis, pending
  ball-loss resolution and direction-change events. Ticked once per step; its dict is merged
  into the reward ``info``.

This module only depends on numpy (no ``bucky.rewards`` import), so ``reward_terms`` can use it
without an import cycle.
"""
from __future__ import annotations

import numpy as np

from bucky.game.field import ball_out_of_play

# ── tunable thresholds ───────────────────────────────────────────────────────
POSSESSION_RADIUS = 0.14   # m; == rewards.CAPTURE_RADIUS (ball touching the front of the robot)
NEAR_RADIUS = 0.25         # m; "nearly in possession" — face_goal starts paying here
RELEASE_RADIUS = 0.20      # m; possession only ends past this (hysteresis vs POSSESSION_RADIUS)
ESTABLISH_STEPS = 3        # consecutive owning steps before possession counts (no brush-touches)
LOSS_WINDOW = 60           # steps (1.2 s) a lost ball has to score / be recaptured before it's a loss
TURN_MIN_DEG = 30.0        # travel direction must turn at least this much... (the sim has no
                           # dribbler: a curve holds the ball through ~40° at most, so 60° never fired)
TURN_MIN_SPEED = 0.3       # m/s ...while moving at least this fast...
TURN_HOLD_STEPS = 10       # ...and the ball must still be held this many steps later (0.2 s)
TURN_COOLDOWN = 50         # steps (1 s) between direction-change events
TURN_MAX_PER_EP = 3        # cap per episode so wiggling with the ball can't be farmed

_TURN_MIN_COS = float(np.cos(np.radians(TURN_MIN_DEG)))


def _heading_vec(heading: float) -> np.ndarray:
    return np.array([np.cos(heading), np.sin(heading)])


def ball_control(state) -> tuple[bool, bool, float]:
    """(owns, near, distance) for ``state``'s robot.

    owns: ball within POSSESSION_RADIUS and in front of the robot (same rule as the legacy
    possession reward / ``play_events._owns``). near: ball within NEAR_RADIUS and in front.
    """
    delta = np.asarray(state.ball_pos, float) - np.asarray(state.robot_pos, float)
    dist = float(np.linalg.norm(delta))
    if dist < 1e-9:
        return True, True, dist
    in_front = float(np.dot(_heading_vec(state.robot_heading), delta)) > 0.0
    return (in_front and dist < POSSESSION_RADIUS), (in_front and dist < NEAR_RADIUS), dist


class PossessionTracker:
    """Per-episode possession state. Call :meth:`reset` on env reset and :meth:`update` once per
    step; merge the returned dict into the reward ``info``.

    Emits ``in_possession``, ``near_possession`` (bool), ``ball_lost`` and ``direction_change``
    (bool events, True on the single step they resolve).
    """

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self._owned_steps = 0          # consecutive owning steps (toward ESTABLISH_STEPS)
        self._possessed = False
        self._pending_loss = 0         # >0: possession ended, steps left to score / recapture
        self._ref_dir: np.ndarray | None = None   # travel direction the next turn is measured from
        self._hold = 0                 # >0: a turn happened, waiting to see the ball is kept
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

        # ── possession with hysteresis ──
        self._owned_steps = self._owned_steps + 1 if owns else 0
        was_possessed = self._possessed
        if not self._possessed:
            if self._owned_steps >= ESTABLISH_STEPS:
                self._possessed = True
        else:
            ball_behind = float(np.dot(_heading_vec(state.robot_heading),
                                       np.asarray(state.ball_pos) - np.asarray(state.robot_pos))) <= 0.0
            # A kick sends the ball away on purpose; it ends possession at once (the outcome is
            # then judged by the pending-loss window below).
            if dist > RELEASE_RADIUS or ball_behind or kicked:
                self._possessed = False

        if self._possessed and not was_possessed:
            self._pending_loss = 0                 # recaptured: the earlier loss is cancelled
            self._ref_dir = None
            self._hold = 0
        elif was_possessed and not self._possessed:
            self._pending_loss = LOSS_WINDOW
            self._ref_dir = None
            self._hold = 0

        # ── pending ball loss ──
        if self._pending_loss > 0:
            opp_owns = opp_state is not None and ball_control(opp_state)[0]
            if goal_scored or lack_of_progress:
                self._pending_loss = 0             # it scored (not a loss) / already penalised
            elif opp_owns or ball_out_raw:
                out["ball_lost"] = True
                self._pending_loss = 0
            else:
                self._pending_loss -= 1
                if self._pending_loss == 0:
                    out["ball_lost"] = True

        # ── direction change with the ball ──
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
