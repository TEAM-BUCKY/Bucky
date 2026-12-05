from __future__ import annotations

import numpy as np

from bucky.game.field import COLLISION_DIST, GOAL_HALF_WIDTH, HALF_W, ball_out_of_play
from bucky.physics.backend import PhysicsState
from bucky.rewards import CAPTURE_RADIUS

SHOT_SPEED = 0.6
KICK_LOST_WINDOW = 40
KICK_GOAL_WINDOW = 60
RISKY_RADIUS = 0.30
BLOCK_RADIUS = COLLISION_DIST
KICK_AT_OPP_RANGE = 0.8
CONTACT_DIST = COLLISION_DIST + 0.02


def _owns(state: PhysicsState) -> tuple[bool, float]:
    delta = state.ball_pos - state.robot_pos
    dist = float(np.linalg.norm(delta))
    if dist >= CAPTURE_RADIUS or dist < 1e-9:
        return False, dist
    heading_vec = np.array([np.cos(state.robot_heading), np.sin(state.robot_heading)])
    return bool(np.dot(heading_vec, delta) > 0.0), dist


def _incoming_shot_on_own_goal(ball_pos, ball_vel) -> bool:
    if ball_vel[0] >= -SHOT_SPEED:
        return False
    s = (-HALF_W - ball_pos[0]) / ball_vel[0]
    if s <= 0:
        return False
    y_at = ball_pos[1] + ball_vel[1] * s
    return abs(y_at) < GOAL_HALF_WIDTH


class PlayEventTracker:
    """Stateful per-episode detector."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self._last_owner: str | None = None
        self._kick_lost_timer = 0
        self._kick_goal_timer = 0
        self._bounce_since_kick = False
        self._shot_live = False
        self._shot_credited = False
        self._shot_in_flight = False
        self._shot_departed = False

    def update(self, state_a: PhysicsState, state_b: PhysicsState, phys_info: dict) -> dict:
        ball_pos = state_a.ball_pos
        ball_vel = state_a.ball_vel
        a_owns, a_dist = _owns(state_a)
        b_owns, b_dist = _owns(state_b)
        goal_a = bool(phys_info.get("goal_a", False))
        goal_b = bool(phys_info.get("goal_b", False))

        if a_owns and b_owns:
            owner = "a" if a_dist <= b_dist else "b"
        elif a_owns:
            owner = "a"
        elif b_owns:
            owner = "b"
        else:
            owner = self._last_owner

        out: dict = {}

        if owner == "a" and self._last_owner == "b":
            out["stole_ball"] = True
            out["steal_gradient"] = float(np.clip(0.5 + 0.5 * ball_pos[0] / HALF_W, 0.0, 1.0))
        self._last_owner = owner

        if phys_info.get("kicked_a", False):
            self._kick_lost_timer = KICK_LOST_WINDOW
            self._kick_goal_timer = KICK_GOAL_WINDOW
            self._bounce_since_kick = False
            self._shot_in_flight = True
            self._shot_departed = False
            out.update(self._kick_shot_eval(state_a, state_b))

        if self._kick_goal_timer > 0 and phys_info.get("ball_wall_bounce", False):
            self._bounce_since_kick = True

        if self._kick_lost_timer > 0:
            self._kick_lost_timer -= 1
            if goal_a:
                self._kick_lost_timer = 0
            elif owner == "b":
                out["kick_lost"] = True
                self._kick_lost_timer = 0

        if goal_a and self._kick_goal_timer > 0:
            if a_dist > CONTACT_DIST:
                out["kicked_goal"] = True
            if self._bounce_since_kick:
                out["bank_shot"] = True
        if self._kick_goal_timer > 0:
            self._kick_goal_timer -= 1

        if self._shot_in_flight:
            if not self._shot_departed and a_dist > CONTACT_DIST:
                self._shot_departed = True
            if goal_a:
                self._shot_in_flight = False
            elif self._shot_departed and ball_out_of_play(ball_pos):
                out["shot_out_of_bounds"] = True
                self._shot_in_flight = False
            elif self._shot_departed and (a_owns or owner == "b"):
                self._shot_in_flight = False

        live_now = _incoming_shot_on_own_goal(ball_pos, ball_vel)
        if (self._shot_live and not self._shot_credited and not live_now
                and not goal_b and a_dist < CONTACT_DIST):
            out["blocked_shot"] = True
            self._shot_credited = True
        if not live_now:
            self._shot_credited = False
        self._shot_live = live_now

        return out

    def _kick_shot_eval(self, state_a: PhysicsState, state_b: PhysicsState) -> dict:
        ball = state_a.ball_pos
        shot_dir = np.array([np.cos(state_a.robot_heading), np.sin(state_a.robot_heading)])
        to_b = state_b.robot_pos - ball
        proj = float(np.dot(to_b, shot_dir))
        if proj <= 0:
            return {}
        perp = float(np.linalg.norm(to_b - shot_dir * proj))

        if proj < KICK_AT_OPP_RANGE and perp < BLOCK_RADIUS:
            return {"kick_at_opponent": True}

        if shot_dir[0] <= 1e-6:
            return {}
        s_goal = (HALF_W - ball[0]) / shot_dir[0]
        if s_goal <= 0 or proj > s_goal:
            return {}
        y_at = ball[1] + shot_dir[1] * s_goal
        if abs(y_at) >= GOAL_HALF_WIDTH:
            return {}
        if BLOCK_RADIUS <= perp < RISKY_RADIUS:
            factor = float(np.clip((RISKY_RADIUS - perp) / (RISKY_RADIUS - BLOCK_RADIUS), 0.0, 1.0))
            return {"risky_shot": True, "risky_factor": factor}
        return {}
