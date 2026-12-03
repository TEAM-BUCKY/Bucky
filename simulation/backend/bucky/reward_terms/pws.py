"""The five PWS reward weights (PWS §9.3, Bijlage A "gewichtentabel versie 1.0").

Following Bassani et al. (2020), *A Framework for Studying Reinforcement Learning and Sim-to-Real
in Robot Soccer*, the reward rewards the actual goal (scoring) and also adds shaping terms
that guide the model during the task:

* goal           — scoring (the actual objective)
* ball_distance  — getting closer to the ball ("dichterbij de bal geeft meer punten")
* ball_position  — the ball moving away from our half toward the opponent's half
* kick_goal      — a goal scored with the kicker (a shot, not a dribble)
* smoothness     — smooth driving ("gladheid"): penalise jerky action changes

Design cycle 3 (§9.3.3) adds face_ball / face_goal (looking, gated by possession),
direction_change (turning with the ball) and ball_lost (losing the ball).

The shaping terms ``ball_distance`` and ``ball_position`` are *potential-based*,
``Φ(s') − Φ(s)`` (Ng, Harada & Russell, 1999). Two consequences:

1. Over an episode they telescope to ``Φ(end) − Φ(start)``, so they are bounded and cannot be
   farmed by e.g. hovering near the ball.
2. They do not change which policy is optimal. They only make it faster to find.
"""
from __future__ import annotations

import numpy as np

from bucky.game.field import ARENA_HALF_X, ARENA_HALF_Y, FIELD_W, OPP_GOAL
from bucky.possession import ball_control
from bucky.reward_terms.registry import RewardContext, reward_term

OWN_GOAL = -OPP_GOAL
# Largest possible robot↔ball distance (corner to corner of the arena, incl. the wall band).
ARENA_DIAG = float(np.hypot(2 * ARENA_HALF_X, 2 * ARENA_HALF_Y))


def ball_distance_potential(robot_pos, ball_pos) -> float:
    """Φ_d ∈ [0, 1]: 1 when the robot is on the ball, 0 at the largest possible distance."""
    d = float(np.linalg.norm(np.asarray(ball_pos) - np.asarray(robot_pos)))
    return 1.0 - min(1.0, d / ARENA_DIAG)


def ball_position_potential(ball_pos) -> float:
    """Φ_b ∈ [-0.5, 0.5]: +0.5 at the opponent goal, -0.5 at our own goal, 0 on the centre line.

    Bassani's ball-potential: (distance to own goal − distance to opponent goal), normalised.
    """
    d_own = float(np.linalg.norm(np.asarray(ball_pos) - OWN_GOAL))
    d_opp = float(np.linalg.norm(np.asarray(ball_pos) - OPP_GOAL))
    return float(np.clip((d_own - d_opp) / (2.0 * FIELD_W), -0.5, 0.5))


@reward_term("goal", weight=10, group="pws",
             description="+1 per goal scored (the real objective).")
def goal(ctx: RewardContext) -> float:
    return 1.0 if ctx.info.get("goal_scored", False) else 0.0


@reward_term("ball_distance", weight=2, group="pws",
             description="ΔΦ, Φ = 1 − d(robot, ball)/arena diagonal. Getting closer to the ball pays; "
                         "the episode sum is in [-1, 1].")
def ball_distance(ctx: RewardContext) -> float:
    return (ball_distance_potential(ctx.s1.robot_pos, ctx.s1.ball_pos)
            - ball_distance_potential(ctx.s0.robot_pos, ctx.s0.ball_pos))


@reward_term("ball_position", weight=4, group="pws",
             description="ΔΦ, Φ = (d(ball, own goal) − d(ball, opp goal)) / 2·field length. "
                         "Moving the ball toward the opponent goal pays.")
def ball_position(ctx: RewardContext) -> float:
    return ball_position_potential(ctx.s1.ball_pos) - ball_position_potential(ctx.s0.ball_pos)


@reward_term("kick_goal", weight=5, group="pws",
             description="+1 per goal scored with the kicker (on top of `goal`): a shot is worth "
                         "more than a dribbled goal.")
def kick_goal(ctx: RewardContext) -> float:
    info = ctx.info
    return 1.0 if info.get("goal_scored", False) and info.get("kicked_goal", False) else 0.0


@reward_term("smoothness", weight=2, group="pws",
             description="−Σ|a_t − a_{t−1}| over vx, vy, ω, divided by 6·episode length (the "
                         "largest possible change), so the episode sum is in [-1, 0].")
def smoothness(ctx: RewardContext) -> float:
    if ctx.action is None or ctx.prev_action is None:
        return 0.0
    da = np.abs(np.asarray(ctx.action[:3], dtype=float) - np.asarray(ctx.prev_action[:3], dtype=float))
    return -float(np.sum(da)) / (6.0 * max(1, int(ctx.max_steps)))


def facing_cos(robot_pos, robot_heading, target) -> float:
    """cos∠(heading, target − robot) ∈ [-1, 1]; 1 when the front (kicker) points straight at it."""
    v = np.asarray(target, dtype=float) - np.asarray(robot_pos, dtype=float)
    n = float(np.linalg.norm(v))
    if n < 1e-6:
        return 1.0
    return float(np.cos(robot_heading) * v[0] + np.sin(robot_heading) * v[1]) / n


def _possession_flags(ctx: RewardContext) -> tuple[bool, bool]:
    """(in_possession, near_possession) from the env's PossessionTracker, or — when the env
    didn't supply them (e.g. a direct ``compute_rewards`` call) — the stateless rule."""
    info = ctx.info
    if "in_possession" in info and "near_possession" in info:
        return bool(info["in_possession"]), bool(info["near_possession"])
    owns, near, _ = ball_control(ctx.s1)
    return owns, near


# ── PWS design cycle 3 (§9.3.3): looking split by possession + dribble terms ──────────────────
# Cycle 2's single `facing` term (max of cos-to-ball, cos-to-goal) let the robot stare at the
# goal all the time, even while chasing the ball (§9.3.2.3). Now looking at the goal only pays
# with the ball (nearly) in possession, and looking at the ball only pays without it. In the
# "near but not yet owned" band both pay, which rewards lining up ball-and-goal.

@reward_term("face_ball", weight=2, group="pws",
             description="Looking at the ball while NOT in possession: (cos∠(heading, ball) + 1)/2 "
                         "per step, divided by episode length, so the episode sum is in [0, 1]. "
                         "0 while the ball is in possession.")
def face_ball(ctx: RewardContext) -> float:
    in_pos, _ = _possession_flags(ctx)
    if in_pos:
        return 0.0
    s = ctx.s1
    return (facing_cos(s.robot_pos, s.robot_heading, s.ball_pos) + 1.0) / 2.0 / max(1, int(ctx.max_steps))


@reward_term("face_goal", weight=3, group="pws",
             description="Looking at the opponent goal while the ball is in (or nearly in) "
                         "possession: (cos∠(heading, opp goal) + 1)/2 per step, divided by episode "
                         "length, so the episode sum is in [0, 1]. 0 away from the ball.")
def face_goal(ctx: RewardContext) -> float:
    in_pos, near = _possession_flags(ctx)
    if not (in_pos or near):
        return 0.0
    s = ctx.s1
    return (facing_cos(s.robot_pos, s.robot_heading, OPP_GOAL) + 1.0) / 2.0 / max(1, int(ctx.max_steps))


@reward_term("direction_change", weight=2, group="pws",
             description="+1 per successful change of direction with the ball: travel direction "
                         "turns ≥30° in possession and the ball is still held 0.2 s later "
                         "(1 s cooldown, max 3 per episode).")
def direction_change(ctx: RewardContext) -> float:
    return 1.0 if ctx.info.get("direction_change", False) else 0.0


@reward_term("ball_lost", weight=3, group="pws",
             description="−1 per lost ball: possession ends (also by our own kick) and within 1.2 s "
                         "the ball doesn't score and isn't recaptured, or the opponent takes it, or "
                         "it goes out.")
def ball_lost(ctx: RewardContext) -> float:
    return -1.0 if ctx.info.get("ball_lost", False) else 0.0
