from __future__ import annotations

import numpy as np

from bucky.fastmath import clip, norm2

from bucky.game.field import ARENA_HALF_X, ARENA_HALF_Y, FIELD_W, OPP_GOAL
from bucky.possession import ball_control
from bucky.reward_terms.registry import RewardContext, reward_term

OWN_GOAL = -OPP_GOAL
ARENA_DIAG = float(np.hypot(2 * ARENA_HALF_X, 2 * ARENA_HALF_Y))
_OWN_X, _OWN_Y = float(OWN_GOAL[0]), float(OWN_GOAL[1])
_OPP_X, _OPP_Y = float(OPP_GOAL[0]), float(OPP_GOAL[1])


def ball_distance_potential(robot_pos, ball_pos) -> float:
    d = norm2((float(ball_pos[0]) - float(robot_pos[0]), float(ball_pos[1]) - float(robot_pos[1])))
    return 1.0 - min(1.0, d / ARENA_DIAG)


def ball_position_potential(ball_pos) -> float:
    """Φ_b ∈ [-0.5, 0.5]: +0.5 at the opponent goal, -0.5 at our own goal, 0 on the centre line."""
    bx, by = float(ball_pos[0]), float(ball_pos[1])
    d_own = norm2((bx - _OWN_X, by - _OWN_Y))
    d_opp = norm2((bx - _OPP_X, by - _OPP_Y))
    return float(clip((d_own - d_opp) / (2.0 * FIELD_W), -0.5, 0.5))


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
    v = np.asarray(target, dtype=float) - np.asarray(robot_pos, dtype=float)
    n = float(np.linalg.norm(v))
    if n < 1e-6:
        return 1.0
    return float(np.cos(robot_heading) * v[0] + np.sin(robot_heading) * v[1]) / n


def _possession_flags(ctx: RewardContext) -> tuple[bool, bool]:
    info = ctx.info
    if "in_possession" in info and "near_possession" in info:
        return bool(info["in_possession"]), bool(info["near_possession"])
    owns, near, _ = ball_control(ctx.s1)
    return owns, near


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
