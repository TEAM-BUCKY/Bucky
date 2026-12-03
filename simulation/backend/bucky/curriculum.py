"""Training curriculum stages.

Stage enum + per-stage env configs. Stages:
  APPROACH_STATIC_BALL  → robot learns to reach ball (internal full-training phase)
  PUSH_TO_EMPTY_GOAL    → robot learns to score (internal full-training phase)
  SELF_PLAY_1V1         → 1v1 vs frozen-snapshot opponent
  FULL_TRAINING         → meta-stage: runs APPROACH → PUSH → SELF_PLAY in one job (see FULL_TRAINING_PHASES)
  SELF_PLAY_2V2         → STUB: requires bucky_team.py multi-agent env
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum


class Stage(str, Enum):
    APPROACH_STATIC_BALL = "APPROACH_STATIC_BALL"
    PUSH_TO_EMPTY_GOAL = "PUSH_TO_EMPTY_GOAL"
    AIM_AND_KICK = "AIM_AND_KICK"
    SHOOT_AROUND_DEFENDER = "SHOOT_AROUND_DEFENDER"
    SELF_PLAY_1V1 = "SELF_PLAY_1V1"
    FULL_TRAINING = "FULL_TRAINING"
    SELF_PLAY_2V2 = "SELF_PLAY_2V2"



# ── PWS reward-term whitelists per stage (PWS §9.3) ─────────────────────────────────────────────
_PWS_RULES_SOLO = ["out_of_bounds", "defective", "lack_of_progress"]
# Drive-to-ball drill: no goal on the field, so only closing in (smoothly, staying in bounds) pays.
_PWS_APPROACH = ["ball_distance", "smoothness", "face_ball", "out_of_bounds"]
# Single-robot scoring drills: all five PWS weights + the solo rule penalties.
# Design cycle 3 (§9.3.3): looking split by possession, plus turning with / losing the ball.
_PWS_SOLO = ["goal", "ball_distance", "ball_position", "kick_goal", "smoothness",
             "face_ball", "face_goal", "direction_change", "ball_lost", *_PWS_RULES_SOLO]
# 1v1 match: everything, including the goal-against penalty.
_PWS_MATCH = [*_PWS_SOLO, "goal_against"]


@dataclass
class StageConfig:
    stage: Stage
    max_episode_steps: int
    ball_spawn_radius: float
    goal_present: bool
    # Reward terms that count in this stage under the default PWS reward profile (names from
    # bucky/reward_terms). Empty = every term of the profile.
    active_reward_terms: list[str] = field(default_factory=list)
    # The same whitelist for the old `legacy` reward profile (bucky/reward_terms/legacy.py).
    legacy_active_reward_terms: list[str] = field(default_factory=list)
    opponent_present: bool = False
    # Spawn layout for single-agent stages (BuckySingleEnv._place_entities):
    #   "default"    → robot near centre, ball within ball_spawn_radius of it (APPROACH).
    #   "shoot"      → ball on the centre line at varied y; robot anywhere on its own (-x) half,
    #                  random heading — forces aiming at the goal from off-centre (PUSH).
    #   "kick_blend" → ball scattered; robot placed behind it (goal-opposite side) at a widely
    #                  varied distance + angular jitter, random heading — blends close aim shots
    #                  and mid-range strikes (AIM_AND_KICK).
    spawn_mode: str = "default"
    # Default PPO entropy coefficient for this stage when the model config doesn't set one.
    # Kick/self-play stages want more exploration (firing the kicker, breaking symmetry).
    recommended_ent_coef: float = 0.01
    # A drill that runs in the self-play env (opponent_present=True) but with the opponent FROZEN as
    # a passive obstacle the learner must shoot around (no learned/snapshot opponent). The env places
    # it on the ball→goal line and ends the episode one-shot on a made/inevitable goal.
    static_opponent: bool = False
    description: str = ""


STAGE_CONFIGS: dict[Stage, StageConfig] = {
    # ── Foundational single-agent drills (no opponent) ──────────────────────────
    # Run in BuckySingleEnv (35-dim obs). Train these first, then transfer into
    # SELF_PLAY_1V1 (the trainer expands the 35→39-dim input layer on resume).
    Stage.APPROACH_STATIC_BALL: StageConfig(
        stage=Stage.APPROACH_STATIC_BALL,
        max_episode_steps=300,
        ball_spawn_radius=0.6,           # ball placed up to 0.6 m from the robot, stationary
        goal_present=True,
        active_reward_terms=_PWS_APPROACH,
        legacy_active_reward_terms=[
            "approach", "speed", "possession", "front_alignment",
            "stuck", "out_of_bounds", "in_goal", "spin",
            "time_penalty", "action_smoothness",
        ],
        opponent_present=False,
        recommended_ent_coef=0.01,
        description="Robot learns to drive to a stationary ball (no goal/kick terms).",
    ),
    Stage.PUSH_TO_EMPTY_GOAL: StageConfig(
        stage=Stage.PUSH_TO_EMPTY_GOAL,
        max_episode_steps=600,
        ball_spawn_radius=0.9,
        goal_present=True,
        spawn_mode="shoot",              # ball on the centre line, robot anywhere on its own half
        active_reward_terms=_PWS_SOLO,
        legacy_active_reward_terms=[
            "approach", "speed", "ball_to_goal", "possession", "front_alignment",
            "goal", "predicted_goal", "in_goal",
            "kick_attempt", "kick_power_to_goal", "shot_on_goal", "kick_goal", "bank_shot",
            "shot_out_of_bounds", "out_of_bounds", "lack_of_progress", "defective", "spin",
            "time_penalty", "action_smoothness", "play_oob_ball", "stuck",
        ],
        opponent_present=False,
        recommended_ent_coef=0.02,       # encourage firing the kicker
        description="Drive/kick the ball into an empty goal from varied positions (no opponent).",
    ),
    Stage.AIM_AND_KICK: StageConfig(
        stage=Stage.AIM_AND_KICK,
        max_episode_steps=400,
        ball_spawn_radius=0.5,
        goal_present=True,
        spawn_mode="kick_blend",         # robot behind a scattered ball, close↔mid distance
        active_reward_terms=_PWS_SOLO,
        legacy_active_reward_terms=[
            # NOTE: plain ``goal`` is intentionally omitted — in the kicking drill the only way to
            # earn scoring credit is to fire the kicker. Scoring is paid by the kick-gated terms
            # ``predicted_goal``/``kick_goal`` (both require info["kicked"]), so a dribbled-in goal
            # earns ~nothing while a clean kick earns the full payout.
            "approach", "speed", "ball_to_goal", "front_alignment", "front_misalign",
            "predicted_goal", "in_goal",
            "kick_attempt", "kick_power_to_goal", "kick_aim", "kick_angle", "shot_on_goal", "kick_goal", "bank_shot",
            "wasted_kick",
            "shot_out_of_bounds", "out_of_bounds", "lack_of_progress", "defective", "spin",
            "time_penalty", "action_smoothness", "play_oob_ball", "stuck",
        ],
        opponent_present=False,
        recommended_ent_coef=0.02,
        description="Aim the kicker: shoot a scattered ball into the goal from varied angles/ranges.",
    ),
    Stage.SHOOT_AROUND_DEFENDER: StageConfig(
        stage=Stage.SHOOT_AROUND_DEFENDER,
        max_episode_steps=400,
        ball_spawn_radius=0.5,
        goal_present=True,
        # Runs in the self-play env (43-dim, sonar sees the obstacle) with the opponent FROZEN as a
        # passive defender on the ball→goal line. The learner must thread a shot to an open corner or
        # BANK it off a side wall around the defender. predicted_goal already rolls the ball through
        # wall bounces with an interception check at the defender, so a banked shot that avoids the
        # defender and scores is credited; bank_shot adds a premium on top. Plain ``goal`` omitted —
        # only kicked goals score, same as AIM_AND_KICK.
        active_reward_terms=_PWS_SOLO,
        legacy_active_reward_terms=[
            "approach", "speed", "ball_to_goal", "front_alignment", "front_misalign",
            "predicted_goal", "in_goal",
            "kick_attempt", "kick_power_to_goal", "kick_aim", "kick_angle", "kick_goal", "bank_shot", "wasted_kick",
            "shot_out_of_bounds", "out_of_bounds", "lack_of_progress", "defective", "spin",
            "time_penalty", "action_smoothness", "play_oob_ball", "stuck",
        ],
        opponent_present=True,
        static_opponent=True,
        recommended_ent_coef=0.025,
        description="Shoot/bank around a stationary defender into the goal.",
    ),
    Stage.SELF_PLAY_1V1: StageConfig(
        stage=Stage.SELF_PLAY_1V1,
        max_episode_steps=1500,
        ball_spawn_radius=0.5,
        goal_present=True,
        active_reward_terms=_PWS_MATCH,
        legacy_active_reward_terms=[
            # plain ``goal`` omitted (``goal_against`` kept): only KICKED goals score here.
            # Dense camping farms (front_alignment, possession, defense_position, front_misalign,
            # shot_on_goal) stay stripped. ALSO removed now: ``ball_to_goal`` (it rewarded advancing
            # the ball — easily earned by DRIBBLING, so the policy regressed to dribbling the ball
            # over the line instead of shooting) and ``wasted_kick`` (its penalty was suppressing
            # shots — the robot stopped kicking entirely, even open nets from distance). Net: the
            # ONLY way to be rewarded near the goal is to KICK it in (predicted_goal/kick_power/
            # kick_goal/bank_shot), exactly like the AIM_AND_KICK drill that finishes at 92%.
            # ``approach`` stays (robot→ball, not a dribble reward).
            "approach", "speed",
            "goal_against",
            "predicted_goal", "in_goal",
            "steal", "blocked_shot", "kick_attempt", "kick_power_to_goal", "kick_aim", "kick_angle",
            "kick_goal", "bank_shot", "risky_shot", "kick_lost", "kick_at_opponent",
            "shot_out_of_bounds",
            "out_of_bounds", "lack_of_progress", "defective", "spin", "time_penalty",
            "action_smoothness", "play_oob_ball", "stuck",
        ],
        opponent_present=True,
        recommended_ent_coef=0.025,  # more exploration so the two robots don't lock into a symmetric stalemate (0.04 trialled, no benefit)
        description="1v1 self-play: learner (robot A) vs a frozen-snapshot opponent (robot B).",
    ),
}

# Safety net: FULL_TRAINING is a meta-stage the trainer expands into the phases below — it never
# builds an env directly. Mirror SELF_PLAY_1V1 so any incidental get_stage_config() call is sane.

STAGE_CONFIGS[Stage.FULL_TRAINING] = StageConfig(
    **{**STAGE_CONFIGS[Stage.SELF_PLAY_1V1].__dict__, "stage": Stage.FULL_TRAINING,
       "description": "Meta-stage: APPROACH → PUSH → SELF_PLAY in one run (see FULL_TRAINING_PHASES)."}
)

# The phases FULL_TRAINING runs, in order, with each one's default fraction of the total budget
# (steps or wall-clock). Overridable per run via the config's ``full_training_split``.
FULL_TRAINING_PHASES: list[tuple[Stage, float]] = [
    (Stage.APPROACH_STATIC_BALL, 0.08),
    (Stage.PUSH_TO_EMPTY_GOAL, 0.10),
    (Stage.AIM_AND_KICK, 0.22),            # incl. tight-corner / dead-angle finishing (33% of spawns)
    (Stage.SHOOT_AROUND_DEFENDER, 0.20),   # match-scoring vs a live defender — kept strong
    (Stage.SELF_PLAY_1V1, 0.40),           # more self-play → stronger match player (run#4-like)
]


def get_stage_config(stage: Stage | str) -> StageConfig:
    return STAGE_CONFIGS[Stage(stage)]
