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


_PWS_RULES_SOLO = ["out_of_bounds", "defective", "lack_of_progress"]
_PWS_APPROACH = ["ball_distance", "smoothness", "face_ball", "out_of_bounds"]
_PWS_SOLO = ["goal", "ball_distance", "ball_position", "kick_goal", "smoothness",
             "face_ball", "face_goal", "direction_change", "ball_lost", *_PWS_RULES_SOLO]
_PWS_MATCH = [*_PWS_SOLO, "goal_against"]


@dataclass
class StageConfig:
    stage: Stage
    max_episode_steps: int
    ball_spawn_radius: float
    goal_present: bool
    active_reward_terms: list[str] = field(default_factory=list)
    legacy_active_reward_terms: list[str] = field(default_factory=list)
    opponent_present: bool = False
    spawn_mode: str = "default"
    recommended_ent_coef: float = 0.01
    static_opponent: bool = False
    description: str = ""


STAGE_CONFIGS: dict[Stage, StageConfig] = {
    Stage.APPROACH_STATIC_BALL: StageConfig(
        stage=Stage.APPROACH_STATIC_BALL,
        max_episode_steps=300,
        ball_spawn_radius=0.6,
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
        spawn_mode="shoot",
        active_reward_terms=_PWS_SOLO,
        legacy_active_reward_terms=[
            "approach", "speed", "ball_to_goal", "possession", "front_alignment",
            "goal", "predicted_goal", "in_goal",
            "kick_attempt", "kick_power_to_goal", "shot_on_goal", "kick_goal", "bank_shot",
            "shot_out_of_bounds", "out_of_bounds", "lack_of_progress", "defective", "spin",
            "time_penalty", "action_smoothness", "play_oob_ball", "stuck",
        ],
        opponent_present=False,
        recommended_ent_coef=0.02,
        description="Drive/kick the ball into an empty goal from varied positions (no opponent).",
    ),
    Stage.AIM_AND_KICK: StageConfig(
        stage=Stage.AIM_AND_KICK,
        max_episode_steps=400,
        ball_spawn_radius=0.5,
        goal_present=True,
        spawn_mode="kick_blend",
        active_reward_terms=_PWS_SOLO,
        legacy_active_reward_terms=[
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
        recommended_ent_coef=0.025,
        description="1v1 self-play: learner (robot A) vs a frozen-snapshot opponent (robot B).",
    ),
}


STAGE_CONFIGS[Stage.FULL_TRAINING] = StageConfig(
    **{**STAGE_CONFIGS[Stage.SELF_PLAY_1V1].__dict__, "stage": Stage.FULL_TRAINING,
       "description": "Meta-stage: APPROACH → PUSH → SELF_PLAY in one run (see FULL_TRAINING_PHASES)."}
)

FULL_TRAINING_PHASES: list[tuple[Stage, float]] = [
    (Stage.APPROACH_STATIC_BALL, 0.08),
    (Stage.PUSH_TO_EMPTY_GOAL, 0.10),
    (Stage.AIM_AND_KICK, 0.22),
    (Stage.SHOOT_AROUND_DEFENDER, 0.20),
    (Stage.SELF_PLAY_1V1, 0.40),
]


def get_stage_config(stage: Stage | str) -> StageConfig:
    return STAGE_CONFIGS[Stage(stage)]
