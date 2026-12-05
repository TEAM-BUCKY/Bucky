from __future__ import annotations

from dataclasses import dataclass
from dataclasses import fields as dataclass_fields

import numpy as np

from bucky.game.field import GOAL_HALF_WIDTH, HALF_H, HALF_W, OPP_GOAL, WALL_BAND, robot_in_goal
from bucky.physics.backend import PhysicsState
from bucky.physics.python_backend import MAX_LINEAR

CAPTURE_RADIUS = 0.14
OWN_GOAL = -OPP_GOAL
DEFENSE_LANE_HALF = 0.35
QUICK_SHOT_WINDOW = 30.0
MAX_OMEGA_PENALTY = 29.0
ALIGN_RADIUS = 0.4
SHOT_SPEED_THRESHOLD = 1.2

STUCK_BALL_SPEED = 0.15
STUCK_ROBOT_SPEED = 0.15
KICK_OOB_EXTRA = 3.0


def _shot_enters_goal_mouth(ball_pos, ball_vel) -> bool:
    vx, vy = float(ball_vel[0]), float(ball_vel[1])
    if vx <= 1e-6:
        return False
    t_goal = (HALF_W - float(ball_pos[0])) / vx
    if t_goal <= 0.0:
        return False
    y_at_goal = float(ball_pos[1]) + vy * t_goal
    if abs(y_at_goal) >= GOAL_HALF_WIDTH:
        return False
    if vy > 1e-9:
        t_side = (HALF_H - float(ball_pos[1])) / vy
        if 0.0 < t_side < t_goal:
            return False
    elif vy < -1e-9:
        t_side = (-HALF_H - float(ball_pos[1])) / vy
        if 0.0 < t_side < t_goal:
            return False
    return True


@dataclass
class LegacyRewardConfig:
    w_approach: float = 2.5
    w_ball_to_goal: float = 5.0

    w_possession: float = 4.0
    w_front_align: float = 5.0
    w_front_misalign: float = -2.0
    w_defense_position: float = 3.0
    w_wasted_kick: float = -1.0

    possession_decay_steps: float = 40.0

    w_goal: float = 75.0
    w_goal_against: float = -70.0
    w_in_goal: float = -4.0
    w_predicted_goal: float = 75.0
    predicted_goal_horizon_steps: int = 75

    w_out_of_bounds: float = -50.0
    w_lack_of_progress: float = -5.0
    w_defective: float = -25.0
    w_spin: float = -0.3

    w_play_oob_ball: float = -0.15
    w_stuck: float = -0.1

    w_steal: float = 10.0
    w_blocked_shot: float = 15
    w_kick_goal: float = 18.0
    w_bank_shot: float = 20.0
    w_risky_shot: float = 2.0
    w_kick_lost: float = -8.0
    w_kick_at_opponent: float = -5.0
    w_shot_out_of_bounds: float = -12.0
    w_corner_camp: float = -0.4

    w_kick_attempt: float = 2.0
    w_kick_power_to_goal: float = 14
    w_kick_aim: float = 4.0
    w_kick_angle: float = 8.0
    w_quick_shot: float = 8.0

    w_shot_on_goal: float = 1.0

    w_speed: float = 0.1

    w_time: float = -0.05
    w_action_smooth: float = -0.02

    @classmethod
    def from_dict(cls, data: dict | None) -> "LegacyRewardConfig":
        """Build from a (partial) mapping of ``w_*`` weights, ignoring unknown keys."""
        if not data:
            return cls()
        fields = {f.name for f in dataclass_fields(cls)}
        return cls(**{k: float(v) for k, v in data.items() if k in fields})


@dataclass
class LegacyRewardTerms:
    approach: float = 0.0
    speed: float = 0.0
    ball_to_goal: float = 0.0

    possession: float = 0.0
    front_alignment: float = 0.0
    front_misalign: float = 0.0
    defense_position: float = 0.0
    wasted_kick: float = 0.0
    corner_camp: float = 0.0

    goal: float = 0.0
    goal_against: float = 0.0
    predicted_goal: float = 0.0
    in_goal: float = 0.0

    out_of_bounds: float = 0.0
    lack_of_progress: float = 0.0
    defective: float = 0.0
    spin: float = 0.0
    play_oob_ball: float = 0.0
    stuck: float = 0.0

    steal: float = 0.0
    blocked_shot: float = 0.0
    kick_goal: float = 0.0
    bank_shot: float = 0.0
    risky_shot: float = 0.0
    kick_lost: float = 0.0
    kick_at_opponent: float = 0.0
    shot_out_of_bounds: float = 0.0
    kick_attempt: float = 0.0
    kick_power_to_goal: float = 0.0
    kick_aim: float = 0.0
    kick_angle: float = 0.0
    quick_shot: float = 0.0
    shot_on_goal: float = 0.0

    time_penalty: float = 0.0
    action_smoothness: float = 0.0

    @property
    def total(self) -> float:
        return (self.approach + self.speed + self.ball_to_goal + self.possession +
                self.front_alignment + self.front_misalign + self.defense_position +
                self.wasted_kick + self.corner_camp + self.goal + self.goal_against +
                self.predicted_goal + self.in_goal +
                self.out_of_bounds + self.lack_of_progress + self.defective +
                self.spin + self.play_oob_ball + self.stuck +
                self.steal + self.blocked_shot + self.kick_goal +
                self.bank_shot + self.risky_shot + self.kick_lost +
                self.kick_at_opponent + self.shot_out_of_bounds + self.kick_attempt +
                self.kick_power_to_goal + self.kick_aim + self.kick_angle + self.quick_shot +
                self.shot_on_goal + self.time_penalty +
                self.action_smoothness)

    def as_dict(self) -> dict[str, float]:
        return {
            "approach": self.approach,
            "speed": self.speed,
            "ball_to_goal": self.ball_to_goal,
            "possession": self.possession,
            "front_alignment": self.front_alignment,
            "front_misalign": self.front_misalign,
            "defense_position": self.defense_position,
            "wasted_kick": self.wasted_kick,
            "corner_camp": self.corner_camp,
            "goal": self.goal,
            "goal_against": self.goal_against,
            "predicted_goal": self.predicted_goal,
            "in_goal": self.in_goal,
            "out_of_bounds": self.out_of_bounds,
            "lack_of_progress": self.lack_of_progress,
            "defective": self.defective,
            "spin": self.spin,
            "play_oob_ball": self.play_oob_ball,
            "stuck": self.stuck,
            "steal": self.steal,
            "blocked_shot": self.blocked_shot,
            "kick_goal": self.kick_goal,
            "bank_shot": self.bank_shot,
            "risky_shot": self.risky_shot,
            "kick_lost": self.kick_lost,
            "kick_at_opponent": self.kick_at_opponent,
            "shot_out_of_bounds": self.shot_out_of_bounds,
            "kick_attempt": self.kick_attempt,
            "kick_power_to_goal": self.kick_power_to_goal,
            "kick_aim": self.kick_aim,
            "kick_angle": self.kick_angle,
            "quick_shot": self.quick_shot,
            "shot_on_goal": self.shot_on_goal,
            "time_penalty": self.time_penalty,
            "action_smoothness": self.action_smoothness,
        }


def compute_legacy_rewards(
    s0: PhysicsState,
    s1: PhysicsState,
    config: LegacyRewardConfig,
    info: dict,
    action: np.ndarray | None = None,
    prev_action: np.ndarray | None = None,
) -> LegacyRewardTerms:
    terms = LegacyRewardTerms()

    ball_out_raw = bool(info.get("ball_out_raw", False))

    dwell = float(info.get("dwell_steps", 0))
    dwell_decay = max(0.0, 1.0 - dwell / max(1.0, config.possession_decay_steps))

    d_robot_ball_0 = float(np.linalg.norm(s0.ball_pos - s0.robot_pos))
    d_robot_ball_1 = float(np.linalg.norm(s1.ball_pos - s1.robot_pos))
    terms.approach = config.w_approach * (d_robot_ball_0 - d_robot_ball_1)

    robot_speed = float(np.linalg.norm(s1.robot_vel))
    if robot_speed > 1e-6:
        obj = (OPP_GOAL - s1.robot_pos) if d_robot_ball_1 < CAPTURE_RADIUS \
            else (s1.ball_pos - s1.robot_pos)
        obj_norm = float(np.linalg.norm(obj))
        if obj_norm > 1e-6:
            v_to_obj = float(np.dot(s1.robot_vel, obj / obj_norm))
            terms.speed = config.w_speed * max(0.0, v_to_obj) / MAX_LINEAR

    d_ball_goal_0 = float(np.linalg.norm(s0.ball_pos - OPP_GOAL))
    d_ball_goal_1 = float(np.linalg.norm(s1.ball_pos - OPP_GOAL))
    ball_to_goal = config.w_ball_to_goal * (d_ball_goal_0 - d_ball_goal_1)
    terms.ball_to_goal = min(0.0, ball_to_goal) if ball_out_raw else ball_to_goal

    if d_robot_ball_1 < CAPTURE_RADIUS and not ball_out_raw:
        heading_vec = np.array([np.cos(s1.robot_heading), np.sin(s1.robot_heading)])
        if np.dot(heading_vec, s1.ball_pos - s1.robot_pos) > 0:
            terms.possession = config.w_possession * dwell_decay
        else:
            terms.possession = -config.w_possession

    to_goal = OPP_GOAL - s1.ball_pos
    to_goal_dist = float(np.linalg.norm(to_goal))
    if to_goal_dist > 1e-6 and d_robot_ball_1 > 1e-6 and not ball_out_raw:
        goal_dir = to_goal / to_goal_dist
        approach_dir = (s1.ball_pos - s1.robot_pos) / d_robot_ball_1
        heading_vec = np.array([np.cos(s1.robot_heading), np.sin(s1.robot_heading)])
        face_ball = float(np.dot(heading_vec, approach_dir))
        drive_pos = float(np.dot(approach_dir, goal_dir))

        aligned = max(0.0, face_ball) * max(0.0, drive_pos)
        align = aligned ** 3
        prox = max(0.0, 1.0 - d_robot_ball_1 / ALIGN_RADIUS)
        terms.front_alignment = config.w_front_align * align * prox * dwell_decay

        terms.front_misalign = config.w_front_misalign * (1.0 - aligned) * prox

    if float(s1.ball_pos[0]) < 0.0 and not ball_out_raw:
        to_owngoal = OWN_GOAL - s1.ball_pos
        d_og = float(np.linalg.norm(to_owngoal))
        if d_og > 1e-6:
            gdir = to_owngoal / d_og
            rel = s1.robot_pos - s1.ball_pos
            along = float(np.dot(rel, gdir))
            if along > 0.0:
                lateral = float(np.linalg.norm(rel - along * gdir))
                on_line = max(0.0, 1.0 - lateral / DEFENSE_LANE_HALF)
                ahead = max(0.0, 1.0 - along / d_og)
                depth = min(1.0, -float(s1.ball_pos[0]) / HALF_W)
                terms.defense_position = config.w_defense_position * on_line * ahead * depth

    if info.get("goal_scored", False):
        terms.goal = config.w_goal

    if info.get("goal_against", False):
        terms.goal_against = config.w_goal_against

    if info.get("predicted_goal", False):
        terms.predicted_goal = config.w_predicted_goal
        quickness = max(0.0, 1.0 - float(info.get("dwell_steps", 0.0)) / QUICK_SHOT_WINDOW)
        terms.quick_shot = config.w_quick_shot * quickness

    if robot_in_goal(s1.robot_pos):
        terms.in_goal = config.w_in_goal

    if info.get("out_of_bounds", False):
        terms.out_of_bounds = config.w_out_of_bounds

    if info.get("lack_of_progress", False):
        terms.lack_of_progress = config.w_lack_of_progress

    if info.get("defective", False):
        terms.defective = config.w_defective

    if info.get("stole_ball", False):
        terms.steal = config.w_steal * float(info.get("steal_gradient", 0.0))
    if info.get("blocked_shot", False):
        terms.blocked_shot = config.w_blocked_shot
    if info.get("goal_scored", False) and info.get("kicked_goal", False):
        terms.kick_goal = config.w_kick_goal
    if info.get("goal_scored", False) and info.get("bank_shot", False):
        terms.bank_shot = config.w_bank_shot
    if info.get("risky_shot", False):
        terms.risky_shot = config.w_risky_shot * float(info.get("risky_factor", 1.0))
    if info.get("kick_lost", False):
        terms.kick_lost = config.w_kick_lost

    if info.get("shot_out_of_bounds", False) and not info.get("goal_scored", False):
        terms.shot_out_of_bounds = config.w_shot_out_of_bounds

    kick_at_opponent = bool(info.get("kick_at_opponent", False))
    if kick_at_opponent:
        terms.kick_at_opponent = config.w_kick_at_opponent

    if info.get("kicked", False) and not kick_at_opponent and not ball_out_raw \
            and _shot_enters_goal_mouth(s1.ball_pos, s1.ball_vel):
        speed = float(np.linalg.norm(s1.ball_vel))
        to_goal = OPP_GOAL - s1.ball_pos
        to_goal_norm = float(np.linalg.norm(to_goal))
        if speed > 1e-6 and to_goal_norm > 1e-6:
            cos_to_goal = float(np.dot(s1.ball_vel / speed, to_goal / to_goal_norm))
            terms.kick_attempt = config.w_kick_attempt
            terms.kick_power_to_goal = config.w_kick_power_to_goal * max(0.0, cos_to_goal) ** 2

    if info.get("kicked", False) and not kick_at_opponent and not ball_out_raw \
            and float(s1.ball_pos[0]) > 0.0:
        speed_k = float(np.linalg.norm(s1.ball_vel))
        to_goal_k = OPP_GOAL - s1.ball_pos
        n_k = float(np.linalg.norm(to_goal_k))
        if speed_k > 1e-6 and n_k > 1e-6:
            cos_k = float(np.dot(s1.ball_vel / speed_k, to_goal_k / n_k))
            terms.kick_aim = config.w_kick_aim * max(0.0, cos_k) ** 3

        p1 = np.array([HALF_W, GOAL_HALF_WIDTH]); p2 = np.array([HALF_W, -GOAL_HALF_WIDTH])
        v1 = p1 - s1.ball_pos; v2 = p2 - s1.ball_pos
        nv1 = float(np.linalg.norm(v1)); nv2 = float(np.linalg.norm(v2))
        if nv1 > 1e-6 and nv2 > 1e-6:
            width = float(np.arccos(np.clip(np.dot(v1, v2) / (nv1 * nv2), -1.0, 1.0)))
            terms.kick_angle = config.w_kick_angle * min(1.0, width) ** 2

    if info.get("kicked", False) and not ball_out_raw and float(s1.ball_pos[0]) > 0.0 \
            and not _shot_enters_goal_mouth(s1.ball_pos, s1.ball_vel):
        terms.wasted_kick = config.w_wasted_kick

    if not ball_out_raw and float(s1.ball_pos[0]) > 0.55 \
            and abs(float(s1.ball_pos[1])) > GOAL_HALF_WIDTH + 0.08 \
            and abs(float(s1.ball_pos[1])) > HALF_H - 0.18 \
            and d_robot_ball_1 < CAPTURE_RADIUS + 0.06:
        terms.corner_camp = config.w_corner_camp

    ball_speed = float(np.linalg.norm(s1.ball_vel))
    if ball_speed > SHOT_SPEED_THRESHOLD and d_robot_ball_1 > CAPTURE_RADIUS and not ball_out_raw \
            and _shot_enters_goal_mouth(s1.ball_pos, s1.ball_vel):
        to_goal = OPP_GOAL - s1.ball_pos
        to_goal_norm = float(np.linalg.norm(to_goal))
        if to_goal_norm > 1e-6:
            goal_dir = to_goal / to_goal_norm
            vel_to_goal = float(np.dot(s1.ball_vel, goal_dir))
            terms.shot_on_goal = config.w_shot_on_goal * max(0.0, vel_to_goal)

    if ball_out_raw:
        over = max(abs(float(s1.ball_pos[0])) - HALF_W,
                   abs(float(s1.ball_pos[1])) - HALF_H, 0.0)
        pen = 1.0 + over / WALL_BAND
        if info.get("kicked", False):
            pen += KICK_OOB_EXTRA
        terms.play_oob_ball = config.w_play_oob_ball * pen

    if (d_robot_ball_1 > CAPTURE_RADIUS and not ball_out_raw
            and ball_speed < STUCK_BALL_SPEED and robot_speed < STUCK_ROBOT_SPEED):
        terms.stuck = config.w_stuck

    excess_spin = max(0.0, abs(s1.robot_omega) - MAX_OMEGA_PENALTY)
    terms.spin = config.w_spin * excess_spin

    terms.time_penalty = config.w_time

    if action is not None and prev_action is not None:
        da = np.asarray(action[:3]) - np.asarray(prev_action[:3])
        terms.action_smoothness = config.w_action_smooth * float(np.sum(da ** 2))

    return terms
