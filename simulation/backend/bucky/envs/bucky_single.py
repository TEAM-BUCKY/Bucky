"""Gymnasium single-agent env for Bucky (stage 1 & 2).

Observation: robot-egocentric only — no ground-truth global pose.
Action: body-frame velocity [vx, vy, ω] in [-1, 1], scaled to physical limits.
"""
from __future__ import annotations

from collections import deque

import gymnasium as gym
import numpy as np
from gymnasium import spaces

from bucky.game import field
from bucky.curriculum import Stage, StageConfig, get_stage_config
from bucky.obs import OBS_DIM, build_observation
from bucky.physics.python_backend import PyPhysics, predict_goal_by_rollout
from bucky.play_events import CONTACT_DIST, KICK_GOAL_WINDOW
from bucky.possession import PossessionTracker
from bucky.randomization import DomainRandomConfig, EpisodeRandomization, sample_episode_randomization
from bucky.rewards import ALIGN_RADIUS, RewardConfig, RewardTerms, compute_rewards

# Action scaling (MAX_LINEAR / MAX_OMEGA) lives in PyPhysics.step — this env passes raw
# normalized actions through (with the motor-saturation factor on the linear dims).
OOB_GRACE_STEPS = 50
ROBOT_OOB_PENALTY_STEPS = 50

OBS_LOW = np.full(OBS_DIM, -3.0, dtype=np.float32)
OBS_HIGH = np.full(OBS_DIM, 3.0, dtype=np.float32)


class BuckySingleEnv(gym.Env):
    """RoboCup Junior Bucky single-agent gymnasium environment.

    Args:
        stage:        Curriculum stage (determines ball spawn, goal presence, rewards).
        domain_rand:  Enable domain randomization.
        reward_config: Reward term weights (optional override).
        viz_callback: Optional callable(state, reward_terms) for external visualization.
    """

    metadata = {"render_modes": ["human", "none"], "render_fps": 50}

    def __init__(
        self,
        stage: Stage | str = Stage.SELF_PLAY_1V1,
        domain_rand: bool = True,
        reward_config: RewardConfig | None = None,
        viz_callback=None,
        terminate_on_predicted_goal: bool = True,
    ) -> None:
        super().__init__()
        self._stage_cfg: StageConfig = get_stage_config(stage)
        self._rand_cfg = DomainRandomConfig(enabled=domain_rand)
        self._reward_cfg = reward_config or RewardConfig()
        self._viz_callback = viz_callback
        # Training accelerator: end the episode the instant a kicked shot is *predicted* to score
        # (paying goal-level credit early). Great for training, but in eval/viz it ends the episode
        # at the kick so the ball is never shown reaching the net — looking like "predicted a goal
        # but didn't score". Eval sets this False to let the shot play out to the real goal.
        self._terminate_on_predicted_goal = terminate_on_predicted_goal

        self.observation_space = spaces.Box(OBS_LOW, OBS_HIGH, dtype=np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, shape=(4,), dtype=np.float32)

        self._physics = PyPhysics()
        self._rng = np.random.default_rng()
        self._ep_rand: EpisodeRandomization = EpisodeRandomization()
        self._action_buffer: deque[np.ndarray] = deque()
        self._prev_action = np.zeros(4, dtype=np.float32)
        self._step_count = 0
        self._heading_drift = 0.0
        self._ball_out_steps = 0
        self._robot_penalty_steps = 0
        self._kick_goal_timer = 0
        self._bounce_since_kick = False
        self._shot_in_flight = False
        self._shot_departed = False
        self._dwell_steps = 0
        self._possession = PossessionTracker()

    def reset(self, *, seed: int | None = None, options: dict | None = None):
        super().reset(seed=seed)
        if seed is not None:
            self._rng = np.random.default_rng(seed)
        self._physics.reset(seed=seed)
        self._ep_rand = sample_episode_randomization(self._rand_cfg, self._rng)
        self._place_entities()
        self._action_buffer.clear()
        self._prev_action = np.zeros(4, dtype=np.float32)
        self._step_count = 0
        self._heading_drift = 0.0
        self._ball_out_steps = 0
        self._robot_penalty_steps = 0
        self._kick_goal_timer = 0
        self._bounce_since_kick = False
        self._shot_in_flight = False
        self._shot_departed = False
        self._dwell_steps = 0
        self._possession.reset()
        obs = self._get_obs()
        return obs, {}

    def step(self, action: np.ndarray):
        action = np.clip(action, -1.0, 1.0).astype(np.float32)

        # Robot is frozen during OOB penalty — ignore the agent's action.
        if self._robot_penalty_steps > 0:
            self._robot_penalty_steps -= 1
            vx, vy, omega, kick = 0.0, 0.0, 0.0, 0.0
        else:
            self._action_buffer.append(action.copy())
            latency = self._ep_rand.action_latency_steps
            buffered = len(self._action_buffer) > latency
            delayed_action = self._action_buffer[0] if buffered else action
            if len(self._action_buffer) > latency + 1:
                self._action_buffer.popleft()

            # Pass raw normalized actions; PyPhysics.step scales them to physical units. Motor
            # saturation (a domain-rand factor ≤1) still attenuates the linear command here.
            sat = self._ep_rand.motor_saturation
            vx = delayed_action[0] * sat
            vy = delayed_action[1] * sat
            omega = delayed_action[2]
            kick = delayed_action[3]

        state0 = self._physics._make_state()
        state1, info = self._physics.step(vx, vy, omega, kick)

        # Skilled-goal tracking (no opponent here): a goal counts as "kicked" if it follows
        # a recent kick with the ball free, and as a "bank shot" if a wall bounce intervened.
        if info["kicked"]:
            self._kick_goal_timer = KICK_GOAL_WINDOW
            self._bounce_since_kick = False
        if self._kick_goal_timer > 0 and info["ball_wall_bounce"]:
            self._bounce_since_kick = True
        if info["goal_scored"] and self._kick_goal_timer > 0:
            d_robot_ball = float(np.linalg.norm(state1.ball_pos - state1.robot_pos))
            info["kicked_goal"] = d_robot_ball > CONTACT_DIST
            info["bank_shot"] = self._bounce_since_kick
        if self._kick_goal_timer > 0:
            self._kick_goal_timer -= 1

        self._heading_drift += self._ep_rand.heading_drift_rate

        # Raw crossing flag: the ball is past the white line *this step* (pre-grace). Used to
        # attribute the out-of-bounds shot penalty to the kick that caused it (tight credit
        # assignment) and to suppress positive shaping while the ball is out (see compute_rewards).
        raw_ball_out = bool(info["ball_out"])
        if raw_ball_out:
            self._ball_out_steps += 1
        else:
            self._ball_out_steps = 0
        ball_relocated = self._ball_out_steps >= OOB_GRACE_STEPS
        if ball_relocated:
            # Rule §4.8/§4.9.5: replace the ball at the nearest neutral spot, play on.
            spot = field.nearest_neutral_spot(self._physics._ball_pos,
                                              occupied=[self._physics._robot_pos],
                                              clearance=field.COLLISION_DIST)
            self._physics._ball_pos = spot.copy()
            self._physics._ball_vel = np.zeros(2)
            self._ball_out_steps = 0

        info["ball_out"] = ball_relocated
        info["ball_out_raw"] = raw_ball_out

        # Shot out of bounds: a kicked ball that left the robot and then crossed the white line.
        # The penalty fires the moment the ball crosses (not after the 50-step relocation grace),
        # so it lands a few steps after the kick — close enough for γ=0.99 and the memoryless
        # policy to credit the kick. UNLESS it scored: a rebound into the goal fires goal_scored
        # (and ends the episode) first, so it never reaches this branch. Recapturing the ball
        # resolves the shot with no penalty.
        d_robot_ball = float(np.linalg.norm(state1.ball_pos - state1.robot_pos))
        if info["kicked"]:
            self._shot_in_flight = True
            self._shot_departed = False
        shot_out_of_bounds = False
        if self._shot_in_flight:
            if not self._shot_departed and d_robot_ball > CONTACT_DIST:
                self._shot_departed = True
            if info["goal_scored"]:
                self._shot_in_flight = False
            elif self._shot_departed and raw_ball_out:
                shot_out_of_bounds = True
                self._shot_in_flight = False
            elif self._shot_departed and d_robot_ball < CONTACT_DIST:
                self._shot_in_flight = False
        info["shot_out_of_bounds"] = shot_out_of_bounds

        robot_just_out = info["robot_fully_out"] and self._robot_penalty_steps == 0
        if robot_just_out:
            self._robot_penalty_steps = ROBOT_OOB_PENALTY_STEPS

        info["out_of_bounds"] = robot_just_out

        # Dwell counter (consecutive steps lingering near the ball within ALIGN_RADIUS, facing it)
        # → decays the possession + front_alignment rewards so camping on the ball stops paying.
        heading_vec = np.array([np.cos(state1.robot_heading), np.sin(state1.robot_heading)])
        facing = float(np.dot(heading_vec, state1.ball_pos - state1.robot_pos)) > 0
        if d_robot_ball < ALIGN_RADIUS and facing:
            self._dwell_steps += 1
        else:
            self._dwell_steps = 0
        info["dwell_steps"] = self._dwell_steps

        # Possession (PWS cycle 3): gates face_ball / face_goal, and emits the ball_lost and
        # direction_change events.
        info.update(self._possession.update(
            state1, kicked=bool(info["kicked"]), goal_scored=bool(info["goal_scored"]),
            ball_out_raw=bool(raw_ball_out), lack_of_progress=bool(info.get("lack_of_progress", False))))

        # Look-ahead "inevitable goal": on a kick (that didn't already score this step), roll the
        # ball forward; if it scores, award goal-level credit now and end the episode early.
        predicted_goal = False
        if info["kicked"] and not info["goal_scored"] and self._reward_cfg.uses_predicted_goal:
            scored, _, _ = predict_goal_by_rollout(
                state1.ball_pos, state1.ball_vel, attack_sign=1,
                horizon_steps=int(self._reward_cfg.predicted_goal_horizon_steps),
            )
            predicted_goal = scored
        info["predicted_goal"] = predicted_goal
        info["max_steps"] = self._stage_cfg.max_episode_steps

        reward_terms = compute_rewards(state0, state1, self._reward_cfg, info,
                                       action=action, prev_action=self._prev_action)
        reward = self._filter_reward(reward_terms)
        self._prev_action = action.copy()

        terminated = bool(info["goal_scored"] or info["robot_fully_out"]
                          or (predicted_goal and self._terminate_on_predicted_goal))
        self._step_count += 1
        truncated = self._step_count >= self._stage_cfg.max_episode_steps

        if self._viz_callback is not None:
            self._viz_callback(state1, reward_terms)

        obs = self._get_obs(state1)
        info["reward_terms"] = reward_terms.as_dict()
        return obs, float(reward), terminated, truncated, info

    def render(self):
        pass

    def close(self):
        pass

    def _get_obs(self, state=None) -> np.ndarray:
        if state is None:
            state = self._physics._make_state()
        add_noise = self._rand_cfg.enabled
        kick_ready = 1.0 if self._physics._kick_cooldown == 0 else 0.0
        obs = build_observation(
            state,
            add_noise=add_noise,
            rng=self._rng,
            heading_drift=self._heading_drift,
            kick_ready=kick_ready,
        )
        return np.clip(obs, OBS_LOW, OBS_HIGH)

    def _filter_reward(self, terms: RewardTerms) -> float:
        active = set(self._stage_cfg.legacy_active_reward_terms
                     if self._reward_cfg.profile == "legacy"
                     else self._stage_cfg.active_reward_terms)
        if not active:
            return terms.total
        d = terms.as_dict()
        return sum(d.get(k, 0.0) for k in active)

    def _place_entities(self) -> None:
        """Position the robot + ball for the episode per the stage's ``spawn_mode``.

        ``default`` keeps the physics-reset robot pose and drops the ball near it. ``shoot`` and
        ``kick_blend`` override both so the robot must aim at the goal from off-centre positions
        (the fix for "drives forward and shoots" — see PUSH/AIM_AND_KICK in curriculum.py).
        """
        mode = getattr(self._stage_cfg, "spawn_mode", "default")
        if mode == "default":
            self._spawn_ball()
            return

        rng = self._rng
        margin = 0.1
        ymax = field.HALF_H - margin            # ~0.51 m lateral half-extent for spawns

        if mode == "shoot":
            # Ball on the centre line (small x jitter), spread across the field width.
            ball = np.array([rng.uniform(-0.1, 0.1), rng.uniform(-ymax, ymax)])
            # Robot anywhere on its own (-x) half, at least 0.25 m behind the ball, random heading.
            robot = np.array([rng.uniform(-(field.HALF_W - margin), ball[0] - 0.25),
                              rng.uniform(-ymax, ymax)])
            heading = rng.uniform(-np.pi, np.pi)
        elif mode == "kick_blend":
            if rng.random() < 0.33:
                # Tight-corner / dead-angle finish: the ball deep in the attacking third, hard against
                # a side wall and PAST the goal mouth laterally — the exact "stuck in the corner"
                # spot. The robot starts right behind it (as if it dribbled it there), so it must learn
                # to pull the ball back to a shootable angle or thread a near-post shot, instead of
                # camping. predicted_goal credits whichever works (incl. a bank off the side wall).
                side = 1.0 if rng.random() < 0.5 else -1.0
                ball = np.array([rng.uniform(0.45, 0.78), side * rng.uniform(0.30, 0.50)])
                to_goal = field.OPP_GOAL - ball
                gdir = to_goal / max(float(np.linalg.norm(to_goal)), 1e-6)
                robot = ball - rng.uniform(0.15, 0.30) * gdir     # behind the ball (toward the corner)
                heading = float(np.arctan2(gdir[1], gdir[0])) + rng.uniform(-0.6, 0.6)
            else:
                # Ball scattered across the centre/attacking region.
                ball = np.array([rng.uniform(-0.1, 0.5), rng.uniform(-0.45, 0.45)])
                to_goal = field.OPP_GOAL - ball
                base = np.arctan2(-to_goal[1], -to_goal[0])       # direction ball → away-from-goal
                ang = base + rng.uniform(-np.deg2rad(50), np.deg2rad(50))
                d = rng.uniform(0.16, 0.7)                        # close aim shot ↔ mid-range strike
                robot = ball + d * np.array([np.cos(ang), np.sin(ang)])
                heading = rng.uniform(-np.pi, np.pi)
        else:
            self._spawn_ball()
            return

        robot = np.clip(
            robot,
            [-(field.ARENA_HALF_X - field.ROBOT_RADIUS), -(field.ARENA_HALF_Y - field.ROBOT_RADIUS)],
            [field.ARENA_HALF_X - field.ROBOT_RADIUS, field.ARENA_HALF_Y - field.ROBOT_RADIUS],
        )
        ball = np.clip(ball, [-(field.HALF_W - margin), -ymax], [field.HALF_W - margin, ymax])
        self._physics._robot_pos = robot.astype(float)
        self._physics._robot_heading = float(heading)
        self._physics._ball_pos = ball.astype(float)
        self._physics._ball_vel = np.zeros(2)

    def _spawn_ball(self) -> None:
        angle = self._rng.uniform(-np.pi, np.pi)
        r = self._rng.uniform(0.15, self._stage_cfg.ball_spawn_radius)
        robot_pos = self._physics._robot_pos
        self._physics._ball_pos = robot_pos + r * np.array([np.cos(angle), np.sin(angle)])
        margin = 0.1
        self._physics._ball_pos = np.clip(
            self._physics._ball_pos,
            [-(field.HALF_W - margin), -(field.HALF_H - margin)],
            [field.HALF_W - margin, field.HALF_H - margin],
        )
        self._physics._ball_vel = np.zeros(2)
