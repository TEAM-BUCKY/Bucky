from __future__ import annotations

from collections import deque

import gymnasium as gym
import numpy as np
from gymnasium import spaces

from bucky.curriculum import Stage, StageConfig, get_stage_config
from bucky.physics.python_backend import TwoRobotPhysics, predict_goal_by_rollout
from bucky.play_events import PlayEventTracker
from bucky.possession import PossessionTracker
from bucky.randomization import DomainRandomConfig, EpisodeRandomization, sample_episode_randomization
from bucky.game.field import ball_out_of_play, HALF_W, HALF_H, OPP_GOAL
from bucky.game.referee import Referee
from bucky.rewards import ALIGN_RADIUS, RewardConfig, RewardTerms, compute_rewards
from bucky.selfplay import (
    SELF_PLAY_OBS_DIM, build_robot_obs, load_numpy_opponent, predict_opponent_action,
)


OPP_TEMPERATURE = 0.8
SELF_PLAY_SPAWN_JITTER = 0.25
EARLY_TERMINATE_ON_PREDICTED_GOAL = False

OBS_LOW = np.full(SELF_PLAY_OBS_DIM, -3.0, dtype=np.float32)
OBS_HIGH = np.full(SELF_PLAY_OBS_DIM, 3.0, dtype=np.float32)


class BuckySelfPlayEnv(gym.Env):
    """1v1 self-play environment: learner (A) vs a frozen-snapshot opponent (B)."""

    metadata = {"render_modes": ["none"], "render_fps": 50}

    def __init__(
        self,
        stage: Stage | str = Stage.SELF_PLAY_1V1,
        domain_rand: bool = True,
        reward_config: RewardConfig | None = None,
        opponent_path: str | None = None,
    ) -> None:
        super().__init__()
        self._stage_cfg: StageConfig = get_stage_config(stage)
        self._rand_cfg = DomainRandomConfig(enabled=domain_rand)
        self._reward_cfg = reward_config or RewardConfig()

        self.observation_space = spaces.Box(OBS_LOW, OBS_HIGH, dtype=np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, shape=(4,), dtype=np.float32)

        self._phys = TwoRobotPhysics()
        self._ref = Referee(match_mode=False)
        self._rng = np.random.default_rng()
        self._ep_rand: EpisodeRandomization = EpisodeRandomization()
        self._action_buffer: deque[np.ndarray] = deque()
        self._prev_action = np.zeros(4, dtype=np.float32)
        self._events = PlayEventTracker()
        self._step_count = 0
        self._heading_drift = 0.0
        self._opponent = None
        self._opponent_pool: list = []
        self._last_terms = RewardTerms()
        self._last_reward_info: dict = {}
        self._dwell_steps = 0
        self._possession = PossessionTracker()
        self._predicted_goal_guard = 0
        if opponent_path:
            self.set_opponent(opponent_path)

    def set_opponent(self, path: str | None) -> None:
        """Load (or clear) a single frozen opponent."""
        self.set_opponent_pool([path] if path else [])

    def set_opponent_pool(self, paths) -> None:
        """Load a rolling pool of frozen opponents; each episode samples one (fictitious self-play)."""
        pool = []
        for p in paths or []:
            if not p:
                continue
            try:
                pool.append(load_numpy_opponent(p))
            except Exception:  # noqa: BLE001
                pass
        self._opponent_pool = pool
        self._opponent = pool[0] if pool else None

    def reset(self, *, seed: int | None = None, options: dict | None = None):
        super().reset(seed=seed)
        if seed is not None:
            self._rng = np.random.default_rng(seed)
        if self._opponent_pool:
            self._opponent = self._opponent_pool[self._rng.integers(len(self._opponent_pool))]
        self._phys.reset(seed=seed, spawn_jitter=SELF_PLAY_SPAWN_JITTER)
        self._ref = Referee(match_mode=False,
                            first_kickoff="a" if self._rng.random() < 0.5 else "b")
        self._ref.reset(self._phys)
        self._ep_rand = sample_episode_randomization(self._rand_cfg, self._rng)
        self._action_buffer.clear()
        self._prev_action = np.zeros(4, dtype=np.float32)
        self._events.reset()
        self._step_count = 0
        self._heading_drift = 0.0
        self._dwell_steps = 0
        self._possession.reset()
        self._predicted_goal_guard = 0
        if self._stage_cfg.static_opponent:
            self._opponent = None
            self._place_obstacle_drill()
        return self._get_obs(), {}

    def _place_obstacle_drill(self) -> None:
        rng = self._rng
        ball = np.array([float(rng.uniform(0.0, 0.35)), float(rng.uniform(-0.40, 0.40))])
        to_goal = OPP_GOAL - ball
        gdir = to_goal / max(float(np.linalg.norm(to_goal)), 1e-6)
        a_pos = ball - 0.16 * gdir
        a_heading = float(np.arctan2(gdir[1], gdir[0]))
        t = float(rng.uniform(0.55, 0.72))
        b_pos = ball + t * to_goal
        perp = np.array([-gdir[1], gdir[0]])
        b_pos = b_pos + float(rng.uniform(-0.22, 0.22)) * perp
        b_pos[0] = float(np.clip(b_pos[0], 0.2, HALF_W - 0.12))
        b_pos[1] = float(np.clip(b_pos[1], -HALF_H + 0.12, HALF_H - 0.12))
        self._phys.place_ball(ball, vel=(0.0, 0.0))
        self._phys.place_robot("a", a_pos, heading=a_heading)
        self._phys.place_robot("b", b_pos, heading=float(np.pi))

    def step(self, action: np.ndarray):
        action = np.clip(action, -1.0, 1.0).astype(np.float32)

        self._action_buffer.append(action.copy())
        latency = self._ep_rand.action_latency_steps
        delayed = self._action_buffer[0] if len(self._action_buffer) > latency else action
        if len(self._action_buffer) > latency + 1:
            self._action_buffer.popleft()

        sat = self._ep_rand.motor_saturation
        act_a = (delayed[0] * sat, delayed[1] * sat, delayed[2], delayed[3])
        act_b = self._opponent_action()

        state0 = self._phys.state_a()
        info = self._phys.step(act_a, act_b)
        state1 = self._phys.state_a()
        state_b1 = self._phys.state_b()

        decision = self._ref.update(self._phys, info)

        self._heading_drift += self._ep_rand.heading_drift_rate

        a_removed = decision.status["a"]["removed"]
        reward_info = {
            "goal_scored": decision.goal_a,
            "goal_against": decision.goal_b,
            "out_of_bounds": any(e.startswith("out_of_bounds_a") for e in decision.events),
            "lack_of_progress": "lack_of_progress" in decision.events,
            "defective": any(e.startswith("defective_a") for e in decision.events),
            "ball_out": decision.ball_relocated,
            "ball_out_raw": ball_out_of_play(state1.ball_pos),
            "kicked": bool(info.get("kicked_a", False)),
        }
        info["ball_oob_relocated"] = "out_of_reach" in decision.events
        reward_info.update(self._events.update(state1, state_b1, info))

        d_ball_a = float(np.linalg.norm(state1.ball_pos - state1.robot_pos))
        heading_a = np.array([np.cos(state1.robot_heading), np.sin(state1.robot_heading)])
        facing_a = float(np.dot(heading_a, state1.ball_pos - state1.robot_pos)) > 0
        if d_ball_a < ALIGN_RADIUS and facing_a:
            self._dwell_steps += 1
        else:
            self._dwell_steps = 0
        reward_info["dwell_steps"] = self._dwell_steps

        reward_info.update(self._possession.update(
            state1, kicked=bool(reward_info["kicked"]), goal_scored=bool(decision.goal_a),
            ball_out_raw=bool(reward_info["ball_out_raw"]),
            lack_of_progress=bool(reward_info["lack_of_progress"]), opp_state=state_b1))

        predicted_goal = False
        if reward_info.get("kicked") and not decision.goal_a and self._reward_cfg.uses_predicted_goal:
            scored, _, intercepted = predict_goal_by_rollout(
                state1.ball_pos, state1.ball_vel, attack_sign=1,
                horizon_steps=int(self._reward_cfg.predicted_goal_horizon_steps),
                opponent_pos=state_b1.robot_pos,
            )
            predicted_goal = scored and not intercepted
        reward_info["predicted_goal"] = predicted_goal

        if predicted_goal:
            self._predicted_goal_guard = int(self._reward_cfg.predicted_goal_horizon_steps)
        elif self._predicted_goal_guard > 0:
            self._predicted_goal_guard -= 1
        if self._predicted_goal_guard > 0 and decision.goal_a:
            reward_info["goal_scored"] = False
            reward_info["kicked_goal"] = False
            self._predicted_goal_guard = 0
        reward_info["max_steps"] = self._stage_cfg.max_episode_steps

        reward_terms = compute_rewards(state0, state1, self._reward_cfg, reward_info,
                                       action=action, prev_action=self._prev_action)
        self._last_terms = reward_terms
        self._last_reward_info = reward_info
        reward = self._filter_reward(reward_terms)
        self._prev_action = action.copy()

        terminated = bool(a_removed)
        if EARLY_TERMINATE_ON_PREDICTED_GOAL and predicted_goal:
            terminated = True
        if self._stage_cfg.static_opponent and (decision.goal_a or predicted_goal):
            terminated = True
        self._step_count += 1
        truncated = self._step_count >= self._stage_cfg.max_episode_steps

        obs = self._get_obs()
        info["goal_a"] = decision.goal_a
        info["goal_b"] = decision.goal_b
        info["referee_events"] = decision.events
        info["reward_terms"] = reward_terms.as_dict()
        return obs, float(reward), terminated, truncated, info

    def render(self):
        pass

    def close(self):
        pass

    @property
    def physics(self) -> TwoRobotPhysics:
        return self._phys

    @property
    def last_terms(self) -> RewardTerms:
        return self._last_terms

    @property
    def last_reward_info(self) -> dict:
        """The signal dict the reward function saw this step (flags + play-events)."""
        return self._last_reward_info

    def _opponent_action(self):
        if self._opponent is None:
            return (0.0, 0.0, 0.0, 0.0)
        kick_ready = 1.0 if self._phys._b_kick_cooldown == 0 else 0.0
        return predict_opponent_action(
            self._opponent, self._phys.state_b(), self._phys.state_a().robot_pos,
            add_noise=self._rand_cfg.enabled, rng=self._rng, kick_ready=kick_ready,
            deterministic=False, temperature=OPP_TEMPERATURE,
        )

    def _get_obs(self) -> np.ndarray:
        state_a = self._phys.state_a()
        opp_pos = self._phys.state_b().robot_pos
        kick_ready = 1.0 if self._phys._a_kick_cooldown == 0 else 0.0
        obs = build_robot_obs(
            state_a, opponent_pos=opp_pos,
            add_noise=self._rand_cfg.enabled, rng=self._rng,
            heading_drift=self._heading_drift, kick_ready=kick_ready,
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
