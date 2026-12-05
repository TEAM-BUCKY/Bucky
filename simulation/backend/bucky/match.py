from __future__ import annotations

import numpy as np

from bucky.physics.python_backend import TwoRobotPhysics
from bucky.game.referee import Referee
from bucky.selfplay import build_robot_obs, predict_opponent_action


class MatchEngine:
    def __init__(self, model_a, model_b, seed: int = 0, domain_rand: bool = False,
                 match_mode: bool = True, first_kickoff: str = "a",
                 control_source=None, mode: str | None = None) -> None:
        if mode == "casual":
            match_mode, casual = False, True
        elif mode == "match":
            match_mode, casual = True, False
        else:
            casual = False
        self._model_a = model_a
        self._model_b = model_b
        self._control_source = control_source
        self._dr = domain_rand
        self._rng = np.random.default_rng(seed)
        self._phys = TwoRobotPhysics()
        self._phys.reset(seed=seed)
        self._ref = Referee(match_mode=match_mode, first_kickoff=first_kickoff, casual=casual)
        self._ref.reset(self._phys)
        self._episode = 0
        self._step = 0

    @staticmethod
    def _normalize_control(control: dict) -> dict:
        if "a" in control or "b" in control:
            return control
        return {"b": {"action": control.get("action"),
                      "mode": control.get("red_mode", "human")}}

    def _manual_action(self, side: str):
        if self._control_source is None:
            return None
        control = self._normalize_control(self._control_source() or {})
        slot = control.get(side) or {}
        if slot.get("mode") != "human":
            return None
        action = slot.get("action") or (0.0, 0.0, 0.0, 0.0)
        return np.asarray(action, dtype=np.float32)

    def tick(self) -> dict:
        sa, sb = self._phys.state_a(), self._phys.state_b()
        a_ready = 1.0 if self._phys._a_kick_cooldown == 0 else 0.0
        b_ready = 1.0 if self._phys._b_kick_cooldown == 0 else 0.0
        obs_a = build_robot_obs(sa, opponent_pos=sb.robot_pos,
                                add_noise=self._dr, rng=self._rng, kick_ready=a_ready)
        act_a = self._manual_action("a")
        if act_a is None:
            act_a, _ = self._model_a.predict(obs_a, deterministic=True)
        act_b = self._manual_action("b")
        if act_b is None:
            act_b = predict_opponent_action(self._model_b, sb, sa.robot_pos,
                                            add_noise=self._dr, rng=self._rng, kick_ready=b_ready,
                                            deterministic=True)

        info = self._phys.step(act_a, act_b)
        decision = self._ref.update(self._phys, info)
        self._step += 1

        if decision.goal_a or decision.goal_b or "halftime" in decision.events:
            self._episode += 1
            self._step = 0

        sa, sb = self._phys.state_a(), self._phys.state_b()
        return {
            "type": "step",
            "mode": "play",
            "robot_pos": sa.robot_pos.tolist(),
            "robot_heading": float(sa.robot_heading),
            "robot2_pos": sb.robot_pos.tolist(),
            "robot2_heading": float(sb.robot_heading),
            "ball_pos": sa.ball_pos.tolist(),
            "kick_ready_a": a_ready,
            "kick_ready_b": b_ready,
            "kicked_a": bool(info.get("kicked_a", False)),
            "kicked_b": bool(info.get("kicked_b", False)),
            "score": dict(decision.score),
            "clock": round(decision.clock, 2),
            "half": decision.half,
            "match_over": decision.match_over,
            "status": decision.status,
            "events": decision.events,
            "obs": [float(x) for x in obs_a],
            "episode": self._episode,
            "step": self._step,
        }
