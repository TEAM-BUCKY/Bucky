from __future__ import annotations

import numpy as np

from bucky.game.field import (
    ARENA_HALF_X,
    ARENA_HALF_Y,
    BALL_RADIUS,
    COLLISION_DIST,
    FIELD_H,
    FIELD_W,
    GOAL_HALF_WIDTH,
    GOAL_WIDTH,
    HALF_W,
    PENALTY_DEPTH,
    ROBOT_RADIUS,
    ball_out_of_play,
    is_goal,
)
from bucky.physics.backend import PhysicsBackend, PhysicsState

MAX_LINEAR = 5.236
MAX_OMEGA = 58.18
DT = 0.02
MOTOR_TAU = 0.05
BALL_DAMPING = 0.3
BALL_RESTITUTION = 0.7

KICK_MAX_SPEED = 3.55
KICK_RANGE = 0.16
KICK_FRONT_COS = 0.906
KICK_COOLDOWN_STEPS = 50
KICK_DEADZONE = 0.05


def apply_kick(ball_pos, ball_vel, r_pos, r_heading, kick_cmd, cooldown):
    """Apply a kicker impulse to the ball along the robot heading, subject to gating."""
    if cooldown > 0:
        return ball_vel, cooldown - 1, False, 0.0
    force = float(np.clip(kick_cmd, 0.0, 1.0))
    if force < KICK_DEADZONE:
        return ball_vel, 0, False, 0.0
    delta = ball_pos - r_pos
    dist = float(np.linalg.norm(delta))
    if dist > KICK_RANGE or dist < 1e-6:
        return ball_vel, 0, False, 0.0
    heading_vec = np.array([np.cos(r_heading), np.sin(r_heading)])
    if float(np.dot(heading_vec, delta / dist)) < KICK_FRONT_COS:
        return ball_vel, 0, False, 0.0
    kick_speed = force * KICK_MAX_SPEED
    return ball_vel + heading_vec * kick_speed, KICK_COOLDOWN_STEPS, True, kick_speed


def _crosses_goal(prev_x: float, prev_y: float, x: float, y: float, sign: int) -> bool:
    line = sign * (FIELD_W / 2)
    if sign > 0:
        if not (prev_x <= line < x):
            return False
    else:
        if not (prev_x >= line > x):
            return False
    t = (line - prev_x) / (x - prev_x)
    y_cross = prev_y + t * (y - prev_y)
    return abs(y_cross) < GOAL_WIDTH / 2


def _goal_scored(prev_x: float, prev_y: float, x: float, y: float, sign: int) -> bool:
    plus_x, minus_x = is_goal((x, y))
    occupied = plus_x if sign > 0 else minus_x
    return bool(occupied) or _crosses_goal(prev_x, prev_y, x, y, sign)


_GOAL_SIDE_WALLS = tuple(
    (np.array([s * HALF_W, sy * GOAL_HALF_WIDTH]),
     np.array([s * ARENA_HALF_X, sy * GOAL_HALF_WIDTH]))
    for s in (1.0, -1.0)
    for sy in (1.0, -1.0)
)


def _circle_segment_pushout(pos, a, b, radius):
    ab = b - a
    denom = float(np.dot(ab, ab))
    t = 0.0 if denom < 1e-12 else float(np.clip(np.dot(pos - a, ab) / denom, 0.0, 1.0))
    closest = a + t * ab
    d = pos - closest
    dist = float(np.linalg.norm(d))
    if 1e-9 < dist < radius:
        return closest + d * (radius / dist)
    return pos


_GOAL_WALL_SAFE_X = min(abs(float(a[0])) for a, _ in _GOAL_SIDE_WALLS) - ROBOT_RADIUS - 1e-6


def _resolve_robot_goal(pos):
    if abs(pos[0]) < _GOAL_WALL_SAFE_X:
        return pos
    out = pos
    for a, b in _GOAL_SIDE_WALLS:
        out = _circle_segment_pushout(out, a, b, ROBOT_RADIUS)
    return out


def _bounce_ball_goal_walls(ball_pos, ball_vel, prev_x: float, prev_y: float):
    bounced = False
    for a, b in _GOAL_SIDE_WALLS:
        wall_y = float(a[1])
        x_lo, x_hi = sorted((float(a[0]), float(b[0])))
        if not (x_lo - BALL_RADIUS <= ball_pos[0] <= x_hi + BALL_RADIUS):
            continue
        crossed = (prev_y - wall_y) * (ball_pos[1] - wall_y) < 0.0
        near = abs(ball_pos[1] - wall_y) < BALL_RADIUS
        if not (crossed or near):
            continue
        sgn = 1.0 if prev_y >= wall_y else -1.0
        ball_pos[1] = wall_y + sgn * BALL_RADIUS
        if ball_vel[1] * sgn < 0.0:
            ball_vel[1] = -ball_vel[1] * BALL_RESTITUTION
        bounced = True
    return ball_pos, ball_vel, bounced


def _resolve_ball_walls_pure(ball_pos, ball_vel, prev_x: float, prev_y: float):
    ball_pos = np.array(ball_pos, dtype=float)
    ball_vel = np.array(ball_vel, dtype=float)
    bounced = False
    hx, hy = ARENA_HALF_X - BALL_RADIUS, ARENA_HALF_Y - BALL_RADIUS
    if ball_pos[0] < -hx:
        ball_pos[0] = -hx
        ball_vel[0] = abs(ball_vel[0]) * BALL_RESTITUTION
        bounced = True
    elif ball_pos[0] > hx:
        ball_pos[0] = hx
        ball_vel[0] = -abs(ball_vel[0]) * BALL_RESTITUTION
        bounced = True
    if abs(ball_pos[1]) > hy:
        ball_vel[1] *= -BALL_RESTITUTION
        ball_pos[1] = np.sign(ball_pos[1]) * hy
        bounced = True
    ball_pos, ball_vel, hit = _bounce_ball_goal_walls(ball_pos, ball_vel, prev_x, prev_y)
    bounced = bounced or hit
    return ball_pos, ball_vel, bounced


def predict_goal_by_rollout(ball_pos, ball_vel, attack_sign: int = 1, dt: float = DT,
                            horizon_steps: int = 75, opponent_pos=None,
                            speed_floor: float = 0.2):
    """Roll a *ball-only* copy forward to decide whether the current shot will score."""
    pos = np.array(ball_pos, dtype=float)
    vel = np.array(ball_vel, dtype=float)
    opp = None if opponent_pos is None else np.asarray(opponent_pos, dtype=float)
    intercepted = False
    for i in range(1, int(horizon_steps) + 1):
        prev_x, prev_y = float(pos[0]), float(pos[1])
        vel = vel * (1.0 - BALL_DAMPING * dt)
        pos = pos + vel * dt
        pos, vel, _ = _resolve_ball_walls_pure(pos, vel, prev_x, prev_y)
        if opp is not None and float(np.linalg.norm(pos - opp)) < COLLISION_DIST:
            intercepted = True
        if _goal_scored(prev_x, prev_y, float(pos[0]), float(pos[1]), attack_sign):
            return True, i, intercepted
        if ball_out_of_play(pos):
            return False, i, intercepted
        if float(np.linalg.norm(vel)) < speed_floor:
            return False, i, intercepted
    return False, int(horizon_steps), intercepted


def omni_kinematics(vx: float, vy: float, omega: float) -> np.ndarray:
    """Convert body-frame velocity to 3-wheel speeds."""
    r_wheel = 0.04
    d = 0.09
    angles = np.array([0.0, 2 * np.pi / 3, 4 * np.pi / 3])
    wheel_vels = np.array([
        -np.sin(a) * vx + np.cos(a) * vy + d * omega
        for a in angles
    ])
    return wheel_vels / r_wheel


class PyPhysics(PhysicsBackend):
    """Simple 2D omni-drive + ball physics."""

    def __init__(self, dt: float = DT) -> None:
        self._dt = dt
        self._rng = np.random.default_rng()
        self._robot_pos = np.zeros(2)
        self._robot_vel = np.zeros(2)
        self._robot_heading = 0.0
        self._robot_omega = 0.0
        self._robot_vel_cmd = np.zeros(2)
        self._omega_cmd = 0.0
        self._ball_pos = np.zeros(2)
        self._ball_vel = np.zeros(2)
        self._kick_cooldown = 0

    @property
    def dt(self) -> float:
        return self._dt

    def reset(self, seed: int | None = None) -> PhysicsState:
        if seed is not None:
            self._rng = np.random.default_rng(seed)
        self._robot_pos = np.array([0.3, 0.0]) + self._rng.uniform(-0.1, 0.1, 2)
        self._robot_vel = np.zeros(2)
        self._robot_heading = self._rng.uniform(-np.pi, np.pi)
        self._robot_omega = 0.0
        self._robot_vel_cmd = np.zeros(2)
        self._omega_cmd = 0.0
        self._ball_pos = self._rng.uniform(-0.1, 0.1, 2)
        self._ball_vel = np.zeros(2)
        self._kick_cooldown = 0
        return self._make_state()

    def step(self, vx_body: float, vy_body: float, omega: float,
             kick: float = 0.0) -> tuple[PhysicsState, dict]:
        prev_bx = float(self._ball_pos[0])
        prev_by = float(self._ball_pos[1])
        mag = np.sqrt(vx_body**2 + vy_body**2)
        if mag > 1.0:
            vx_body /= mag
            vy_body /= mag
        omega = float(np.clip(omega, -1.0, 1.0)) * MAX_OMEGA

        c, s = np.cos(self._robot_heading), np.sin(self._robot_heading)
        R = np.array([[c, -s], [s, c]])
        vel_world = R @ np.array([vx_body, vy_body]) * MAX_LINEAR

        alpha = self._dt / (MOTOR_TAU + self._dt)
        self._robot_vel_cmd += alpha * (vel_world - self._robot_vel_cmd)
        self._omega_cmd += alpha * (omega - self._omega_cmd)

        self._robot_pos += self._robot_vel_cmd * self._dt
        self._robot_heading += self._omega_cmd * self._dt
        self._robot_heading = (self._robot_heading + np.pi) % (2 * np.pi) - np.pi
        self._robot_vel = self._robot_vel_cmd.copy()
        self._robot_omega = self._omega_cmd

        self._ball_vel *= (1.0 - BALL_DAMPING * self._dt)
        self._ball_pos += self._ball_vel * self._dt

        self._ball_vel, self._kick_cooldown, kicked, kick_speed = apply_kick(
            self._ball_pos, self._ball_vel, self._robot_pos, self._robot_heading,
            kick, self._kick_cooldown,
        )

        self._resolve_robot_ball_collision()
        bounced = self._resolve_ball_walls(prev_bx, prev_by)

        self._robot_pos = np.clip(
            self._robot_pos,
            [-ARENA_HALF_X + ROBOT_RADIUS, -ARENA_HALF_Y + ROBOT_RADIUS],
            [ARENA_HALF_X - ROBOT_RADIUS, ARENA_HALF_Y - ROBOT_RADIUS],
        )
        self._robot_pos = _resolve_robot_goal(self._robot_pos)

        goal = self._check_goal(prev_bx, prev_by)
        info = {
            "goal_scored": goal,
            "ball_out": self._check_ball_out(goal),
            "robot_fully_out": self._check_robot_fully_out(),
            "kicked": kicked,
            "kick_speed": kick_speed,
            "ball_wall_bounce": bounced,
        }
        return self._make_state(), info

    def _make_state(self) -> PhysicsState:
        return PhysicsState(
            robot_pos=self._robot_pos.copy(),
            robot_vel=self._robot_vel.copy(),
            robot_heading=self._robot_heading,
            robot_omega=self._robot_omega,
            ball_pos=self._ball_pos.copy(),
            ball_vel=self._ball_vel.copy(),
        )

    def _resolve_robot_ball_collision(self) -> None:
        delta = self._ball_pos - self._robot_pos
        dist = np.linalg.norm(delta)
        if dist < COLLISION_DIST and dist > 1e-6:
            normal = delta / dist
            overlap = COLLISION_DIST - dist
            self._ball_pos += normal * overlap
            rel_vel = self._ball_vel - self._robot_vel
            impulse = np.dot(rel_vel, normal)
            if impulse < 0:
                self._ball_vel -= (1 + BALL_RESTITUTION) * impulse * normal

    def _resolve_ball_walls(self, prev_x: float, prev_y: float) -> bool:
        self._ball_pos, self._ball_vel, bounced = _resolve_ball_walls_pure(
            self._ball_pos, self._ball_vel, prev_x, prev_y
        )
        return bounced

    def _check_goal(self, prev_x: float, prev_y: float) -> bool:
        bx, by = float(self._ball_pos[0]), float(self._ball_pos[1])
        return (_goal_scored(prev_x, prev_y, bx, by, 1) or
                _goal_scored(prev_x, prev_y, bx, by, -1))

    def _check_ball_out(self, goal: bool) -> bool:
        past_line = (abs(self._ball_pos[0]) > FIELD_W / 2 or
                     abs(self._ball_pos[1]) > FIELD_H / 2)
        return past_line and not goal

    def _check_robot_fully_out(self) -> bool:
        return (abs(self._robot_pos[0]) > FIELD_W / 2 + ROBOT_RADIUS or
                abs(self._robot_pos[1]) > FIELD_H / 2 + ROBOT_RADIUS)


ROBOT_COLLISION_DIST = 2 * ROBOT_RADIUS
KICKOFF_BEHIND = 0.14
DEFEND_X = HALF_W - PENALTY_DEPTH / 2
_OFF_FIELD = np.array([0.0, -ARENA_HALF_Y * 2.0])


class TwoRobotPhysics:
    """1v1 omni-drive physics: two robots (A, B) + one shared ball."""

    def __init__(self, dt: float = DT) -> None:
        self._dt = dt
        self._rng = np.random.default_rng()
        self._a_pos = np.zeros(2)
        self._a_vel = np.zeros(2)
        self._a_heading = 0.0
        self._a_omega = 0.0
        self._b_pos = np.zeros(2)
        self._b_vel = np.zeros(2)
        self._b_heading = float(np.pi)
        self._b_omega = 0.0
        self._ball_pos = np.zeros(2)
        self._ball_vel = np.zeros(2)
        self._a_kick_cooldown = 0
        self._b_kick_cooldown = 0
        self._a_removed = False
        self._b_removed = False

    @property
    def dt(self) -> float:
        return self._dt

    def place_ball(self, pos, vel=(0.0, 0.0)) -> None:
        self._ball_pos = np.asarray(pos, dtype=float).copy()
        self._ball_vel = np.asarray(vel, dtype=float).copy()

    def place_robot(self, which: str, pos, heading: float | None = None) -> None:
        pos = np.asarray(pos, dtype=float).copy()
        if which == "a":
            self._a_pos = pos
            self._a_vel = np.zeros(2)
            self._a_omega = 0.0
            if heading is not None:
                self._a_heading = float(heading)
        else:
            self._b_pos = pos
            self._b_vel = np.zeros(2)
            self._b_omega = 0.0
            if heading is not None:
                self._b_heading = float(heading)

    def set_removed(self, which: str, removed: bool) -> None:
        """Remove/restore a robot."""
        if which == "a":
            self._a_removed = removed
            if removed:
                self.place_robot("a", _OFF_FIELD)
        else:
            self._b_removed = removed
            if removed:
                self.place_robot("b", _OFF_FIELD)

    def is_removed(self, which: str) -> bool:
        return self._a_removed if which == "a" else self._b_removed

    def reset(self, seed: int | None = None, kickoff: str | None = None,
              spawn_jitter: float = 0.05) -> None:
        """Kick-off reset."""
        if seed is not None:
            self._rng = np.random.default_rng(seed)
        if kickoff not in ("a", "b"):
            kickoff = "a" if self._rng.random() < 0.5 else "b"

        lon = 0.05
        lat = max(0.0, float(spawn_jitter))

        def _jit() -> np.ndarray:
            return np.array([self._rng.uniform(-lon, lon), self._rng.uniform(-lat, lat)])

        ball = _jit()
        a_noise = _jit()
        b_noise = _jit()
        if kickoff == "a":
            self._a_pos = ball + np.array([-KICKOFF_BEHIND, 0.0]) + a_noise
            self._b_pos = np.array([DEFEND_X, 0.0]) + b_noise
        else:
            self._b_pos = ball + np.array([KICKOFF_BEHIND, 0.0]) + b_noise
            self._a_pos = np.array([-DEFEND_X, 0.0]) + a_noise

        self._a_vel = np.zeros(2)
        self._a_heading = 0.0 + self._rng.uniform(-0.2, 0.2)
        self._a_omega = 0.0
        self._b_vel = np.zeros(2)
        self._b_heading = float(np.pi) + self._rng.uniform(-0.2, 0.2)
        self._b_omega = 0.0
        self._ball_pos = ball
        self._ball_vel = np.zeros(2)
        self._a_kick_cooldown = 0
        self._b_kick_cooldown = 0
        self._a_removed = False
        self._b_removed = False

    def step(self, action_a, action_b) -> dict:
        prev_bx = float(self._ball_pos[0])
        prev_by = float(self._ball_pos[1])
        if not self._a_removed:
            self._a_pos, self._a_vel, self._a_heading, self._a_omega = self._drive(
                self._a_pos, self._a_vel, self._a_heading, self._a_omega, action_a
            )
        if not self._b_removed:
            self._b_pos, self._b_vel, self._b_heading, self._b_omega = self._drive(
                self._b_pos, self._b_vel, self._b_heading, self._b_omega, action_b
            )

        self._ball_vel = self._ball_vel * (1.0 - BALL_DAMPING * self._dt)
        self._ball_pos = self._ball_pos + self._ball_vel * self._dt

        kick_a = float(action_a[3]) if len(action_a) > 3 else 0.0
        kick_b = float(action_b[3]) if len(action_b) > 3 else 0.0
        kicked_a = kicked_b = False
        kick_speed_a = kick_speed_b = 0.0

        if not self._a_removed:
            self._ball_vel, self._a_kick_cooldown, kicked_a, kick_speed_a = apply_kick(
                self._ball_pos, self._ball_vel, self._a_pos, self._a_heading,
                kick_a, self._a_kick_cooldown,
            )
        if not self._b_removed:
            self._ball_vel, self._b_kick_cooldown, kicked_b, kick_speed_b = apply_kick(
                self._ball_pos, self._ball_vel, self._b_pos, self._b_heading,
                kick_b, self._b_kick_cooldown,
            )
        if not self._a_removed:
            self._resolve_robot_ball(self._a_pos, self._a_vel)
        if not self._b_removed:
            self._resolve_robot_ball(self._b_pos, self._b_vel)
        if not (self._a_removed or self._b_removed):
            self._resolve_robot_robot()
        bounced = self._resolve_ball_walls(prev_bx, prev_by)

        if not self._a_removed:
            self._a_pos = _resolve_robot_goal(self._clamp_robot(self._a_pos))
        if not self._b_removed:
            self._b_pos = _resolve_robot_goal(self._clamp_robot(self._b_pos))

        bx, by = float(self._ball_pos[0]), float(self._ball_pos[1])
        goal_a = _goal_scored(prev_bx, prev_by, bx, by, 1)
        goal_b = _goal_scored(prev_bx, prev_by, bx, by, -1)
        past_line = bool(abs(self._ball_pos[0]) > FIELD_W / 2 or abs(self._ball_pos[1]) > FIELD_H / 2)
        return {
            "goal_a": goal_a,
            "goal_b": goal_b,
            "ball_out": past_line and not (goal_a or goal_b),
            "kicked_a": kicked_a,
            "kicked_b": kicked_b,
            "kick_speed_a": kick_speed_a,
            "kick_speed_b": kick_speed_b,
            "ball_wall_bounce": bounced,
        }

    def state_a(self) -> PhysicsState:
        return PhysicsState(
            robot_pos=self._a_pos.copy(), robot_vel=self._a_vel.copy(),
            robot_heading=self._a_heading, robot_omega=self._a_omega,
            ball_pos=self._ball_pos.copy(), ball_vel=self._ball_vel.copy(),
        )

    def state_b(self) -> PhysicsState:
        return PhysicsState(
            robot_pos=self._b_pos.copy(), robot_vel=self._b_vel.copy(),
            robot_heading=self._b_heading, robot_omega=self._b_omega,
            ball_pos=self._ball_pos.copy(), ball_vel=self._ball_vel.copy(),
        )

    def _drive(self, pos, vel, heading, omega, action):
        vx_body, vy_body, omega_cmd = float(action[0]), float(action[1]), float(action[2])
        mag = np.sqrt(vx_body**2 + vy_body**2)
        if mag > 1.0:
            vx_body /= mag
            vy_body /= mag
        omega_cmd = float(np.clip(omega_cmd, -1.0, 1.0)) * MAX_OMEGA

        c, s = np.cos(heading), np.sin(heading)
        R = np.array([[c, -s], [s, c]])
        vel_world = R @ np.array([vx_body, vy_body]) * MAX_LINEAR

        alpha = self._dt / (MOTOR_TAU + self._dt)
        vel = vel + alpha * (vel_world - vel)
        omega = omega + alpha * (omega_cmd - omega)

        pos = pos + vel * self._dt
        heading = (heading + omega * self._dt + np.pi) % (2 * np.pi) - np.pi
        return pos, vel, heading, omega

    def _resolve_robot_ball(self, r_pos, r_vel) -> None:
        delta = self._ball_pos - r_pos
        dist = np.linalg.norm(delta)
        if 1e-6 < dist < COLLISION_DIST:
            normal = delta / dist
            self._ball_pos = self._ball_pos + normal * (COLLISION_DIST - dist)
            rel_vel = self._ball_vel - r_vel
            impulse = np.dot(rel_vel, normal)
            if impulse < 0:
                self._ball_vel = self._ball_vel - (1 + BALL_RESTITUTION) * impulse * normal

    def _resolve_robot_robot(self) -> None:
        delta = self._b_pos - self._a_pos
        dist = np.linalg.norm(delta)
        if 1e-6 < dist < ROBOT_COLLISION_DIST:
            normal = delta / dist
            overlap = ROBOT_COLLISION_DIST - dist
            self._a_pos = self._a_pos - normal * (overlap / 2)
            self._b_pos = self._b_pos + normal * (overlap / 2)
        elif dist <= 1e-6:
            self._a_pos = self._a_pos - np.array([ROBOT_RADIUS, 0.0])
            self._b_pos = self._b_pos + np.array([ROBOT_RADIUS, 0.0])

    @staticmethod
    def _clamp_robot(pos):
        return np.clip(
            pos,
            [-ARENA_HALF_X + ROBOT_RADIUS, -ARENA_HALF_Y + ROBOT_RADIUS],
            [ARENA_HALF_X - ROBOT_RADIUS, ARENA_HALF_Y - ROBOT_RADIUS],
        )

    _resolve_ball_walls = PyPhysics._resolve_ball_walls
