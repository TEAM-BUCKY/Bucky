from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from bucky.physics.python_backend import MAX_LINEAR, MAX_OMEGA

SIN60 = math.sqrt(3.0) / 2.0
WHEEL_DIRS = np.array([[0.5, -SIN60], [-1.0, 0.0], [0.5, SIN60]])
WHEEL_BASE_M = MAX_LINEAR / MAX_OMEGA
M = np.column_stack([WHEEL_DIRS, np.ones(3)])
M_INV = np.linalg.inv(M)

MIN_SPEED = 1300
MAX_SPEED = 3399
PWM_PERIOD = MAX_SPEED + 1


def wheel_speeds(heading_rad: float, scale: float, rotation: float) -> np.ndarray:
    """Python mirror of ``Motors::wheelSpeeds`` (percent, before clamping)."""
    d = np.array([math.sin(heading_rad), math.cos(heading_rad)])
    return WHEEL_DIRS @ d * scale + rotation


def wheel_rim_speeds(v_fw, omega_cw: float, wheel_base_m: float = WHEEL_BASE_M) -> np.ndarray:
    return M @ np.array([float(v_fw[0]), float(v_fw[1]), wheel_base_m * omega_cw])


def body_twist_from_wheels(rim, wheel_base_m: float = WHEEL_BASE_M) -> tuple[float, float, float]:
    vx, vy, r = M_INV @ np.asarray(rim, dtype=float)
    return float(vx), float(vy), float(r / wheel_base_m)


BOARD_MOTOR_POLARITY = (-1.0, 1.0, -1.0)


@dataclass(frozen=True)
class MotorModel:
    """H-bridge duty → rim speed (kinematic sense, see module doc)."""

    deadband_duty: float = MIN_SPEED / PWM_PERIOD
    max_rim_mps: float = MAX_LINEAR
    polarity: tuple[float, float, float] = BOARD_MOTOR_POLARITY

    def rim_speeds(self, duty) -> np.ndarray:
        """``duty`` is (3, 2): per motor (inA, inB) duty in 0..1."""
        duty = np.asarray(duty, dtype=float).reshape(3, 2)
        drive = duty[:, 0] - duty[:, 1]
        mag = np.clip((np.abs(drive) - self.deadband_duty) / (1.0 - self.deadband_duty), 0.0, 1.0)
        return np.sign(drive) * mag * self.max_rim_mps * np.asarray(self.polarity)

    def duty_for_percent(self, percent: float) -> float:
        """What the firmware writes for a wheel speed in percent (``Motors::setMotorSpeed``)."""
        if abs(percent) <= 0.05:
            return 0.0
        scale = (MAX_SPEED - MIN_SPEED) / 100.0
        return int(abs(percent) * scale + MIN_SPEED) / PWM_PERIOD


def twist_to_physics_action(vx_right: float, vy_front: float, omega_cw: float,
                            kick: float = 0.0) -> np.ndarray:
    return np.array([vy_front / MAX_LINEAR, -vx_right / MAX_LINEAR,
                     float(np.clip(-omega_cw / MAX_OMEGA, -1.0, 1.0)), kick])
