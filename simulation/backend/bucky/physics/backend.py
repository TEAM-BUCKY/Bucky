from __future__ import annotations
from abc import ABC, abstractmethod
from dataclasses import dataclass
import numpy as np


@dataclass
class PhysicsState:
    robot_pos: np.ndarray
    robot_vel: np.ndarray
    robot_heading: float
    robot_omega: float
    ball_pos: np.ndarray
    ball_vel: np.ndarray


class PhysicsBackend(ABC):
    """2D physics environment interface."""

    @abstractmethod
    def reset(self, seed: int | None = None) -> PhysicsState: ...

    @abstractmethod
    def step(self, vx_body: float, vy_body: float, omega: float) -> tuple[PhysicsState, dict]:
        """Apply body-frame velocity command for one timestep (0.02 s)."""
        ...

    @property
    @abstractmethod
    def dt(self) -> float: ...
