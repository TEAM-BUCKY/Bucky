from __future__ import annotations

import numpy as np

from bucky.fastmath import clip, norm2
from bucky.game import field as _field
from bucky.game.field import FIELD_H as _FIELD_H
from bucky.game.field import FIELD_W as _FIELD_W
from bucky.game.field import PENALTY_DEPTH, PENALTY_HALF_WIDTH
from bucky.kick_predict import N_KICK_PRED_FEATURES, predict_kick_outcome
from bucky.physics.backend import PhysicsState

_FIELD_DIAG = (_FIELD_W**2 + _FIELD_H**2) ** 0.5
_MAX_OMEGA = 58.18
_MAX_VEL = 5.236

OBS_DIM: int = 39

N_GOAL_REL_FEATURES: int = 4
PRE_GOAL_REL_OBS_DIM: int = OBS_DIM - N_GOAL_REL_FEATURES

PRE_KICK_PRED_OBS_DIM: int = OBS_DIM - N_GOAL_REL_FEATURES - N_KICK_PRED_FEATURES

N_BALL_BOUNDARY_FEATURES: int = 5
LEGACY_OBS_DIM: int = PRE_KICK_PRED_OBS_DIM - N_BALL_BOUNDARY_FEATURES

_NOISE_BEARING_STD = np.deg2rad(3.0)
_NOISE_DIST_FRAC_STD = 0.15


def _rotation_matrix(heading: float) -> np.ndarray:
    c, s = np.cos(heading), np.sin(heading)
    return np.array([[c, s], [-s, c]])


def build_observation(
    state: PhysicsState,
    *,
    add_noise: bool = False,
    rng: np.random.Generator | None = None,
    heading_drift: float = 0.0,
    kick_ready: float = 1.0,
    opponent_pos: np.ndarray | None = None,
) -> np.ndarray:
    """Build an OBS_DIM-dim float32 observation from a PhysicsState."""
    if rng is None:
        rng = np.random.default_rng()

    R = _rotation_matrix(state.robot_heading)

    ball_rel = R @ (state.ball_pos - state.robot_pos)
    bearing = np.arctan2(ball_rel[1], ball_rel[0])
    dist = norm2(ball_rel)

    if add_noise:
        bearing += rng.normal(0, _NOISE_BEARING_STD)
        dist *= (1.0 + rng.normal(0, _NOISE_DIST_FRAC_STD))
        dist = max(dist, 0.0)

    ball_vel_robot = R @ state.ball_vel
    own_vel_robot = R @ state.robot_vel

    opp_goal = np.array([_FIELD_W / 2, 0.0])
    own_goal = np.array([-_FIELD_W / 2, 0.0])
    heading_to_goal = np.arctan2(opp_goal[1] - state.robot_pos[1],
                                 opp_goal[0] - state.robot_pos[0])
    heading_to_goal -= (state.robot_heading + heading_drift)
    heading_to_goal = (heading_to_goal + np.pi) % (2 * np.pi) - np.pi

    dists = [
        _FIELD_W / 2 - state.robot_pos[0],
        _FIELD_H / 2 - state.robot_pos[1],
        state.robot_pos[0] + _FIELD_W / 2,
        state.robot_pos[1] + _FIELD_H / 2,
    ]
    edge_angles_world = [0.0, np.pi / 2, np.pi, -np.pi / 2]
    idx = min(range(4), key=dists.__getitem__)
    nearest_dist = dists[idx]
    edge_bearing = edge_angles_world[idx] - state.robot_heading
    edge_bearing = (edge_bearing + np.pi) % (2 * np.pi) - np.pi
    proximity = 1.0 - clip(nearest_dist / (_FIELD_W / 2), 0.0, 1.0)

    in_goal_x = abs(state.robot_pos[0]) > _FIELD_W / 2 - PENALTY_DEPTH
    in_goal_y = abs(state.robot_pos[1]) < PENALTY_HALF_WIDTH
    over_goal = float(in_goal_x and in_goal_y)

    bx, by = float(state.ball_pos[0]), float(state.ball_pos[1])
    line_dists = (_FIELD_W / 2 - bx, bx + _FIELD_W / 2,
                  _FIELD_H / 2 - by, by + _FIELD_H / 2)
    line_normals = ((1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0))
    near_idx = min(range(4), key=line_dists.__getitem__)
    ball_line_dist = line_dists[near_idx] / (_FIELD_H / 2)
    n = line_normals[near_idx]
    ball_vel_toward_line = float(state.ball_vel[0] * n[0] + state.ball_vel[1] * n[1]) / _MAX_VEL

    respawn = _field.nearest_neutral_spot(state.ball_pos)
    respawn_rel = (R @ (respawn - state.robot_pos)) / _FIELD_DIAG
    ball_out_flag = float(_field.ball_out_of_play(state.ball_pos))

    kick_pred = predict_kick_outcome(
        state.ball_pos, state.robot_heading, R, state.robot_pos,
        opponent_pos=opponent_pos, field_diag=_FIELD_DIAG,
    )

    ball_to_opp_goal = (R @ (opp_goal - state.ball_pos)) / _FIELD_DIAG
    ball_to_own_goal = (R @ (own_goal - state.ball_pos)) / _FIELD_DIAG
    goal_rel = np.array([
        ball_to_opp_goal[0], ball_to_opp_goal[1],
        ball_to_own_goal[0], ball_to_own_goal[1],
    ], dtype=np.float32)

    obs = np.array([
        np.sin(bearing),
        np.cos(bearing),
        dist / _FIELD_DIAG,
        ball_vel_robot[0] / _MAX_VEL,
        ball_vel_robot[1] / _MAX_VEL,
        own_vel_robot[0] / _MAX_VEL,
        own_vel_robot[1] / _MAX_VEL,
        state.robot_omega / _MAX_OMEGA,
        np.sin(heading_to_goal),
        np.cos(heading_to_goal),
        np.sin(edge_bearing),
        np.cos(edge_bearing),
        proximity,
        over_goal,
        0.0, 0.0, 0.0,
        float(kick_ready),
        ball_line_dist,
        ball_vel_toward_line,
        respawn_rel[0],
        respawn_rel[1],
        ball_out_flag,
    ], dtype=np.float32)

    return np.concatenate([obs, kick_pred, goal_rel]).astype(np.float32)
