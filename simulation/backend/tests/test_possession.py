"""PossessionTracker (PWS cycle 3): possession hysteresis, ball-loss resolution, direction change."""
import numpy as np

from bucky import possession as P
from bucky.physics.backend import PhysicsState
from bucky.possession import PossessionTracker, ball_control
from bucky.rewards import CAPTURE_RADIUS


def _st(robot=(0.0, 0.0), ball=(0.12, 0.0), heading=0.0, vel=(0.0, 0.0)):
    return PhysicsState(robot_pos=np.array(robot, float), robot_vel=np.array(vel, float),
                        robot_heading=heading, robot_omega=0.0,
                        ball_pos=np.array(ball, float), ball_vel=np.zeros(2))


def _possess(tr, **kw):
    for _ in range(P.ESTABLISH_STEPS):
        out = tr.update(_st(**kw))
    assert out["in_possession"]
    return out


def _run(tr, n, state, **kw):
    events = {"ball_lost": 0, "direction_change": 0}
    for _ in range(n):
        out = tr.update(state, **kw)
        for k in events:
            events[k] += int(out[k])
    return events, out


def test_radius_matches_capture_radius_and_stateless_rule():
    assert P.POSSESSION_RADIUS == CAPTURE_RADIUS
    assert ball_control(_st(ball=(0.12, 0.0)))[:2] == (True, True)
    assert ball_control(_st(ball=(-0.12, 0.0)))[:2] == (False, False)      # behind
    assert ball_control(_st(ball=(0.2, 0.0)))[:2] == (False, True)         # near only


def test_possession_needs_establish_steps_and_has_hysteresis():
    tr = PossessionTracker()
    assert not tr.update(_st())["in_possession"]
    _possess(tr)
    # Jitter between 0.13 and 0.17 m (inside RELEASE_RADIUS) keeps possession.
    for i in range(20):
        out = tr.update(_st(ball=(0.13 if i % 2 else 0.17, 0.0)))
        assert out["in_possession"] and not out["ball_lost"]


def test_free_roll_away_is_a_loss_after_window():
    tr = PossessionTracker()
    _possess(tr)
    ev, _ = _run(tr, P.LOSS_WINDOW - 1, _st(ball=(0.6, 0.0)))
    assert ev["ball_lost"] == 0
    ev, _ = _run(tr, 1, _st(ball=(0.6, 0.0)))
    assert ev["ball_lost"] == 1
    ev, _ = _run(tr, 100, _st(ball=(0.6, 0.0)))
    assert ev["ball_lost"] == 0                                           # only once


def test_kick_that_scores_is_not_a_loss():
    tr = PossessionTracker()
    _possess(tr)
    tr.update(_st(ball=(0.13, 0.0)), kicked=True)
    ev, _ = _run(tr, 20, _st(ball=(0.8, 0.0)))
    out = tr.update(_st(ball=(1.2, 0.0)), goal_scored=True)
    assert ev["ball_lost"] == 0 and not out["ball_lost"]
    ev, _ = _run(tr, 100, _st(ball=(1.2, 0.0)))
    assert ev["ball_lost"] == 0


def test_kick_that_goes_out_is_a_loss():
    tr = PossessionTracker()
    _possess(tr)
    out = tr.update(_st(ball=(0.13, 0.0)), kicked=True)
    assert not out["in_possession"] and not out["ball_lost"]
    out = tr.update(_st(ball=(0.5, 0.0)), ball_out_raw=True)
    assert out["ball_lost"]


def test_opponent_capture_is_an_immediate_loss():
    tr = PossessionTracker()
    _possess(tr)
    opp = _st(robot=(0.9, 0.0), ball=(0.8, 0.0), heading=np.pi)          # B owns the ball
    out = tr.update(_st(ball=(0.8, 0.0)), opp_state=opp)
    assert out["ball_lost"]


def test_recapture_cancels_loss():
    tr = PossessionTracker()
    _possess(tr)
    _run(tr, 10, _st(ball=(0.4, 0.0)))
    _possess(tr)
    ev, _ = _run(tr, 2 * P.LOSS_WINDOW, _st())
    assert ev["ball_lost"] == 0


def test_lack_of_progress_cancels_loss():
    tr = PossessionTracker()
    _possess(tr)
    tr.update(_st(ball=(0.6, 0.0)))
    tr.update(_st(ball=(0.6, 0.0)), lack_of_progress=True)
    ev, _ = _run(tr, 2 * P.LOSS_WINDOW, _st(ball=(0.6, 0.0)))
    assert ev["ball_lost"] == 0


def test_direction_change_fires_after_hold():
    tr = PossessionTracker()
    _possess(tr)
    ev, _ = _run(tr, 5, _st(vel=(1.0, 0.0)))
    assert ev["direction_change"] == 0
    ev, _ = _run(tr, P.TURN_HOLD_STEPS + 1, _st(vel=(0.0, 1.0)))         # 90° turn, ball kept
    assert ev["direction_change"] == 1
    # Small turns (< TURN_MIN_DEG) never fire.
    small = np.radians(P.TURN_MIN_DEG - 5)
    tr2 = PossessionTracker()
    _possess(tr2)
    _run(tr2, 5, _st(vel=(1.0, 0.0)))
    ev, _ = _run(tr2, 100, _st(vel=(np.cos(small), np.sin(small))))
    assert ev["direction_change"] == 0


def test_direction_change_needs_ball_kept_through_hold():
    tr = PossessionTracker()
    _possess(tr)
    _run(tr, 5, _st(vel=(1.0, 0.0)))
    _run(tr, P.TURN_HOLD_STEPS // 2, _st(vel=(0.0, 1.0)))
    ev, _ = _run(tr, 20, _st(ball=(0.6, 0.0), vel=(0.0, 1.0)))           # lost mid-hold
    assert ev["direction_change"] == 0


def test_direction_change_cooldown_and_episode_cap():
    tr = PossessionTracker()
    _possess(tr)
    dirs = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)]
    total = 0
    # Rapid wiggling: alternate every 12 steps for 600 steps.
    for i in range(50):
        ev, _ = _run(tr, 12, _st(vel=dirs[i % 4]))
        total += ev["direction_change"]
    assert total == P.TURN_MAX_PER_EP
    tr.reset()
    _possess(tr)
    total = 0
    for i in range(8):                                                   # 8 × 12 = 96 steps
        ev, _ = _run(tr, 12, _st(vel=dirs[i % 4]))
        total += ev["direction_change"]
    assert total <= 2                                                    # cooldown 50 steps
