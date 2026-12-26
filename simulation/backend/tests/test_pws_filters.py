"""PWS §5, §7 and §8 in C++ against float64 NumPy versions and the worked examples in the text."""
from __future__ import annotations

import math

import numpy as np
import pytest

from bucky.lab import registry
from bucky.lab.frames import Vec2
from bucky.lab.modules import RobotView

L, B, RS = 243.0, 182.0, 11.0


def test_approach_point_matches_the_lab_module(fw):
    registry.discover()
    mod = registry.get_module("drive", "bisector")(behind_dist=12.0)
    for ball in [(-50.0, -22.4), (0.0, 40.0), (0.0, -40.0), (30.0, 5.0), (-3.0, 12.0)]:
        want = mod.target(RobotView(readings={"ball": Vec2(*ball)}, t=0, dt=0.02))
        assert fw.find_approach_point(*ball) == pytest.approx((want.x, want.y), abs=1e-3)


def test_wheel_speeds_follow_the_sine_formula(fw):
    for d in range(0, 360, 15):
        r = math.radians(d)
        got = fw.Motors.wheelSpeeds(math.sin(r), math.cos(r), 0.7, 0.0)
        want = [0.7 * math.sin(math.radians(d - a)) for a in (60, 180, 300)]
        assert got == pytest.approx(want, abs=1e-5)


def sonars(x, y, psi=0.0):
    c = math.cos(psi) if abs(psi) > math.radians(7.5) else 1.0
    return [(L - y) / c - RS, (B - x) / c - RS, y / c - RS, x / c - RS]


@pytest.mark.parametrize("psi_deg", [0.0, 5.0, 20.0, -30.0])
def test_sonar_position(fw, psi_deg):
    psi = math.radians(psi_deg)
    p = fw.compute_sonar_position(sonars(60.0, 150.0, psi), [True] * 4, psi)
    assert p.xValid and p.yValid
    assert (p.x, p.y) == pytest.approx((60.0, 150.0), abs=1e-3)


def test_sum_check_flags_a_blocked_sonar(fw):
    d = sonars(60.0, 150.0)
    d[0] -= 11.0
    p = fw.compute_sonar_position(d, [True] * 4, 0.0)
    assert p.xValid and not p.yValid
    assert not fw.compute_sonar_position(sonars(60, 150), [True, False, True, True], 0.0).xValid


def test_both_goals_in_view(fw):
    g = fw.SonarGeometry()
    g.seesGoals = True
    d = sonars(91.0, 100.0)
    d[0] -= 22.5
    d[2] -= 22.5
    p = fw.compute_sonar_position(d, [True] * 4, 0.0, g)
    assert p.yValid and p.y == pytest.approx(100.0, abs=1e-3)


def test_opponent_is_in_the_sonars_direction(fw):
    S = fw.SonarSide
    assert fw.locate_opponent(S.FRONT, 40.0, 0.0, 60.0, 100.0) == pytest.approx((60.0, 151.0))
    assert fw.locate_opponent(S.LEFT, 40.0, 0.0, 60.0, 100.0) == pytest.approx((9.0, 100.0), abs=1e-3)


def test_moving_average(fw):
    m = fw.MovingAverage5()
    assert m.average() == 0.0
    for v in range(1, 8):
        m.add(v)
    assert m.average() == pytest.approx(5.0)


def test_heading_worked_example(fw):
    """PWS §8.1: prediction 100 (p = 9), measurement 106 (r = 9) → 103 with p = 4.5, scaled."""
    cfg = fw.HeadingFilterConfig()
    cfg.compassVariance = 9e-4
    f = fw.HeadingFilter(cfg)
    f.init(1.00, 9e-4)
    f.update(1.06)
    assert f.getHeading() == pytest.approx(1.03, abs=1e-6)
    assert f.getVariance() == pytest.approx(4.5e-4, rel=1e-5)


def test_heading_wraps_at_180_degrees(fw):
    f = fw.HeadingFilter()
    f.init(math.radians(179.0), 4e-4)
    f.update(math.radians(-179.0))
    assert abs(math.degrees(f.getHeading())) == pytest.approx(180.0, abs=0.01)


def test_gates(fw):
    assert fw.is_measurement_valid(8.99, fw.GATE_ONE_VALUE)
    assert not fw.is_measurement_valid(9.01, fw.GATE_ONE_VALUE)
    assert fw.GATE_TWO_VALUES == pytest.approx(9.21)


class RefPosition:
    """§8.2.2 in float64."""

    def __init__(self, cfg, x, y):
        self.c = cfg
        self.x = np.array([x, y, 0.0, 0.0])
        self.P = np.diag([25.0, 25.0, cfg.initSpeedStd**2, cfg.initSpeedStd**2])

    def predict(self, right, front, psi, dt):
        s, c = math.sin(psi), math.cos(psi)
        u = np.array([c * right + s * front, -s * right + c * front])
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        G = np.array([[dt**2 / 2, 0], [0, dt**2 / 2], [dt, 0], [0, dt]])
        self.x = F @ self.x + G @ u
        self.P = F @ self.P @ F.T + self.c.accelStd**2 * G @ G.T

    def update(self, side, z, psi):
        c = math.cos(psi) if abs(psi) > self.c.geometry.beamHalfAngleRad else 1.0
        H = np.array([[0, -1, 0, 0], [-1, 0, 0, 0], [0, 1, 0, 0], [1, 0, 0, 0]], float)[side] / c
        offset = np.array([L, B, 0.0, 0.0])[side] / c - RS
        nu = z - (offset + H @ self.x)
        S = H @ self.P @ H + self.c.sonarStd**2 + (0.01 * z) ** 2
        if nu * nu / S > 9.0:
            return nu * nu / S
        gain = self.P @ H / S
        self.x = self.x + gain * nu
        self.P = (np.eye(4) - np.outer(gain, H)) @ self.P
        return nu * nu / S


def test_position_filter_matches_the_matrix_form(fw):
    rng = np.random.default_rng(4)
    cfg = fw.PositionFilterConfig()
    f = fw.PositionFilter(cfg)
    f.init(80.0, 120.0)
    ref = RefPosition(cfg, 80.0, 120.0)
    sides = [fw.SonarSide.FRONT, fw.SonarSide.RIGHT, fw.SonarSide.BACK, fw.SonarSide.LEFT]
    for k in range(600):
        psi = 0.3 * math.sin(k / 40)
        a = rng.normal(0, 60, 2)
        f.predict(a[0], a[1], psi, 0.005)
        ref.predict(a[0], a[1], psi, 0.005)
        if k % 12 == 0:
            for side in range(4):
                z = f.predictSonar(sides[side], psi) + rng.normal(0, 1.5)
                d2 = ref.update(side, z, psi)
                f.update(sides[side], z, psi)
                assert f.getLastD2() == pytest.approx(d2, rel=0.02, abs=1e-3)
    assert f.getState() == pytest.approx(ref.x, abs=0.05)
    assert np.allclose(f.getCovariance(), ref.P, rtol=0.01, atol=1e-2)


def test_position_filter_reports_the_opponent_and_ignores_the_reading(fw):
    f = fw.PositionFilter()
    f.init(60.0, 100.0)
    before = f.getState().copy()
    assert f.update(fw.SonarSide.FRONT, 40.0, 0.0) == fw.SonarResult.Opponent
    assert np.array_equal(before, f.getState())
    assert f.hasOpponent() and f.getOpponent() == pytest.approx((60.0, 151.0))
    assert f.update(fw.SonarSide.BACK, 300.0, 0.0) == fw.SonarResult.MissedEcho
    assert f.update(fw.SonarSide.FRONT, 132.0, 0.0) == fw.SonarResult.Accepted
    assert not f.hasOpponent()


def test_position_filter_skips_a_turned_robot(fw):
    f = fw.PositionFilter()
    f.init(60.0, 100.0)
    assert f.update(fw.SonarSide.FRONT, 132.0, math.radians(50)) == fw.SonarResult.Skipped


def test_position_filter_restarts_when_lost(fw):
    f = fw.PositionFilter()
    f.init(150.0, 200.0)
    truth = sonars(60.0, 100.0)
    sides = [fw.SonarSide.FRONT, fw.SonarSide.RIGHT, fw.SonarSide.BACK, fw.SonarSide.LEFT]
    for _ in range(8):
        for side, d in zip(sides, truth):
            f.update(side, d, 0.0)
    assert f.getRestarts() >= 1
    assert f.getState()[:2] == pytest.approx([60.0, 100.0], abs=0.5)


def test_one_blocked_sonar_never_restarts(fw):
    f = fw.PositionFilter()
    f.init(60.0, 100.0)
    for _ in range(50):
        f.update(fw.SonarSide.FRONT, 30.0, 0.0)
    assert f.getRestarts() == 0


def fit_of(fw, angle, distance, var_a=0.001, var_d=4.0, cov=0.005):
    b = fw.BallFit()
    b.valid, b.angle, b.distanceCm = True, angle, distance
    b.varAngle, b.varDistance, b.covAngleDistance = var_a, var_d, cov
    return b


def test_ball_filter_matches_the_matrix_form(fw):
    rng = np.random.default_rng(7)
    f = fw.BallFilter()
    dt, psi = 1 / 1200, 0.2
    f.update(fit_of(fw, 0.5, 60.0), psi)
    x = np.array([60 * math.sin(0.7), 60 * math.cos(0.7), 0.0, 0.0])
    P = np.diag([400.0, 400.0, 1e4, 1e4])
    R = np.array([[0.001, 0.005], [0.005, 4.0]])
    F = np.eye(4)
    F[0, 2] = F[1, 3] = dt
    G = np.array([[dt**2 / 2, 0], [0, dt**2 / 2], [dt, 0], [0, dt]])
    for k in range(400):
        v = np.array([20.0, -10.0])
        f.predict(v[0], v[1], dt)
        x = F @ x - np.array([v[0] * dt, v[1] * dt, 0, 0])
        P = F @ P @ F.T + 300.0**2 * G @ G.T
        rho = math.hypot(x[0], x[1])
        nu = rng.multivariate_normal([0, 0], R)
        z = np.array([math.atan2(x[0], x[1]) - psi, rho]) + nu
        H = np.array([[x[1] / rho**2, -x[0] / rho**2, 0, 0], [x[0] / rho, x[1] / rho, 0, 0]])
        S = H @ P @ H.T + R
        ok = nu @ np.linalg.solve(S, nu) <= 9.21
        assert f.update(fit_of(fw, z[0], z[1]), psi) == ok
        if ok:
            gain = P @ H.T @ np.linalg.inv(S)
            x = x + gain @ nu
            P = (np.eye(4) - gain @ H) @ P
    assert f.getState()[:2] == pytest.approx(x[:2], abs=0.1)
    assert np.allclose(f.getCovariance(), P, rtol=0.03, atol=0.5)


def test_ball_is_lost_without_measurements_and_found_again(fw):
    f = fw.BallFilter()
    assert f.isLost()
    for _ in range(50):
        f.update(fit_of(fw, 0.0, 50.0), 0.0)
        f.predict(0, 0, 1 / 1200)
    assert not f.isLost()
    for _ in range(2400):
        f.predict(0, 0, 1 / 1200)
    assert f.isLost()
    assert f.update(fit_of(fw, 1.0, 80.0), 0.0)
    assert not f.update(fw.BallFit(), 0.0)


def test_ball_filter_rejects_a_reflection(fw):
    f = fw.BallFilter()
    for _ in range(200):
        f.predict(0, 0, 1 / 1200)
        f.update(fit_of(fw, 0.0, 50.0), 0.0)
    before = f.getState().copy()
    assert not f.update(fit_of(fw, 2.0, 80.0), 0.0)
    assert f.getLastD2() > 9.21
    assert np.array_equal(before, f.getState())


def test_compass_is_ignored_while_kicking(fw):
    e = fw.StateEstimator()
    e.init(60.0, 100.0, 0.0)
    e.setKicking(True)
    p0 = e.heading().getVariance()
    e.updateCompass(1.0, 0.02)
    assert e.heading().getHeading() == 0.0 and e.heading().getVariance() > p0
    e.setKicking(False)
    e.updateCompass(0.1, 0.02)
    assert e.heading().getHeading() > 0.0


def test_ball_covariance_stays_positive_with_very_precise_fits(fw):
    f = fw.BallFilter()
    for k in range(3000):
        f.predict(0, 0, 1 / 1200)
        f.update(fit_of(fw, 0.001 * math.sin(k), 50.0, 1e-7, 1e-4, 0.0), 0.0)
    P = f.getCovariance().astype(float)
    assert np.linalg.eigvalsh((P + P.T) / 2).min() > 0


def test_ball_restart_is_off_by_default_and_optional(fw):
    cfg = fw.BallFilterConfig()
    for limit, want in ((0, 0), (5, 1)):
        cfg.restartRejects = limit
        f = fw.BallFilter(cfg)
        for _ in range(200):
            f.predict(0, 0, 1 / 1200)
            f.update(fit_of(fw, 0.0, 50.0), 0.0)
        for _ in range(6):
            f.update(fit_of(fw, 2.0, 80.0), 0.0)
        assert f.getRestarts() == want
