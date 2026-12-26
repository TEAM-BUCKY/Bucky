"""PWS §6: the C++ ball fit against a float64 NumPy version of the formulas in the text."""
from __future__ import annotations

import math

import numpy as np
import pytest

K, R, DH = 577600.0, 8.7, 3.85
TILT, SIGMA = math.radians(8.0), math.radians(15.3)


def model(i, theta, d, sigma=SIGMA, r=R):
    phi = math.radians(30.0 * i)
    dx = d * math.sin(theta) - r * math.sin(phi)
    dy = d * math.cos(theta) - r * math.cos(phi)
    h = math.hypot(dx, dy)
    delta = math.remainder(math.atan2(dx, dy) - phi, math.tau)
    eps = math.atan2(DH, h) - TILT
    return K / (h * h + DH * DH) * math.exp(-delta**2 / (2 * sigma**2)) \
        * math.exp(-eps**2 / (2 * sigma**2))


def frame(theta_deg, d, noise=None, saturate=4095):
    f = np.array([model(i, math.radians(theta_deg), d) for i in range(12)]) + 4.0
    if noise is not None:
        f = f + noise
    return [int(v) for v in np.clip(np.round(f), 0, saturate)] + [0] * 4


def angle_error(a_rad, deg):
    return abs(math.degrees(math.remainder(a_rad - math.radians(deg), math.tau)))


def test_sensor_model_matches_the_formula(fw):
    for i in range(12):
        for theta in (-2.9, -1.0, 0.0, 0.4, 3.0):
            for d in (14.0, 30.0, 90.0):
                want = model(i, theta, d)
                assert fw.predict_sensor(i, theta, d) == pytest.approx(want, rel=1e-3, abs=1e-3)


def test_vertical_lobe_peaks_where_the_axis_crosses_the_ball():
    assert DH / math.tan(TILT) == pytest.approx(27.4, abs=0.1)


@pytest.mark.parametrize("d", [35.0, 50.0, 80.0])
@pytest.mark.parametrize("theta", [-170.0, -47.0, 0.0, 13.0, 15.0, 88.0, 179.0])
def test_fit_recovers_the_ball(fw, theta, d):
    fit = fw.fit_ball(frame(theta, d))
    assert fit.valid and fit.sensorsUsed == 12 and fit.iterations <= 4
    assert angle_error(fit.angle, theta) < 0.7
    assert fit.distanceCm == pytest.approx(d, rel=0.03)


def test_strongest_sensor_has_twelve_directions(fw):
    angles = {round(math.degrees(fw.estimate_strongest_sensor(frame(t, 50.0)).angle)) % 360
              for t in range(0, 360, 5)}
    assert angles == set(range(0, 360, 30))


def test_strongest_sensor_distance_is_the_inverse_square_law(fw):
    f = [4] * 12 + [0] * 4
    f[3] = 4 + 400
    est = fw.estimate_strongest_sensor(f)
    assert math.degrees(est.angle) == pytest.approx(90.0)
    assert est.distanceCm == pytest.approx(R + math.sqrt(K / 400.0))


def test_saturated_sensors_are_left_out(fw):
    cfg = fw.IRFitConfig()
    f = frame(10.0, 30.0)
    cfg.saturationCode = max(f) - 1
    fit = fw.fit_ball(f, cfg)
    assert fit.sensorsUsed == 11


def test_fewer_than_three_unsaturated_sensors_gives_no_fit(fw):
    f = [3000] * 10 + [50, 40] + [0] * 4
    fit = fw.fit_ball(f)
    assert fit.sensorsUsed == 2 and not fit.valid


def test_no_ball_gives_no_fit(fw):
    assert not fw.fit_ball([4] * 12 + [0] * 4).valid
    assert not fw.estimate_strongest_sensor([4] * 12 + [0] * 4).valid


def test_covariance_is_s2_times_the_inverse_normal_matrix(fw):
    rng = np.random.default_rng(1)
    f = frame(20.0, 45.0, rng.normal(0, 6.0, 12))
    fit = fw.fit_ball(f)
    base = np.array([model(i, fit.angle, fit.distanceCm) for i in range(12)])
    da, dd = math.radians(0.1), 0.1
    J = np.stack([
        [(model(i, fit.angle + da, fit.distanceCm) - base[i]) / da for i in range(12)],
        [(model(i, fit.angle, fit.distanceCm + dd) - base[i]) / dd for i in range(12)]], axis=1)
    e = np.maximum(np.array(f[:12]) - 4.0, 0.0) - base
    s2 = max(float(e @ e) / 10.0, 1.5**2)
    C = s2 * np.linalg.inv(J.T @ J)
    assert fit.residualVariance == pytest.approx(s2, rel=0.02)
    assert fit.varAngle == pytest.approx(C[0, 0], rel=0.05)
    assert fit.varDistance == pytest.approx(C[1, 1], rel=0.05)


def test_noise_floor_limits_the_residual_variance(fw):
    assert fw.fit_ball(frame(0.0, 50.0)).residualVariance == pytest.approx(1.5**2)


def test_a_filter_prediction_selects_the_near_solution(fw):
    f = frame(12.0, 14.0)
    cfg = fw.IRFitConfig()
    near = fw.fit_ball(f, cfg, fw.BallGuess(math.radians(14.0), 15.0))
    assert near.distanceCm == pytest.approx(14.0, rel=0.05)
