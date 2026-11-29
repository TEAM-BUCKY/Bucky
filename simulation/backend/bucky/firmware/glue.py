"""Steps between a firmware driver and the EKF that the firmware does not implement yet.

The EKF (robot/src/strategy/EKF.h) wants field-frame measurements; the drivers deliver raw
sensor quantities. Until the robot has its own code for these conversions, the lab and the tests
use the ones here — each is small and deliberately simple, so a C++ port is straightforward.

All in the firmware frame: cm, x right, y towards the opponent goal, angles clockwise from +y.
"""
from __future__ import annotations

import math

import numpy as np

from bucky.firmware import kinematics as kin
from bucky.firmware import sensors
from bucky.game.field import ARENA_HALF_X, ARENA_HALF_Y

#: Arena walls in the firmware frame (cm): x = lateral, y = goal axis.
WALL_X_CM = ARENA_HALF_Y * 100.0
WALL_Y_CM = ARENA_HALF_X * 100.0


def ir_bearing_range(frame16, **config) -> tuple[float, float] | None:
    """NumPy port of ``IRRing::estimate`` (robot/src/hardware/sensors/ir/IRRing.cpp), defaults =
    ``IRConfig`` (see :func:`ir_estimate`). Returns (bearing rad, robot frame CW, distance cm from
    the robot centre), or None when no ball is seen."""
    r = ir_estimate(frame16, **config)
    return (r["angle"], r["distance_cm"]) if r["seen"] else None


def _bisect(lo: float, hi: float, f, iterations: int = 16) -> float:
    """``Solvers::bisect``: root of f in [lo, hi]; without a sign change, the end with smaller |f|."""
    f_lo, f_hi = f(lo), f(hi)
    if (f_lo > 0) == (f_hi > 0):
        return lo if abs(f_lo) <= abs(f_hi) else hi
    for _ in range(iterations):
        mid = 0.5 * (lo + hi)
        f_mid = f(mid)
        if (f_mid > 0) == (f_lo > 0):
            lo, f_lo = mid, f_mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def _lm2(a: float, b: float, residuals, step_a: float, step_b, bound, max_iter: int = 8,
         max_trials: int = 5, lambda0: float = 0.1, tol_a: float = 1e-4, tol_b: float = 1e-3):
    """``Solvers::levenbergMarquardt2``. Returns (a, b, cost, JᵀJ at the solution, evaluations)."""
    a, b = bound(a, b)
    r0 = residuals(a, b)
    evals = 1
    cost = float(r0 @ r0)
    lam = lambda0

    def linearise(a, b, r0):
        hb = step_b(b)
        ja = (r0 - residuals(a + step_a, b)) / step_a
        jb = (r0 - residuals(a, b + hb)) / hb
        jac = np.stack([ja, jb], axis=1)
        return jac.T @ jac, jac.T @ r0

    for _ in range(max_iter):
        h, g = linearise(a, b, r0)
        evals += 2
        accepted = False
        da = db = 0.0
        for _ in range(max_trials):
            m = h.copy()
            m[0, 0] *= 1 + lam
            m[1, 1] *= 1 + lam
            det = m[0, 0] * m[1, 1] - m[0, 1] ** 2
            if abs(det) < 1e-12:
                lam *= 10
                continue
            sa = (m[1, 1] * g[0] - m[0, 1] * g[1]) / det
            sb = (m[0, 0] * g[1] - m[0, 1] * g[0]) / det
            na, nb = bound(a + sa, b + sb)
            rt = residuals(na, nb)
            evals += 1
            c = float(rt @ rt)
            if c < cost:
                da, db = na - a, nb - b
                a, b, cost, r0 = na, nb, c, rt
                lam = max(lam / 3, 1e-6)
                accepted = True
                break
            lam *= 3
        if not accepted or (abs(da) < tol_a and abs(db) < tol_b):
            break
    h, _ = linearise(a, b, r0)
    return a, b, cost, h, evals + 2


def ir_estimate(frame16, *, baseline: float = 4.0, range_k: float = 760.0, n_sensors: int = 12,
                mount_radius_cm: float = 8.7, height_cm: float = 3.9, tilt_rad: float = 0.13963,
                cos_power: float = 20.0, clip_code: float = 2300.0, min_amp: float = 8.0,
                min_neighbour_amp: float = 2.0, max_cm: float = 300.0, fit_window: int = 2,
                fit_iterations: int = 8, noise_code: float = 1.5, noise_rel: float = 0.03,
                scale_sigma: float = 0.04, ambiguity_chi2: float = 4.0, prior=None) -> dict:
    """``IRRing::estimate`` step for step: peak sensor, far-field bearing from the neighbour
    ratio of the cosⁿ response, starting ranges on both sides of the fold, then
    Levenberg–Marquardt on (bearing, centre distance) over the peak ± ``fit_window`` sensors in
    amplitude, each sensor with its real 3D position (ring parallax, height, tilt) and noise.
    ``prior`` = (angle, distance_cm, var_angle, var_distance) from a tracker picks the fold branch."""
    min_cos = 1e-3
    n = int(n_sensors)
    step = 2 * math.pi / n
    raw = np.asarray(frame16[:n], float)
    amp = np.maximum(raw - baseline, 0.0)
    clip = raw >= clip_code
    peak = int(np.argmax(amp))
    out = {"seen": False, "clipped": False, "ambiguous": False, "angle": 0.0, "distance_cm": 0.0,
           "alt_angle": 0.0, "alt_distance_cm": 0.0, "var_angle": 0.0, "var_distance": 0.0,
           "cov_angle_distance": 0.0, "chi2": 0.0,
           "peak_sensor": peak, "peak_amp": float(amp[peak]), "contributors": 0}
    if amp[peak] < min_amp:
        return out
    out["seen"] = True
    out["clipped"] = bool(clip[peak])
    left, right = (peak - 1) % n, (peak + 1) % n
    R, H = mount_radius_cm, height_cm
    cos_t, sin_t = math.cos(tilt_rad), math.sin(tilt_rad)

    offset = 0.0
    if not clip[peak]:
        right_stronger = amp[right] >= amp[left]
        j = right if right_stronger else left
        if amp[j] >= min_neighbour_amp:
            rho = math.log(amp[peak] / amp[j]) / cos_power
            if rho <= 0:
                d = step / 2
            elif rho >= -math.log(math.cos(step)):
                d = 0.0
            else:
                d = step / 2 - rho / step
                for _ in range(4):
                    f = math.log(math.cos(d)) - math.log(math.cos(step - d)) - rho
                    d -= f / (-math.tan(d) - math.tan(step - d))
                    d = min(max(d, 0.0), step / 2)
            offset = d if right_stronger else -d
    elif amp[left] >= min_neighbour_amp and amp[right] >= min_neighbour_amp:
        target = math.log(amp[right] / amp[left]) / cos_power
        d = 0.0
        for _ in range(6):
            f = math.log(math.cos(step - d)) - math.log(math.cos(step + d)) - target
            d -= f / (math.tan(step - d) + math.tan(step + d))
            d = min(max(d, -step / 2), step / 2)
        offset = d
    peak_angle = step * peak
    bearing0 = peak_angle + offset

    def model(p, b, rho):           # IRModel::lnAmp; p = sensor direction (x right, y forward)
        dx, dy = rho * math.sin(b) - R * p[0], rho * math.cos(b) - R * p[1]
        dd = math.sqrt(dx * dx + dy * dy + H * H)
        c = max((cos_t * (dx * p[0] + dy * p[1]) + sin_t * H) / dd, min_cos)
        return 2 * math.log(range_k) - 2 * math.log(dd) + cos_power * math.log(c)

    def fold_along(p, b):           # IRModel::foldDistance: where the slope changes sign
        slope = lambda r: model(p, b, r * 1.01) - model(p, b, r)
        return min_dist if slope(min_dist) <= 0 else _bisect(min_dist, max_cm, slope)

    peak_dir = (math.sin(peak_angle), math.cos(peak_angle))
    min_dist = R + 2.0
    fold = fold_along(peak_dir, bearing0)
    ln_peak = math.log(amp[peak])
    far_start = _bisect(fold, max_cm, lambda r: model(peak_dir, bearing0, r) - ln_peak)

    half = min(int(fit_window), (n - 1) // 2, 7)
    idx = [(peak + o) % n for o in range(-half, half + 1)]
    ang = step * np.array(idx, float)
    dirs = np.stack([np.sin(ang), np.cos(ang)], axis=1)
    w_amp = amp[idx]
    w_clip = clip[idx]
    inv_sigma = 1.0 / np.sqrt(noise_code ** 2 + (noise_rel * w_amp) ** 2)
    out["contributors"] = int(np.sum(~w_clip & (w_amp >= min_neighbour_amp)))
    clip_amp = clip_code - baseline

    def residuals(b, rho):          # IRModel::Optics::amp over the window, whitened
        to = np.array([rho * math.sin(b), rho * math.cos(b)]) - R * dirs
        dist2 = np.sum(to * to, axis=1) + H * H
        c = (cos_t * np.sum(to * dirs, axis=1) + sin_t * H) / np.sqrt(dist2)
        pred = np.where(c > 0, range_k ** 2 / dist2 * np.power(np.maximum(c, 1e-30), cos_power), 0.0)
        r = np.where(w_clip, np.where(pred < clip_amp, clip_amp - pred, 0.0), w_amp - pred)
        return r * inv_sigma

    def bound(b, rho):
        return min(max(b, peak_angle - step), peak_angle + step), min(max(rho, min_dist), max_cm)

    def fit_from(b, rho):
        return _lm2(b, rho, residuals, 1e-3, lambda r: 1e-2 * r, bound, max_iter=fit_iterations)

    fits = [fit_from(bearing0, far_start)]
    has_near = fold > min_dist + 0.5
    if has_near:                    # near seed: best of a few bearings across the peak's lobe
        seeds = []
        for k in range(-2, 3):
            b = peak_angle + k * step / 4
            rho = _bisect(min_dist, fold, lambda r: model(peak_dir, b, r) - ln_peak)
            res = residuals(b, rho)
            seeds.append((float(res @ res), b, rho))
        _, b, rho = min(seeds, key=lambda t: t[0])
        fits.append(fit_from(b, rho))
    if prior is not None:
        pa, pd, pva, pvd = prior
        fits.append(fit_from(peak_angle + math.remainder(pa - peak_angle, math.tau), min(max(pd, min_dist), max_cm)))
    min_cost = min(f[2] for f in fits)
    plausible = lambda f: f[2] <= min_cost + ambiguity_chi2
    distinct = lambda a, b: abs(a[1] - b[1]) > 0.05 * a[1] + 1.0

    def score(f):
        da = math.remainder(f[0] - prior[0], math.tau)
        return f[2] + da * da / prior[2] + (f[1] - prior[1]) ** 2 / prior[3]

    if prior is not None:
        best = min(range(len(fits)), key=lambda i: (score(fits[i]), i))
    else:
        best = 0 if plausible(fits[0]) else 1
    alt = None
    for i, f in enumerate(fits):
        if i == best or not plausible(f) or not distinct(f, fits[best]):
            continue
        if prior is not None and score(f) > score(fits[best]) + ambiguity_chi2:
            continue
        if alt is None or f[2] < fits[alt][2]:
            alt = i
    b_best, d_best, cost, h, _ = fits[best]
    other = fits[alt] if alt is not None else fits[best]
    out["ambiguous"] = alt is not None
    out["angle"] = math.remainder(b_best, math.tau)
    out["distance_cm"] = d_best
    out["alt_angle"] = math.remainder(other[0], math.tau)
    out["alt_distance_cm"] = other[1]
    out["chi2"] = cost / max(len(idx) - 2, 1)
    det = h[0, 0] * h[1, 1] - h[0, 1] ** 2
    if det > 1e-12:
        out["var_angle"] = h[1, 1] / det
        out["var_distance"] = h[0, 0] / det + (0.5 * scale_sigma * d_best) ** 2
        out["cov_angle_distance"] = -h[0, 1] / det
    else:
        out["var_angle"], out["var_distance"] = math.pi ** 2, max_cm ** 2
    return out


def encoder_body_twist(tick_rates,
                       enc: sensors.EncoderModel = sensors.EncoderModel()) -> tuple[float, float, float]:
    """Encoder speeds (ticks/s, as encoder_get_speed reports) → rim speeds → body twist
    (Motors::wheelSpeeds geometry): (right cm/s, forward cm/s, ω rad/s clockwise), what
    EKF::updateSpeed takes."""
    tps = np.asarray(tick_rates, dtype=float)
    rim = tps / enc.ticks_per_rev * 2 * math.pi * enc.wheel_radius_m / np.asarray(enc.polarity)
    vx, vy, w = kin.body_twist_from_wheels(rim)
    return vx * 100.0, vy * 100.0, w


def encoder_field_velocity(tick_rates, theta: float,
                           enc: sensors.EncoderModel = sensors.EncoderModel()) -> np.ndarray:
    """Encoder speeds (ticks/s, as encoder_get_speed reports) → rim speeds → body twist
    (Motors::wheelSpeeds geometry) → field velocity (cm/s) at heading ``theta``."""
    tps = np.asarray(tick_rates, dtype=float)
    rim = tps / enc.ticks_per_rev * 2 * math.pi * enc.wheel_radius_m / np.asarray(enc.polarity)
    vx, vy, _ = kin.body_twist_from_wheels(rim)
    right = np.array([math.cos(theta), -math.sin(theta)])
    fwd = np.array([math.sin(theta), math.cos(theta)])
    return (vx * right + vy * fwd) * 100.0


def sonar_localize(distances_cm, valid, theta: float, guess_cm,
                   model: sensors.SonarModel = sensors.SonarModel(),
                   corner_margin_cm: float = 15.0,
                   iterations: int = 3) -> tuple[float, float] | None:
    """Robot position from the four sonar ranges, at heading ``theta``.

    Each valid ray is traced from ``guess_cm`` (e.g. the current EKF estimate) to find which
    wall it should hit; that wall then fixes one coordinate: x = ±W - r·u_x or y = ±L - r·u_y,
    with r the range from the robot centre. Rays that would land near a corner are skipped
    (which wall they hit is ambiguous). The answer is fed back as the next guess
    (``iterations`` times), so a guess some centimetres off still picks the right walls.
    Returns None unless both x and y were fixed."""
    pos = None
    guess = (float(guess_cm[0]), float(guess_cm[1]))
    for _ in range(max(1, iterations)):
        new = _sonar_fix(distances_cm, valid, theta, guess, model, corner_margin_cm)
        if new is None:
            return pos
        if pos is not None and math.dist(new, pos) < 1e-3:
            return new
        pos = guess = new
    return pos


def _sonar_fix(distances_cm, valid, theta, guess_cm, model, corner_margin_cm):
    gx, gy = float(guess_cm[0]), float(guess_cm[1])
    xs: list[float] = []
    ys: list[float] = []
    for a_deg, d, ok in zip(model.angles_cw_deg, distances_cm, valid):
        if not ok or not math.isfinite(d):
            continue
        a = theta + math.radians(a_deg)
        ux, uy = math.sin(a), math.cos(a)
        r = d + model.mount_radius_cm
        tx = (math.copysign(WALL_X_CM, ux) - gx) / ux if abs(ux) > 1e-6 else math.inf
        ty = (math.copysign(WALL_Y_CM, uy) - gy) / uy if abs(uy) > 1e-6 else math.inf
        if tx <= 0 and ty <= 0:
            continue
        if tx < ty:
            hit_y = gy + tx * uy
            if abs(hit_y) > WALL_Y_CM - corner_margin_cm:
                continue
            xs.append(math.copysign(WALL_X_CM, ux) - r * ux)
        else:
            hit_x = gx + ty * ux
            if abs(hit_x) > WALL_X_CM - corner_margin_cm:
                continue
            ys.append(math.copysign(WALL_Y_CM, uy) - r * uy)
    if not xs or not ys:
        return None
    return float(np.mean(xs)), float(np.mean(ys))
