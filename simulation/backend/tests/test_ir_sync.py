"""IRSync (robot/src/hardware/sensors/ir/IRSync.cpp): the ball-synchronised IR scan scheduler.

A small event-level driver stands in for GPort: the ball sends bursts every T µs (± jitter),
parking detects the PEAK jump DET latency after a burst starts, a scan takes 16 × 2.5 µs and
then RESET stays high for reset_width µs. Each scan is checked against the true burst timing.
"""
from __future__ import annotations

import random
from dataclasses import dataclass, field

import pytest

T_CH = 2.5         # µs per channel step
BASELINE = 20.0    # µs of samples taken for the park baseline
# First read, µs after BURST_LEN ends. The LEDs go dark ~12 µs before BURST_LEN (8 × 12 on / 12 off),
# so a few µs early is still after the light; channel 15 must land ≤ 60 µs.
VALID = (-5.0, 60.0 - 15 * T_CH)


@dataclass
class Ball:
    period: float = 833.0
    jitter: float = 5.0
    burst: float = 200.0
    phase: float = 123.0
    latency: float = 35.0
    present: list = field(default_factory=lambda: [(0.0, 1e12)])   # [(from, to)] µs
    seed: int = 1
    step_at: float = float("inf")   # the period changes to period2 from this time on
    period2: float = 0.0

    def __post_init__(self):
        self._rng = random.Random(self.seed)
        self._jit: dict[int, float] = {}
        self._k_step = (int((self.step_at - self.phase) // self.period) + 1
                        if self.step_at != float("inf") else None)
        self._lo = min(self.period, self.period2 or self.period)

    def start(self, k: int) -> float:
        if k not in self._jit:
            self._jit[k] = self._rng.uniform(-self.jitter, self.jitter)
        if self._k_step is not None and k >= self._k_step:
            nominal = self.phase + self._k_step * self.period + (k - self._k_step) * self.period2
        else:
            nominal = self.phase + k * self.period
        return nominal + self._jit[k]

    def visible(self, t: float) -> bool:
        return any(a <= t < b for a, b in self.present)

    def next_start(self, t: float) -> float | None:
        """First burst starting at or after t (None if the ball is away for the next 50 ms)."""
        k = max(0, int((t - self.phase) // max(self.period, self.period2)) - 1)
        while True:
            s = self.start(k)
            if s > t + 50_000:
                return None
            if s >= t and self.visible(s):
                return s
            k += 1

    def last_start_before(self, t: float, after: float) -> float | None:
        """Latest visible burst whose start lies in [after, t]."""
        k = max(0, int((t - self.phase) // self._lo) + 1)
        while k >= 0:
            s = self.start(k)
            if s <= t:
                if s < after:
                    return None
                if self.visible(s):
                    return s
            k -= 1
        return None


@dataclass
class Frame:
    t: float
    mode: object
    err: float | None     # read time − true burst end; None when no burst was held
    skipped: bool
    mask: int


def run(fw, ball: Ball, until: float, reset_width=150.0, cfg=None, reset_width_fn=None):
    s = fw.IRSync(cfg or fw.IRSyncConfig())
    s.seed(7)
    frames: list[Frame] = []
    reset_fall = 0.0
    a = s.start()
    t = 0.0
    while t < until:
        if a.kind == fw.IrActionKind.Park:
            ready = reset_fall + s.config().clrRecover + a.channel * T_CH + BASELINE
            st = ball.next_start(ready)
            if st is not None and st + ball.latency <= ready + a.timeout:
                t = st + ball.latency
                a = s.onJump(int(t))
            else:
                t = ready + a.timeout
                a = s.onTimeout(int(t))
            continue
        # Scan: sample at a.at (never earlier than now), then RESET.
        read = max(float(a.at), t)
        held = ball.last_start_before(read, after=reset_fall)
        err = None if held is None else read - (held + ball.burst)
        info = s.frame()
        frames.append(Frame(read, info.mode, err, info.skipped, info.validMask))
        width = reset_width_fn(len(frames)) if reset_width_fn else reset_width
        reset_fall = read + 16 * T_CH + width
        t = reset_fall
        a = s.onFrameDone(int(reset_fall), held is not None)
    return s, frames


def locked_frames(fw, frames):
    return [f for f in frames if f.mode in (fw.IrMode.Locked, fw.IrMode.Detect)]


@pytest.mark.parametrize("period", [740.0, 833.0])
def test_locks_fast_and_reads_inside_the_window(fw, period):
    ball = Ball(period=period)
    s, frames = run(fw, ball, until=200_000)
    first_lock = next(f.t for f in frames if f.mode in (fw.IrMode.Locked, fw.IrMode.Detect))
    assert first_lock < 10_000
    assert s.period() == pytest.approx(period, abs=2)

    locked = [f for f in locked_frames(fw, frames) if f.t > first_lock]
    errs = [f.err for f in locked]
    assert all(e is not None and VALID[0] <= e <= VALID[1] for e in errs), (min(errs), max(errs))
    rate = len(locked) / ((frames[-1].t - first_lock) * 1e-6)
    assert rate >= 1000


def test_detect_frames_mark_skipped_channels_invalid(fw):
    s = fw.IRSync()
    s.setStrongest(5)
    s.start()
    s.onJump(1000)
    assert s.frame().validMask == 0xFFE0


def test_period_step_relocks(fw):
    # The ball's oscillator jumps from 833 to 780 µs at 50 ms.
    ball = Ball(period=833.0, step_at=50_000.0, period2=780.0)
    s, frames = run(fw, ball, until=150_000)
    assert s.period() == pytest.approx(780, abs=2)
    late = [f for f in locked_frames(fw, frames) if f.t > 70_000]
    assert late and all(VALID[0] <= f.err <= VALID[1] for f in late)


def test_slow_drift_is_tracked(fw):
    # 833 µs nominal, actual 836 µs (0.36 % oscillator error): DETECT must pull T_est over.
    s, frames = run(fw, Ball(period=836.0, jitter=3.0), until=300_000)
    assert s.period() == pytest.approx(836, abs=1)
    late = [f for f in locked_frames(fw, frames) if f.t > 100_000]
    assert all(VALID[0] <= f.err <= VALID[1] for f in late)


def test_missed_bursts_while_acquiring_still_lock(fw):
    # Every other burst is lost (occluded) during the first 6 ms.
    ball = Ball(period=833.0)
    ball.present = [(0, 1e12)]
    orig = ball.visible
    ball.visible = lambda t: orig(t) and (t > 6000 or int((t - ball.phase) // ball.period) % 2 == 0)
    s, frames = run(fw, ball, until=100_000)
    assert s.locked()
    assert s.period() == pytest.approx(833, abs=2)


def test_ball_lost_falls_back_and_relocks(fw):
    gone, back = 60_000.0, 120_000.0
    ball = Ball(present=[(0, gone), (back, 1e12)])
    s, frames = run(fw, ball, until=250_000)

    fb = next(f.t for f in frames if f.t > gone and f.mode == fw.IrMode.Fallback)
    assert fb - gone < 5_000

    in_fb = [f for f in frames if gone + 10_000 < f.t < back]
    assert in_fb and all(f.mode == fw.IrMode.Fallback for f in in_fb)

    relock = next(f.t for f in frames if f.t > back and f.mode in (fw.IrMode.Locked, fw.IrMode.Detect))
    # FALLBACK retries detection every 10 scans (~22 ms), so relocking is slower than a cold start.
    assert relock - back < 35_000
    assert s.locked()


def test_long_reset_skips_a_burst_instead_of_reading_it_half_dumped(fw):
    # Every 5th RESET runs 600 µs (a slow-threshold part on a bad day).
    s, frames = run(fw, Ball(period=740.0), until=100_000,
                    reset_width_fn=lambda n: 600.0 if n % 5 == 0 else 150.0)
    locked = locked_frames(fw, frames)
    skipped = [f for f in locked if f.skipped]
    assert skipped, "a long RESET must cause a skip"
    assert all(f.err is not None and VALID[0] <= f.err <= VALID[1] for f in locked if f.t > 10_000)


def test_fallback_dither_is_uniform(fw):
    cfg = fw.IRSyncConfig()
    s = fw.IRSync(cfg)
    s.seed(42)
    s.start()
    for i in range(cfg.acquireTimeouts):
        s.onTimeout(1000 * (i + 1))
        s.onFrameDone(1000 * (i + 1) + 200)
    assert s.mode() == fw.IrMode.Fallback

    waits = []
    t = 10_000
    for _ in range(2000):
        a = s.onFrameDone(t)
        if a.kind == fw.IrActionKind.Park:
            a = s.onTimeout(t + a.timeout)
            t += 2000
            continue
        waits.append(a.at - t)
        t = a.at + 200
    lo, hi = cfg.fallbackWait, cfg.fallbackWait + cfg.fallbackDither
    assert min(waits) >= lo and max(waits) <= hi
    # Roughly uniform: each quarter of the range holds 25 % ± 5 %.
    q = [sum(lo + i * (hi - lo) / 4 <= w < lo + (i + 1) * (hi - lo) / 4 for w in waits) / len(waits)
         for i in range(4)]
    assert all(0.20 < x < 0.30 for x in q), q


def test_timestamps_wrap(fw):
    # The µs clock wraps every 71.6 minutes: a lock that straddles the wrap must hold.
    s = fw.IRSync()
    s.start()
    t0 = 2**32 - 30_000
    # Two detections across the wrap give the period.
    s.onJump((t0 + 35) % 2**32)
    s.onFrameDone((t0 + 400) % 2**32)
    s.onJump((t0 + 833 + 35) % 2**32)
    assert s.locked() and s.period() == 833
