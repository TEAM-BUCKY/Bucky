#include "IRSync.h"

namespace
{
    constexpr uint16_t channelsFrom(const uint8_t first)
    {
        return static_cast<uint16_t>(0xFFFFU << first);
    }

    int32_t roundI(const double v) { return static_cast<int32_t>(v >= 0.0 ? v + 0.5 : v - 0.5); }

    int32_t absI(const int32_t v) { return v < 0 ? -v : v; }

    constexpr int32_t REBASE_AFTER = 2048;
}

IrAction IRSync::start()
{
    state = IrMode::Acquire;
    info = {};
    havePrev = false;
    fallbackDetecting = false;
    timeouts = 0;
    sinceDetect = 0;
    fallbackScans = 0;
    fitSlope = 0.0;
    return park(strongest);
}

IrAction IRSync::park(const uint8_t channel)
{
    IrAction a;
    a.kind = IrActionKind::Park;
    a.channel = channel;
    a.timeout = cfg.tBallMax + 100U;
    parkedOn = channel;
    return a;
}

IrAction IRSync::scanAfter(const uint32_t tStart, const uint8_t first, const IrMode frameMode, const bool skipped)
{
    info.tBurst = tStart;
    info.validMask = channelsFrom(first);
    info.mode = frameMode;
    info.skipped = skipped;

    IrAction a;
    a.kind = IrActionKind::Scan;
    a.channel = first;
    a.at = tStart + cfg.burstLen + static_cast<uint32_t>(cfg.readOffset);
    return a;
}

void IRSync::fitReset(const uint32_t tFirst, const uint32_t tSecond, const int32_t periods)
{
    anchor = tFirst;
    sw = sn = st = snn = snt = 0.0;
    fitAdd(0, tFirst);
    fitAdd(periods, tSecond);
    lastIndex = periods;
    firstDetectIndex = 0;
    lastDetectIndex = periods;
}

void IRSync::fitAdd(const int32_t n, const uint32_t t)
{
    const double l = sw > 0.0 ? cfg.fitForget : 1.0;
    const double x = n;
    const double y = diff(t, anchor);
    sw = l * sw + 1.0;
    sn = l * sn + x;
    st = l * st + y;
    snn = l * snn + x * x;
    snt = l * snt + x * y;
    fitSolve();
}

void IRSync::fitSolve()
{
    const double den = sw * snn - sn * sn;
    if (den <= 0.0) return;
    fitSlope = (sw * snt - sn * st) / den;
    fitIntercept = (st - fitSlope * sn) / sw;
}

// Moves the origin to the last burst so the sums stay small.
void IRSync::fitRebase()
{
    const int32_t n0 = lastIndex;
    const int32_t t0 = roundI(fitTime(n0));
    const double dn = n0, dt = t0;
    snn = snn - 2.0 * dn * sn + sw * dn * dn;
    snt = snt - dn * st - dt * sn + sw * dn * dt;
    sn -= sw * dn;
    st -= sw * dt;
    anchor += static_cast<uint32_t>(t0);
    lastIndex -= n0;
    firstDetectIndex -= n0;
    lastDetectIndex -= n0;
    fitSolve();
}

IrAction IRSync::onJump(const uint32_t tJump)
{
    const uint32_t tStart = tJump - cfg.detLatency;
    timeouts = 0;

    if (state == IrMode::Fallback) {
        fallbackDetecting = false;
        state = IrMode::Acquire;
        havePrev = true;
        prevStart = tStart;
        return scanAfter(tStart, parkedOn, IrMode::Acquire, false);
    }

    if (state == IrMode::Acquire) {
        if (havePrev) {
            const int32_t d = diff(tStart, prevStart);
            // n = 2: one burst was missed between the detections.
            for (int32_t n = 1; n <= 2; n++) {
                if (d >= n * static_cast<int32_t>(cfg.tBallMin) && d <= n * static_cast<int32_t>(cfg.tBallMax)) {
                    fitReset(prevStart, tStart, n);
                    state = IrMode::Locked;
                    sinceDetect = 0;
                    havePrev = false;
                    ++relockCount;
                    return scanAfter(tStart, parkedOn, IrMode::Detect, false);
                }
            }
        }
        havePrev = true;
        prevStart = tStart;
        return scanAfter(tStart, parkedOn, IrMode::Acquire, false);
    }

    const int32_t n = roundI((diff(tStart, anchor) - fitIntercept) / fitSlope);
    const int32_t err = diff(tStart, predictStart(n));
    if (n > lastIndex && absI(err) <= static_cast<int32_t>(cfg.lockTol)) {
        fitAdd(n, tStart);
        lastIndex = n;
        lastDetectIndex = n;
        state = IrMode::Locked;
        sinceDetect = 0;
        if (lastIndex > REBASE_AFTER) fitRebase();
        return scanAfter(tStart, parkedOn, IrMode::Detect, false);
    }

    state = IrMode::Acquire;
    havePrev = true;
    prevStart = tStart;
    return scanAfter(tStart, parkedOn, IrMode::Acquire, false);
}

IrAction IRSync::onTimeout(const uint32_t now)
{
    if (state == IrMode::Fallback) {
        fallbackDetecting = false;
    } else {
        state = IrMode::Acquire;
        havePrev = false;
        if (++timeouts >= cfg.acquireTimeouts) {
            state = IrMode::Fallback;
            timeouts = 0;
            fallbackScans = 0;
        }
    }

    // Finish the parked frame now: its RESET puts the counter back on channel 0.
    IrAction a = scanAfter(0, parkedOn, state, false);
    a.at = now;
    return a;
}

IrAction IRSync::onFrameDone(const uint32_t tResetFall, const bool ballVisible)
{
    switch (state) {
        case IrMode::Locked: {
            // Re-detect often while the fit's baseline is short, so its slope error can't add up.
            int32_t every = (lastDetectIndex - firstDetectIndex) / 2;
            if (every < 1) every = 1;
            if (every > cfg.redetectEvery) every = cfg.redetectEvery;
            if (!ballVisible || ++sinceDetect >= every) {
                state = IrMode::Detect;
                return park(strongest);
            }
            int32_t n = lastIndex + 1;
            bool skipped = false;
            while (diff(predictStart(n), tResetFall) < static_cast<int32_t>(cfg.resetGapMin)) {
                ++n;
                skipped = true;
            }
            lastIndex = n;
            return scanAfter(predictStart(n), 0, IrMode::Locked, skipped);
        }
        case IrMode::Fallback:
            if (++fallbackScans >= cfg.fallbackRetryEvery) {
                fallbackScans = 0;
                fallbackDetecting = true;
                return park(strongest);
            }
            return fallbackScan(tResetFall);
        case IrMode::Acquire:
        case IrMode::Detect:
        default:
            return park(strongest);
    }
}

IrAction IRSync::fallbackScan(const uint32_t tResetFall)
{
    IrAction a = scanAfter(0, 0, IrMode::Fallback, false);
    a.at = tResetFall + cfg.fallbackWait + nextRandom() % (cfg.fallbackDither + 1U);
    return a;
}

uint32_t IRSync::nextRandom()
{
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return rng;
}
