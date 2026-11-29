#include "IRRing.h"

#include <cmath>

#include <hardware/sensors/ir/IRModel.h>
#include <helpers/math/Geometry.h>
#include <helpers/math/Math.h>

namespace
{
    constexpr int NEAR_SEEDS = 2;

    struct RingFrame {
        float amp[GPort::SENSORS] = {};
        bool clipped[GPort::SENSORS] = {};
        float step = 0.0f;
        uint8_t peak = 0, left = 0, right = 0;
    };

    RingFrame readRing(const uint16_t frame[GPort::SENSORS], const uint8_t sensorCount, const IRConfig& cfg)
    {
        RingFrame ring;
        ring.step = 2.0f * PI_F / static_cast<float>(sensorCount);
        for (uint8_t s = 0; s < sensorCount; s++) {
            const float aboveBaseline = static_cast<float>(frame[s]) - cfg.baselineCode;
            ring.amp[s] = aboveBaseline > 0.0f ? aboveBaseline : 0.0f;
            ring.clipped[s] = frame[s] >= cfg.clipCode;
            if (ring.amp[s] > ring.amp[ring.peak]) ring.peak = s;
        }
        ring.left = Math::ringPrev(ring.peak, sensorCount);
        ring.right = Math::ringNext(ring.peak, sensorCount);
        return ring;
    }

    float peakOffset(const RingFrame& ring, const IRConfig& cfg)
    {
        const float* amp = ring.amp;
        if (!ring.clipped[ring.peak]) {
            const bool rightStronger = amp[ring.right] >= amp[ring.left];
            const uint8_t neighbour = rightStronger ? ring.right : ring.left;
            if (amp[neighbour] < cfg.minNeighbourAmp) return 0.0f;
            const float delta = IRModel::farFieldOffset(logf(amp[ring.peak] / amp[neighbour]), ring.step, cfg.cosPower);
            return rightStronger ? delta : -delta;
        }
        if (amp[ring.left] < cfg.minNeighbourAmp || amp[ring.right] < cfg.minNeighbourAmp) return 0.0f;
        return IRModel::clippedPeakOffset(logf(amp[ring.right] / amp[ring.left]), ring.step, cfg.cosPower);
    }

    // The sensors the fit uses: the peak and cfg.fitWindow either side, whitened by their noise.
    struct FitWindow {
        Geometry::Point dir[Solvers::LM_MAX_RESIDUALS];
        float amp[Solvers::LM_MAX_RESIDUALS];
        float invSigma[Solvers::LM_MAX_RESIDUALS];
        bool clipped[Solvers::LM_MAX_RESIDUALS];
        uint8_t count = 0;
        uint8_t contributors = 0;
    };

    FitWindow collectWindow(const RingFrame& ring, const uint8_t sensorCount, const IRConfig& cfg)
    {
        FitWindow w;
        int half = cfg.fitWindow;
        if (2 * half + 1 > sensorCount) half = (sensorCount - 1) / 2;
        if (2 * half + 1 > Solvers::LM_MAX_RESIDUALS) half = (Solvers::LM_MAX_RESIDUALS - 1) / 2;
        for (int o = -half; o <= half; o++) {
            const uint8_t s = static_cast<uint8_t>((ring.peak + o + sensorCount) % sensorCount);
            const float amp = ring.amp[s];
            const float relative = cfg.noiseRel * amp;
            w.dir[w.count] = Geometry::fromBearing(IRRing::sensorAngle(s, cfg), 1.0f);
            w.amp[w.count] = amp;
            w.invSigma[w.count] = 1.0f / sqrtf(cfg.noiseCode * cfg.noiseCode + relative * relative);
            w.clipped[w.count] = ring.clipped[s];
            if (!ring.clipped[s] && amp >= cfg.minNeighbourAmp) w.contributors++;
            w.count++;
        }
        return w;
    }

    struct BranchFit {
        float bearing, distance;
        Solvers::LMResult lm;
    };
}

float IRRing::sensorAngle(const uint8_t sensor, const IRConfig& cfg)
{
    return 2.0f * PI_F * static_cast<float>(sensor) / static_cast<float>(cfg.sensors);
}

float IRRing::sensorDistanceCm(const float amp, const IRConfig& cfg)
{
    if (amp <= 0.0f) return cfg.maxCm;
    const Geometry::Point axis = Geometry::fromBearing(0.0f, 1.0f);
    return IRModel::centreRange(axis, 0.0f, logf(amp), IRModel::foldDistance(axis, 0.0f, cfg), cfg.maxCm, cfg)
        - cfg.mountRadiusCm;
}

BallReading IRRing::estimate(const uint16_t frame[GPort::SENSORS], const IRConfig& cfg, const BallPrior* prior)
{
    BallReading out;
    const uint8_t sensorCount = cfg.sensors > GPort::SENSORS ? GPort::SENSORS : cfg.sensors;
    if (sensorCount < 3) return out;

    const RingFrame ring = readRing(frame, sensorCount, cfg);
    out.peakSensor = ring.peak;
    out.peakAmp = ring.amp[ring.peak];
    if (out.peakAmp < cfg.minAmp) return out;

    out.seen = true;
    out.clipped = ring.clipped[ring.peak];

    // Starting guesses: far-field bearing from the neighbour ratio, and the range along it that
    // gives the peak amplitude on each side of the fold.
    const float peakAngle = sensorAngle(ring.peak, cfg);
    const float bearing0 = peakAngle + peakOffset(ring, cfg);
    const Geometry::Point peakDir = Geometry::fromBearing(peakAngle, 1.0f);
    const float lnPeak = logf(out.peakAmp);
    const float minCentreDist = cfg.mountRadiusCm + 2.0f;
    const float foldDist = IRModel::foldDistance(peakDir, bearing0, cfg);
    const float farStart = IRModel::centreRange(peakDir, bearing0, lnPeak, foldDist, cfg.maxCm, cfg);

    // Levenberg–Marquardt on (bearing, centre distance) over the window, in amplitude with each
    // sensor's noise. A clipped sensor only says "at least clipAmp", so it counts only below that.
    const FitWindow w = collectWindow(ring, sensorCount, cfg);
    out.contributors = w.contributors;
    const IRModel::Optics optics(cfg);
    const float clipAmp = static_cast<float>(cfg.clipCode) - cfg.baselineCode;
    const auto residuals = [&](const float b, const float d, float* r) {
        const Geometry::Point ball = Geometry::fromBearing(b, d);
        for (uint8_t i = 0; i < w.count; i++) {
            const float predicted = optics.amp(w.dir[i], ball);
            if (w.clipped[i]) r[i] = predicted < clipAmp ? (clipAmp - predicted) * w.invSigma[i] : 0.0f;
            else r[i] = (w.amp[i] - predicted) * w.invSigma[i];
        }
    };
    Solvers::LMOptions lmOpt;
    lmOpt.maxIterations = cfg.fitIterations;
    const auto fitFrom = [&](const float bearing, const float distance) {
        BranchFit f{bearing, distance, {}};
        f.lm = Solvers::levenbergMarquardt2(f.bearing, f.distance, w.count, residuals,
            1e-3f, [](const float d) { return 1e-2f * d; },
            [&](float& b, float& d) {
                b = clamp(b, peakAngle - ring.step, peakAngle + ring.step);
                d = clamp(d, minCentreDist, cfg.maxCm);
            }, lmOpt);
        return f;
    };

    // Starts on both sides of the fold, and from the tracker's prediction when there is one.
    BranchFit fits[3];
    uint8_t fitCount = 0;
    fits[fitCount++] = fitFrom(bearing0, farStart);
    // Up close the neighbours see the ball far off their axis, so the far-field bearing is a poor
    // start there: seed the near fit from the best of a few bearings across the peak's lobe.
    const bool hasNear = foldDist > minCentreDist + 0.5f;
    uint16_t seedEvaluations = 0;
    if (hasNear) {
        float seedBearing = bearing0, seedDist = minCentreDist, seedCost = INFINITY;
        float r[Solvers::LM_MAX_RESIDUALS];
        for (int k = -NEAR_SEEDS; k <= NEAR_SEEDS; k++) {
            const float b = peakAngle + static_cast<float>(k) * ring.step / (2.0f * NEAR_SEEDS);
            const float d = IRModel::centreRange(peakDir, b, lnPeak, minCentreDist, foldDist, cfg);
            residuals(b, d, r);
            seedEvaluations++;
            float c = 0.0f;
            for (uint8_t i = 0; i < w.count; i++) c += r[i] * r[i];
            if (c < seedCost) {
                seedCost = c;
                seedBearing = b;
                seedDist = d;
            }
        }
        fits[fitCount++] = fitFrom(seedBearing, seedDist);
    }
    if (prior != nullptr) {
        const float priorBearing = peakAngle + Math::wrapRadians(prior->angle - peakAngle);
        fits[fitCount++] = fitFrom(priorBearing, clamp(prior->distanceCm, minCentreDist, cfg.maxCm));
    }
    uint16_t evaluations = seedEvaluations;
    float minCost = fits[0].lm.cost;
    for (uint8_t i = 0; i < fitCount; i++) {
        evaluations += static_cast<uint16_t>(fits[i].lm.evaluations);
        if (fits[i].lm.cost < minCost) minCost = fits[i].lm.cost;
    }
    out.fitEvaluations = evaluations;

    // Every fit within ambiguityChi2 of the best explains the frame. Without a prior, a weak frame
    // fits a far ball and also a ball almost under a sensor (steep, so cosⁿ crushes it) at any
    // range, so the far fit is the default. When another explanation at a clearly different range
    // is left, the reading is ambiguous.
    const auto plausible = [&](const BranchFit& f) { return f.lm.cost <= minCost + cfg.ambiguityChi2; };
    const auto priorDistance2 = [&](const BranchFit& f) {
        const float da = Math::wrapRadians(f.bearing - prior->angle);
        const float dd = f.distance - prior->distanceCm;
        return da * da / prior->varAngle + dd * dd / prior->varDistance;
    };
    const auto distinct = [](const BranchFit& a, const BranchFit& b) {
        return fabsf(a.distance - b.distance) > 0.05f * a.distance + 1.0f;
    };
    // With a prior each fit scores χ² + its distance² to the prediction (the posterior), and an
    // alternative must score within ambiguityChi2 of the winner.
    const auto score = [&](const BranchFit& f) { return f.lm.cost + priorDistance2(f); };
    uint8_t bestIdx = 0;
    if (prior != nullptr) {
        for (uint8_t i = 1; i < fitCount; i++)
            if (score(fits[i]) < score(fits[bestIdx])) bestIdx = i;
    } else if (!plausible(fits[0])) {
        bestIdx = 1;                                       // the near fit is clearly better
    }
    const BranchFit& best = fits[bestIdx];
    int altIdx = -1;
    for (uint8_t i = 0; i < fitCount; i++) {
        if (i == bestIdx || !plausible(fits[i]) || !distinct(fits[i], best)) continue;
        if (prior != nullptr && score(fits[i]) > score(best) + cfg.ambiguityChi2) continue;
        if (altIdx < 0 || fits[i].lm.cost < fits[altIdx].lm.cost) altIdx = i;
    }
    out.ambiguous = altIdx >= 0;
    const BranchFit& other = out.ambiguous ? fits[altIdx] : best;

    out.angle = Math::wrapRadians(best.bearing);
    out.distanceCm = best.distance;
    out.altAngle = Math::wrapRadians(other.bearing);
    out.altDistanceCm = other.distance;
    const int dof = w.count > 2 ? w.count - 2 : 1;
    out.chi2 = best.lm.cost / static_cast<float>(dof);

    // Covariance = (JᵀJ)⁻¹ of the whitened residuals.
    const Solvers::NormalEquations2& h = best.lm.curvature;
    const float det = h.haa * h.hbb - h.hab * h.hab;
    if (det > 1e-12f) {
        out.varAngle = h.hbb / det;
        // Plus the common-mode part the fit can't see: a scale error on every sensor at once
        // (K, hold droop) moves the range by half that fraction, since amplitude goes as 1/d².
        const float scaleCm = 0.5f * cfg.scaleSigma * best.distance;
        out.varDistance = h.haa / det + scaleCm * scaleCm;
        out.covAngleDistance = -h.hab / det;
    } else {
        out.varAngle = PI_F * PI_F;
        out.varDistance = cfg.maxCm * cfg.maxCm;
        out.covAngleDistance = 0.0f;
    }

    const Geometry::Point ball = Geometry::fromBearing(out.angle, out.distanceCm);
    out.sensorDistanceCm = Geometry::length(ball - Geometry::fromBearing(peakAngle, cfg.mountRadiusCm));
    out.position = {ball.x, ball.y};
    out.confidence = (out.peakAmp - cfg.minAmp) / (4.0f * cfg.minAmp);
    if (out.ambiguous) out.confidence = out.confidence * 0.5f;

    return out;
}

bool IRRing::update()
{
    if (!ready() || !port.hasNewFrame(lastSeq)) return false;
    const uint32_t seq = port.frameSequence();
    if (!port.readIR(frame)) return false;

    lastSeq = seq;
    last = estimate(frame, cfg, hasPrior ? &prior : nullptr);
    hasPrior = false;

    return true;
}
