#include "IRFit.h"

#include <cmath>

#include <helpers/math/Geometry.h>
#include <helpers/math/Math.h>
#include <helpers/math/Solvers.h>

namespace
{
    constexpr float ANGLE_STEP_RAD = 0.1f * PI_F / 180.0f;
    constexpr float DISTANCE_STEP_CM = 0.1f;
    constexpr float ANGLE_TOLERANCE_RAD = 0.01f * PI_F / 180.0f;
    constexpr float DISTANCE_TOLERANCE_CM = 0.01f;
    constexpr float MIN_CLEARANCE_CM = 2.0f;
    constexpr int PARAMETERS = 2;

    struct FitSamples {
        float amp[Solvers::LM_MAX_RESIDUALS] = {};
        uint8_t sensor[Solvers::LM_MAX_RESIDUALS] = {};
        uint8_t count = 0;
    };

    float sensor_step(const IRFitConfig& cfg)
    {
        return 2.0f * PI_F / static_cast<float>(cfg.sensors);
    }

    float read_amplitude(const uint16_t* frame, const uint8_t sensor, const IRFitConfig& cfg)
    {
        return fmaxf(static_cast<float>(frame[sensor]) - cfg.baselineCode, 0.0f);
    }

    uint8_t find_strongest(const uint16_t* frame, const IRFitConfig& cfg)
    {
        uint8_t strongest = 0;
        for (uint8_t i = 1; i < cfg.sensors; i++)
            if (frame[i] > frame[strongest]) strongest = i;
        return strongest;
    }

    float gaussian(const float angle, const float sigma)
    {
        return expf(-angle * angle / (2.0f * sigma * sigma));
    }

    FitSamples collect_unsaturated(const uint16_t* frame, const IRFitConfig& cfg)
    {
        FitSamples samples;
        for (uint8_t i = 0; i < cfg.sensors; i++) {
            if (static_cast<float>(frame[i]) >= cfg.saturationCode) continue;
            samples.amp[samples.count] = read_amplitude(frame, i, cfg);
            samples.sensor[samples.count] = i;
            samples.count++;
        }
        return samples;
    }

    BallGuess guess_from_neighbours(const uint16_t* frame, const uint8_t peak, const IRFitConfig& cfg)
    {
        const float step = sensor_step(cfg);
        const uint8_t left = Math::ringPrev(peak, cfg.sensors);
        const uint8_t right = Math::ringNext(peak, cfg.sensors);
        const bool rightStronger = frame[right] >= frame[left];
        const float peakAmp = read_amplitude(frame, peak, cfg);
        const float sideAmp = fmaxf(read_amplitude(frame, rightStronger ? right : left, cfg), 1.0f);

        const float variance = cfg.sigmaHorizontalRad * cfg.sigmaHorizontalRad;
        const float offset = clamp(0.5f * step - variance * logf(peakAmp / sideAmp) / step, 0.0f, 0.5f * step);

        const float onAxisAmp = peakAmp / gaussian(offset, cfg.sigmaHorizontalRad);
        const float horizontal2 = cfg.k / onAxisAmp - cfg.heightCm * cfg.heightCm;
        const float angle = step * static_cast<float>(peak) + (rightStronger ? offset : -offset);
        return {angle, cfg.mountRadiusCm + sqrtf(fmaxf(horizontal2, MIN_CLEARANCE_CM * MIN_CLEARANCE_CM))};
    }

    bool store_covariance(BallFit& fit, const Solvers::NormalEquations2& h)
    {
        const float det = h.haa * h.hbb - h.hab * h.hab;
        if (det <= 1e-12f) return false;
        fit.varAngle = fit.residualVariance * h.hbb / det;
        fit.varDistance = fit.residualVariance * h.haa / det;
        fit.covAngleDistance = -fit.residualVariance * h.hab / det;
        return true;
    }
}

float predict_sensor(const uint8_t sensor, const float angle, const float distanceCm, const IRFitConfig& cfg)
{
    const float axis = sensor_step(cfg) * static_cast<float>(sensor);
    const Geometry::Point toBall = Geometry::fromBearing(angle, distanceCm)
        - Geometry::fromBearing(axis, cfg.mountRadiusCm);
    const float horizontal2 = Geometry::dot(toBall, toBall);
    const float offAxis = Math::wrapRadians(atan2f(toBall.x, toBall.y) - Math::wrapRadians(axis));
    const float elevation = atan2f(cfg.heightCm, sqrtf(horizontal2)) - cfg.tiltRad;
    return cfg.k / (horizontal2 + cfg.heightCm * cfg.heightCm)
        * gaussian(offAxis, cfg.sigmaHorizontalRad) * gaussian(elevation, cfg.sigmaVerticalRad);
}

BallFit estimate_strongest_sensor(const uint16_t* frame, const IRFitConfig& cfg)
{
    BallFit fit;
    const uint8_t peak = find_strongest(frame, cfg);
    const float amp = read_amplitude(frame, peak, cfg);
    if (amp < cfg.minAmp) return fit;

    fit.valid = true;
    fit.sensorsUsed = 1;
    fit.angle = Math::wrapRadians(sensor_step(cfg) * static_cast<float>(peak));
    fit.distanceCm = cfg.mountRadiusCm + sqrtf(cfg.k / amp);
    return fit;
}

BallFit fit_ball(const uint16_t* frame, const IRFitConfig& cfg, const BallGuess* guess)
{
    BallFit fit;
    const uint8_t peak = find_strongest(frame, cfg);
    if (read_amplitude(frame, peak, cfg) < cfg.minAmp) return fit;

    const FitSamples samples = collect_unsaturated(frame, cfg);
    fit.sensorsUsed = samples.count;
    if (samples.count < cfg.minSensors) return fit;

    const BallGuess start = guess != nullptr ? *guess : guess_from_neighbours(frame, peak, cfg);
    float angle = start.angle;
    float distance = start.distanceCm;

    const auto residuals = [&](const float a, const float d, float* r) {
        for (uint8_t i = 0; i < samples.count; i++)
            r[i] = samples.amp[i] - predict_sensor(samples.sensor[i], a, d, cfg);
    };
    const auto bound = [&](float&, float& d) {
        d = clamp(d, cfg.mountRadiusCm + MIN_CLEARANCE_CM, cfg.maxCm);
    };
    Solvers::LMOptions options;
    options.maxIterations = cfg.maxIterations;
    options.tolA = ANGLE_TOLERANCE_RAD;
    options.tolB = DISTANCE_TOLERANCE_CM;
    const Solvers::LMResult lm = Solvers::levenbergMarquardt2(
        angle, distance, samples.count, residuals, ANGLE_STEP_RAD,
        [](const float) { return DISTANCE_STEP_CM; }, bound, options);

    fit.angle = Math::wrapRadians(angle);
    fit.distanceCm = distance;
    fit.iterations = static_cast<uint8_t>(lm.iterations);
    fit.residualVariance = fmaxf(lm.cost / static_cast<float>(samples.count - PARAMETERS),
                                 cfg.noiseCode * cfg.noiseCode);
    fit.valid = store_covariance(fit, lm.curvature);
    return fit;
}
