#include "BallFilter.h"

#include <cmath>

#include <helpers/math/Geometry.h>

namespace
{
    constexpr float MIN_DISTANCE_CM = 1.0f;
}

void BallFilter::init(const BallFit& fit, const float psi)
{
    const Geometry::Point ball = Geometry::fromBearing(fit.angle + psi, fit.distanceCm);
    state = {};
    state[BX] = ball.x;
    state[BY] = ball.y;
    covariance = {};
    covariance[BX][BX] = covariance[BY][BY] = cfg.initPositionStd * cfg.initPositionStd;
    covariance[WX][WX] = covariance[WY][WY] = cfg.initSpeedStd * cfg.initSpeedStd;
    lastD2 = 0.0f;
    rejects = 0;
    initialized = true;
}

void BallFilter::predict(const float robotSpeedX, const float robotSpeedY, const float dt)
{
    if (!initialized) return;
    state[BX] += (state[WX] - robotSpeedX) * dt;
    state[BY] += (state[WY] - robotSpeedY) * dt;

    Math::Matrix<N, N> F = {};
    for (std::size_t i = 0; i < N; i++) F[i][i] = 1.0f;
    F[BX][WX] = dt;
    F[BY][WY] = dt;
    Math::Matrix<N, N> FP;
    Math::multiplyMatrix(F, covariance, FP);
    Math::multiplyMatrixByTransposed(FP, F, covariance);

    const float q = cfg.ballAccelStd * cfg.ballAccelStd;
    const float dt2 = dt * dt;
    const auto addNoise = [&](const Index position, const Index speed) {
        covariance[position][position] += q * 0.25f * dt2 * dt2;
        covariance[position][speed] += q * 0.5f * dt2 * dt;
        covariance[speed][position] += q * 0.5f * dt2 * dt;
        covariance[speed][speed] += q * dt2;
    };
    addNoise(BX, WX);
    addNoise(BY, WY);
}

bool BallFilter::isLost() const
{
    if (!initialized) return true;
    return fmaxf(covariance[BX][BX], covariance[BY][BY]) > cfg.lostStd * cfg.lostStd;
}

BallGuess BallFilter::predictFit(const float psi) const
{
    const float distance = sqrtf(state[BX] * state[BX] + state[BY] * state[BY]);
    return {Math::wrapRadians(atan2f(state[BX], state[BY]) - psi), fmaxf(distance, MIN_DISTANCE_CM)};
}

bool BallFilter::update(const BallFit& fit, const float psi)
{
    if (!fit.valid) return false;
    if (isLost()) {
        init(fit, psi);
        return true;
    }

    const BallGuess expected = predictFit(psi);
    const float rho = expected.distanceCm;
    const float bx = state[BX];
    const float by = state[BY];
    const float H[2][2] = {{by / (rho * rho), -bx / (rho * rho)}, {bx / rho, by / rho}};
    const float innovation[2] = {Math::wrapRadians(fit.angle - expected.angle), fit.distanceCm - rho};

    float PHt[N][2];
    for (std::size_t i = 0; i < N; i++)
        for (std::size_t j = 0; j < 2; j++)
            PHt[i][j] = covariance[i][BX] * H[j][0] + covariance[i][BY] * H[j][1];

    const float distanceError = cfg.modelDistanceRel * rho;
    const float r11 = fit.varAngle + cfg.modelAngleStd * cfg.modelAngleStd;
    const float r12 = fit.covAngleDistance;
    const float r22 = fit.varDistance + distanceError * distanceError;
    const float s11 = H[0][0] * PHt[BX][0] + H[0][1] * PHt[BY][0] + r11;
    const float s12 = H[0][0] * PHt[BX][1] + H[0][1] * PHt[BY][1] + r12;
    const float s22 = H[1][0] * PHt[BX][1] + H[1][1] * PHt[BY][1] + r22;
    const float det = s11 * s22 - s12 * s12;
    if (det <= 0.0f) return false;
    const float inverse[2][2] = {{s22 / det, -s12 / det}, {-s12 / det, s11 / det}};

    lastD2 = innovation[0] * (inverse[0][0] * innovation[0] + inverse[0][1] * innovation[1])
        + innovation[1] * (inverse[1][0] * innovation[0] + inverse[1][1] * innovation[1]);
    if (!is_measurement_valid(lastD2, cfg.gate)) {
        reject();
        return false;
    }
    rejects = 0;

    float gain[N][2];
    for (std::size_t i = 0; i < N; i++)
        for (std::size_t j = 0; j < 2; j++)
            gain[i][j] = PHt[i][0] * inverse[0][j] + PHt[i][1] * inverse[1][j];

    for (std::size_t i = 0; i < N; i++)
        state[i] += gain[i][0] * innovation[0] + gain[i][1] * innovation[1];

    // Joseph form, (I - KH) P (I - KH)^T + K R K^T: P stays positive in 32-bit floats.
    Math::Matrix<N, N> keep = {};
    for (std::size_t i = 0; i < N; i++) {
        keep[i][i] = 1.0f;
        for (std::size_t j = 0; j < 2; j++)
            keep[i][j] -= gain[i][0] * H[0][j] + gain[i][1] * H[1][j];
    }
    Math::Matrix<N, N> keepP;
    Math::multiplyMatrix(keep, covariance, keepP);
    Math::multiplyMatrixByTransposed(keepP, keep, covariance);
    for (std::size_t i = 0; i < N; i++)
        for (std::size_t j = 0; j < N; j++)
            covariance[i][j] += gain[i][0] * (r11 * gain[j][0] + r12 * gain[j][1])
                + gain[i][1] * (r12 * gain[j][0] + r22 * gain[j][1]);
    return true;
}

void BallFilter::reject()
{
    if (cfg.restartRejects == 0 || ++rejects < cfg.restartRejects) return;
    reset();
    restarts++;
}
