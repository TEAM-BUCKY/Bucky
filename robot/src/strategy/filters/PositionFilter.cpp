#include "PositionFilter.h"

#include <cmath>

void PositionFilter::init(const float x, const float y)
{
    resetAxis(X, VX, x);
    resetAxis(Y, VY, y);
    for (std::size_t i = 0; i < SONAR_SIDES; i++) {
        rejects[i] = 0;
        hasDistance[i] = false;
    }
    opponentSeen = false;
}

bool PositionFilter::initFromSonars(const float distance[SONAR_SIDES], const bool valid[SONAR_SIDES], const float psi)
{
    const SonarPosition start = compute_sonar_position(distance, valid, psi, cfg.geometry);
    if (!start.xValid || !start.yValid) return false;
    init(start.x, start.y);
    return true;
}

void PositionFilter::resetAxis(const Index position, const Index speed, const float value)
{
    for (std::size_t i = 0; i < N; i++) {
        covariance[position][i] = covariance[i][position] = 0.0f;
        covariance[speed][i] = covariance[i][speed] = 0.0f;
    }
    state[position] = value;
    state[speed] = 0.0f;
    covariance[position][position] = cfg.initPositionStd * cfg.initPositionStd;
    covariance[speed][speed] = cfg.initSpeedStd * cfg.initSpeedStd;
}

void PositionFilter::predict(const float accelRight, const float accelFront, const float psi, const float dt)
{
    const float s = sinf(psi);
    const float c = cosf(psi);
    const float ax = c * accelRight + s * accelFront;
    const float ay = -s * accelRight + c * accelFront;
    const float halfDt2 = 0.5f * dt * dt;

    state[X] += state[VX] * dt + halfDt2 * ax;
    state[Y] += state[VY] * dt + halfDt2 * ay;
    state[VX] += ax * dt;
    state[VY] += ay * dt;

    Math::Matrix<N, N> F = {};
    for (std::size_t i = 0; i < N; i++) F[i][i] = 1.0f;
    F[X][VX] = dt;
    F[Y][VY] = dt;
    Math::Matrix<N, N> FP;
    Math::multiplyMatrix(F, covariance, FP);
    Math::multiplyMatrixByTransposed(FP, F, covariance);

    const float q = cfg.accelStd * cfg.accelStd;
    const auto addNoise = [&](const Index position, const Index speed) {
        covariance[position][position] += q * halfDt2 * halfDt2;
        covariance[position][speed] += q * halfDt2 * dt;
        covariance[speed][position] += q * halfDt2 * dt;
        covariance[speed][speed] += q * dt * dt;
    };
    addNoise(X, VX);
    addNoise(Y, VY);
}

bool PositionFilter::isFacingGoal(const SonarSide side) const
{
    if (!cfg.geometry.seesGoals) return false;
    if (side != SONAR_FRONT && side != SONAR_BACK) return false;
    return state[X] > GOAL_LEFT_CM && state[X] < GOAL_RIGHT_CM;
}

float PositionFilter::predictSonar(const SonarSide side, const float psi) const
{
    const float toWall[SONAR_SIDES] = {ARENA_LENGTH_CM - state[Y], ARENA_WIDTH_CM - state[X], state[Y], state[X]};
    const float goal = isFacingGoal(side) ? GOAL_BACK_OFFSET_CM : 0.0f;
    return (toWall[side] - goal) / heading_correction(psi, cfg.geometry) - cfg.geometry.mountRadiusCm;
}

SonarResult PositionFilter::update(const SonarSide side, const float distance, const float psi)
{
    if (fabsf(psi) > cfg.maxHeadingRad) return SonarResult::Skipped;
    lastDistance[side] = distance;
    hasDistance[side] = true;

    const bool sideways = side == SONAR_LEFT || side == SONAR_RIGHT;
    const Index axis = sideways ? X : Y;
    const float sign = side == SONAR_LEFT || side == SONAR_BACK ? 1.0f : -1.0f;
    const float h = sign / heading_correction(psi, cfg.geometry);

    const float scaleError = cfg.sonarScale * distance;
    const float r = cfg.sonarStd * cfg.sonarStd + scaleError * scaleError;
    const float innovation = distance - predictSonar(side, psi);
    const float s = h * h * covariance[axis][axis] + r;
    lastD2 = innovation * innovation / s;

    if (!is_measurement_valid(lastD2, cfg.gate)) {
        if (rejects[side] < 255) rejects[side]++;
        const bool shorter = innovation < 0.0f;
        if (shorter) {
            opponent = locate_opponent(side, distance, psi, {state[X], state[Y]}, cfg.geometry);
            opponentSide = side;
            opponentSeen = true;
        }
        if (isRestartNeeded()) restart(psi);
        return shorter ? SonarResult::Opponent : SonarResult::MissedEcho;
    }

    rejects[side] = 0;
    if (opponentSide == side) opponentSeen = false;

    float gain[N], row[N];
    for (std::size_t i = 0; i < N; i++) {
        row[i] = h * covariance[axis][i];
        gain[i] = row[i] / s;
    }
    for (std::size_t i = 0; i < N; i++) {
        state[i] += gain[i] * innovation;
        for (std::size_t j = 0; j < N; j++) covariance[i][j] -= gain[i] * row[j];
    }
    return SonarResult::Accepted;
}

bool PositionFilter::isRestartNeeded() const
{
    uint8_t failing = 0;
    for (const uint8_t count : rejects)
        if (count >= cfg.restartRejects) failing++;
    return failing >= cfg.restartSonars;
}

void PositionFilter::restart(const float psi)
{
    const SonarPosition position = compute_sonar_position(lastDistance, hasDistance, psi, cfg.geometry);
    if (!position.xValid && !position.yValid) return;
    if (position.xValid) resetAxis(X, VX, position.x);
    if (position.yValid) resetAxis(Y, VY, position.y);
    for (uint8_t& count : rejects) count = 0;
    restarts++;
}
