#include "StateEstimator.h"

namespace
{
    constexpr float G_TO_CM_S2 = 981.0f;
}

void StateEstimator::init(const float x, const float y, const float psi)
{
    headingFilter.init(psi, cfg.initHeadingStd * cfg.initHeadingStd);
    positionFilter.init(x, y);
    ballFilter.reset();
}

bool StateEstimator::initFromSonars(const float distance[SONAR_SIDES], const bool valid[SONAR_SIDES], const float psi)
{
    if (!positionFilter.initFromSonars(distance, valid, psi)) return false;
    headingFilter.init(psi, cfg.initHeadingStd * cfg.initHeadingStd);
    ballFilter.reset();
    return true;
}

void StateEstimator::updateCompass(const float psi, const float dt)
{
    headingFilter.predict(dt);
    if (kicking) return;
    headingFilter.update(psi);
}

void StateEstimator::updateAccelerometer(const float rightG, const float frontG, const float dt)
{
    positionFilter.predict((rightG - cfg.accelOffsetRightG) * G_TO_CM_S2,
                           (frontG - cfg.accelOffsetFrontG) * G_TO_CM_S2, headingFilter.getHeading(), dt);
}

SonarResult StateEstimator::updateSonar(const SonarSide side, const float distance)
{
    return positionFilter.update(side, distance, headingFilter.getHeading());
}

bool StateEstimator::updateIR(const uint16_t* frame, const float dt)
{
    const auto& robot = positionFilter.getState();
    ballFilter.predict(robot[PositionFilter::VX], robot[PositionFilter::VY], dt);

    const float psi = headingFilter.getHeading();
    const BallGuess expected = ballFilter.predictFit(psi);
    lastFit = fit_ball(frame, cfg.ir, ballFilter.isLost() ? nullptr : &expected);
    return ballFilter.update(lastFit, psi);
}
