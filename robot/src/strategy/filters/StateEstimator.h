#ifndef BUCKY_STATEESTIMATOR_H
#define BUCKY_STATEESTIMATOR_H

#include <hardware/sensors/ir/IRFit.h>
#include <strategy/filters/BallFilter.h>
#include <strategy/filters/HeadingFilter.h>
#include <strategy/filters/PositionFilter.h>

struct StateEstimatorConfig {
    HeadingFilterConfig heading;
    PositionFilterConfig position;
    BallFilterConfig ball;
    IRFitConfig ir;
    float accelOffsetRightG = 0.0f;
    float accelOffsetFrontG = 0.0f;
    float initHeadingStd = 0.05f;
};

// PWS 8.2: heading filter -> position filter -> ball filter, each fed the moment its sensor has data.
class StateEstimator
{
    StateEstimatorConfig cfg;
    HeadingFilter headingFilter;
    PositionFilter positionFilter;
    BallFilter ballFilter;
    BallFit lastFit;
    bool kicking = false;

public:
    explicit StateEstimator(const StateEstimatorConfig& config = {})
        : cfg(config), headingFilter(config.heading), positionFilter(config.position), ballFilter(config.ball) {}

    void init(float x, float y, float psi);
    bool initFromSonars(const float distance[SONAR_SIDES], const bool valid[SONAR_SIDES], float psi);

    void setKicking(const bool active) { kicking = active; }
    void updateCompass(float psi, float dt);
    void updateAccelerometer(float rightG, float frontG, float dt);
    SonarResult updateSonar(SonarSide side, float distance);
    bool updateIR(const uint16_t* frame, float dt);

    [[nodiscard]] const HeadingFilter& heading() const { return headingFilter; }
    [[nodiscard]] const PositionFilter& position() const { return positionFilter; }
    [[nodiscard]] const BallFilter& ball() const { return ballFilter; }
    [[nodiscard]] const BallFit& fit() const { return lastFit; }
};

#endif
