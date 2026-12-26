#ifndef BUCKY_POSITIONFILTER_H
#define BUCKY_POSITIONFILTER_H

#include <cstddef>
#include <cstdint>

#include <helpers/math/Geometry.h>
#include <helpers/math/Math.h>
#include <strategy/SonarPosition.h>
#include <strategy/filters/Validation.h>

struct PositionFilterConfig {
    float accelStd = 60.0f;
    float sonarStd = 1.0f;
    float sonarScale = 0.01f;
    float initPositionStd = 5.0f;
    float initSpeedStd = 2.0f;
    float gate = GATE_ONE_VALUE;
    float maxHeadingRad = 0.7854f;
    uint8_t restartRejects = 5;
    uint8_t restartSonars = 2;
    SonarGeometry geometry;
};

enum class SonarResult : uint8_t { Accepted, Opponent, MissedEcho, Skipped };

// PWS 8.2.2: Kalman filter over position and speed (cm, cm/s) in the corner frame of 7.2.
class PositionFilter
{
public:
    static constexpr std::size_t N = 4;
    enum Index : std::size_t { X, Y, VX, VY };

    explicit PositionFilter(const PositionFilterConfig& config = {}) : cfg(config) {}

    void init(float x, float y);
    bool initFromSonars(const float distance[SONAR_SIDES], const bool valid[SONAR_SIDES], float psi);

    // Offset-corrected acceleration in the robot frame (cm/s^2, right and front).
    void predict(float accelRight, float accelFront, float psi, float dt);
    SonarResult update(SonarSide side, float distance, float psi);

    [[nodiscard]] float predictSonar(SonarSide side, float psi) const;
    [[nodiscard]] const Math::Vector<N>& getState() const { return state; }
    [[nodiscard]] const Math::Matrix<N, N>& getCovariance() const { return covariance; }
    [[nodiscard]] float getLastD2() const { return lastD2; }
    [[nodiscard]] uint32_t getRestarts() const { return restarts; }
    [[nodiscard]] bool hasOpponent() const { return opponentSeen; }
    [[nodiscard]] Geometry::Point getOpponent() const { return opponent; }

private:
    PositionFilterConfig cfg;
    Math::Vector<N> state = {};
    Math::Matrix<N, N> covariance = {};
    float lastD2 = 0.0f;
    float lastDistance[SONAR_SIDES] = {};
    bool hasDistance[SONAR_SIDES] = {};
    uint8_t rejects[SONAR_SIDES] = {};
    uint32_t restarts = 0;
    bool opponentSeen = false;
    SonarSide opponentSide = SONAR_FRONT;
    Geometry::Point opponent = {0.0f, 0.0f};

    [[nodiscard]] bool isFacingGoal(SonarSide side) const;
    [[nodiscard]] bool isRestartNeeded() const;
    void restart(float psi);
    void resetAxis(Index position, Index speed, float value);
};

#endif
