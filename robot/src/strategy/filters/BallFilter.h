#ifndef BUCKY_BALLFILTER_H
#define BUCKY_BALLFILTER_H

#include <cstddef>
#include <cstdint>

#include <hardware/sensors/ir/IRFit.h>
#include <helpers/math/Math.h>
#include <strategy/filters/Validation.h>

struct BallFilterConfig {
    float ballAccelStd = 300.0f;
    float initPositionStd = 20.0f;
    float initSpeedStd = 100.0f;
    float lostStd = 30.0f;
    float gate = GATE_TWO_VALUES;
    // Model error of the fit, added to R = C; 0 is the PWS as written.
    float modelAngleStd = 0.0f;
    float modelDistanceRel = 0.0f;
    // Start again after this many refused fits in a row; 0 is the PWS as written.
    uint16_t restartRejects = 0;
};

// PWS 8.2.3: EKF over the ball's position relative to the robot and its speed over the field.
// Field axes (x right, y towards the opponent's goal), bearings clockwise from the front.
class BallFilter
{
public:
    static constexpr std::size_t N = 4;
    enum Index : std::size_t { BX, BY, WX, WY };

    explicit BallFilter(const BallFilterConfig& config = {}) : cfg(config) {}

    void reset() { initialized = false; }
    void predict(float robotSpeedX, float robotSpeedY, float dt);
    bool update(const BallFit& fit, float psi);

    [[nodiscard]] bool isInitialized() const { return initialized; }
    [[nodiscard]] bool isLost() const;
    [[nodiscard]] BallGuess predictFit(float psi) const;
    [[nodiscard]] const Math::Vector<N>& getState() const { return state; }
    [[nodiscard]] const Math::Matrix<N, N>& getCovariance() const { return covariance; }
    [[nodiscard]] float getLastD2() const { return lastD2; }
    [[nodiscard]] uint32_t getRestarts() const { return restarts; }

private:
    BallFilterConfig cfg;
    bool initialized = false;
    uint16_t rejects = 0;
    uint32_t restarts = 0;
    Math::Vector<N> state = {};
    Math::Matrix<N, N> covariance = {};
    float lastD2 = 0.0f;

    void init(const BallFit& fit, float psi);
    void reject();
};

#endif
