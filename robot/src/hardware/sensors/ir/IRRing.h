#ifndef ROBOT_IRRING_H
#define ROBOT_IRRING_H

#include <hardware/sensors/gport/GPort.h>
#include <hardware/motor/Motors.h>

struct IRConfig {
    uint8_t sensors = 12;
    float baselineCode = 4.0f;
    float kCm = 760.0f;
    uint16_t clipCode = 2300;
    float mountRadiusCm = 8.7f;
    float heightCm = 3.9f;     // photodiode axis above the ball centre: 6.0 cm sensors, 2.1 cm ball radius
    float tiltRad = 0.13963f;  // photodiode axis pitched down from horizontal (8°)
    float cosPower = 20.0f;
    float minAmp = 8.0f;
    float minNeighbourAmp = 2.0f;
    float maxCm = 300.0f;

    uint8_t fitWindow = 2;
    uint8_t fitIterations = 8;
    float noiseCode = 1.5f;     // σ² = noiseCode² + (noiseRel·amp)²: ADC/offset noise plus hold droop
    float noiseRel = 0.03f;
    float scaleSigma = 0.04f;   // relative common-mode amplitude error (K calibration, hold droop)
    float ambiguityChi2 = 4.0f; // Δχ² by which the near fold branch must win; closer is ambiguous
};

struct BallReading {
    bool seen = false;
    bool clipped = false;
    float angle = 0.0f;
    float distanceCm = 0.0f;
    // The sensors look down on the ball, so near the robot (inside the fold, ~17 cm) a near and a
    // far ball can give the same frame. The fit tries both; when the other one fits nearly as
    // well, ambiguous is set and altAngle/altDistanceCm hold it.
    bool ambiguous = false;
    float altAngle = 0.0f;
    float altDistanceCm = 0.0f;
    // Measurement covariance of (angle rad, distanceCm) from the fit, for the EKF.
    float varAngle = 0.0f;
    float varDistance = 0.0f;
    float covAngleDistance = 0.0f;
    // χ² per degree of freedom: ~1 when the frame looks like a ball, ≫ 1 for reflections,
    // occlusion or a wrong model constant.
    float chi2 = 0.0f;
    uint16_t fitEvaluations = 0;   // model passes over the window: the run-time measure
    float sensorDistanceCm = 0.0f;
    VectorXY position = {0.0f, 0.0f};
    float peakAmp = 0.0f;
    uint8_t peakSensor = 0;
    uint8_t contributors = 0;
    Percentage confidence = 0.0f;
};

// The tracker's prediction for the next frame (robot frame, same units as BallReading). Inside
// the fold one frame can't tell a near ball from a far one; this picks between them.
struct BallPrior {
    float angle = 0.0f;
    float distanceCm = 0.0f;
    float varAngle = 1.0f;
    float varDistance = 1.0f;
};

class IRRing
{
public:
    explicit IRRing(const GPort& port, const IRConfig& config = {}) : port(port), cfg(config) {}

    [[nodiscard]] bool ready() const { return port.hasBegun() && port.kind() == GSensorKind::IR; }

    bool update();

    [[nodiscard]] const BallReading& ball() const { return last; }

    // Robot frame.
    [[nodiscard]] VectorXY getBallPosition() const { return last.position; }

    [[nodiscard]] const uint16_t* raw() const { return frame; }

    [[nodiscard]] const IRConfig& config() const { return cfg; }

    // Radians.
    static float sensorAngle(uint8_t sensor, const IRConfig& cfg);

    static float sensorDistanceCm(float amp, const IRConfig& cfg);

    static BallReading estimate(const uint16_t frame[GPort::SENSORS], const IRConfig& cfg,
                                const BallPrior* prior = nullptr);

    // Used by the next update() only; the EKF sets it each cycle from its prediction.
    void setPrior(const BallPrior& p) { prior = p; hasPrior = true; }

private:
    const GPort& port;
    IRConfig cfg;
    uint32_t lastSeq = 0;
    uint16_t frame[GPort::SENSORS] = {};
    BallReading last = {};
    BallPrior prior = {};
    bool hasPrior = false;
};

#endif //ROBOT_IRRING_H
