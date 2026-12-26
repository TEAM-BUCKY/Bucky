#ifndef ROBOT_IRFIT_H
#define ROBOT_IRFIT_H

#include <cstdint>

struct IRFitConfig {
    uint8_t sensors = 12;
    float baselineCode = 4.0f;
    float k = 577600.0f;
    float saturationCode = 2300.0f;
    float mountRadiusCm = 8.7f;
    float heightCm = 3.85f;
    float tiltRad = 0.13963f;
    float sigmaHorizontalRad = 0.26703f;
    float sigmaVerticalRad = 0.26703f;
    float minAmp = 8.0f;
    float noiseCode = 1.5f;
    uint8_t maxIterations = 4;
    uint8_t minSensors = 3;
    float maxCm = 300.0f;
};

struct BallGuess {
    float angle = 0.0f;
    float distanceCm = 0.0f;
};

struct BallFit {
    bool valid = false;
    float angle = 0.0f;
    float distanceCm = 0.0f;
    float varAngle = 0.0f;
    float varDistance = 0.0f;
    float covAngleDistance = 0.0f;
    float residualVariance = 0.0f;
    uint8_t sensorsUsed = 0;
    uint8_t iterations = 0;
};

// PWS 6.2.2: predicted reading of one sensor, K / L^2 times the horizontal and vertical Gaussian.
float predict_sensor(uint8_t sensor, float angle, float distanceCm, const IRFitConfig& cfg);

// PWS 6.1: the strongest sensor gives the direction, the inverse-square law the distance.
BallFit estimate_strongest_sensor(const uint16_t* frame, const IRFitConfig& cfg);

// PWS 6.2: Levenberg-Marquardt over every unsaturated sensor.
BallFit fit_ball(const uint16_t* frame, const IRFitConfig& cfg, const BallGuess* guess = nullptr);

#endif
