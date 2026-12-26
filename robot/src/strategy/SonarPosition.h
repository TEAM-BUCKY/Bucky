#ifndef BUCKY_SONARPOSITION_H
#define BUCKY_SONARPOSITION_H

#include <cstdint>

#include <helpers/math/Geometry.h>

// PWS 7.2: origin in the rear left corner of the arena, x right, y towards the opponent's goal.
constexpr float ARENA_WIDTH_CM = 182.0f;
constexpr float ARENA_LENGTH_CM = 243.0f;
constexpr float GOAL_LEFT_CM = 68.5f;
constexpr float GOAL_RIGHT_CM = 113.5f;
constexpr float GOAL_BACK_OFFSET_CM = 22.5f;

enum SonarSide : uint8_t { SONAR_FRONT, SONAR_RIGHT, SONAR_BACK, SONAR_LEFT, SONAR_SIDES };

struct SonarGeometry {
    float mountRadiusCm = 11.0f;
    float beamHalfAngleRad = 0.1309f;
    float sumToleranceCm = 10.0f;
    bool seesGoals = false;
};

struct SonarPosition {
    float x = 0.0f;
    float y = 0.0f;
    bool xValid = false;
    bool yValid = false;
};

// cos(psi) outside the beam's half angle, 1 inside it.
float heading_correction(float psi, const SonarGeometry& geometry);

SonarPosition compute_sonar_position(const float distance[SONAR_SIDES], const bool valid[SONAR_SIDES],
                                     float psi, const SonarGeometry& geometry);

Geometry::Point locate_opponent(SonarSide side, float distance, float psi, Geometry::Point robot,
                                const SonarGeometry& geometry);

#endif
