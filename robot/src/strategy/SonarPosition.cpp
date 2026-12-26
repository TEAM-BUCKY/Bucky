#include "SonarPosition.h"

#include <cmath>

#include <helpers/constants.h>

namespace
{
    bool is_close(const float sum, const float expected, const float tolerance)
    {
        return fabsf(sum - expected) <= tolerance;
    }
}

float heading_correction(const float psi, const SonarGeometry& geometry)
{
    return fabsf(psi) > geometry.beamHalfAngleRad ? cosf(psi) : 1.0f;
}

SonarPosition compute_sonar_position(const float distance[SONAR_SIDES], const bool valid[SONAR_SIDES],
                                     const float psi, const SonarGeometry& geometry)
{
    SonarPosition position;
    const float c = heading_correction(psi, geometry);
    const auto toCentre = [&](const SonarSide side) { return (distance[side] + geometry.mountRadiusCm) * c; };

    position.x = toCentre(SONAR_LEFT);
    const float width = position.x + toCentre(SONAR_RIGHT);
    position.xValid = valid[SONAR_LEFT] && valid[SONAR_RIGHT]
        && is_close(width, ARENA_WIDTH_CM, geometry.sumToleranceCm);

    position.y = toCentre(SONAR_BACK);
    if (!valid[SONAR_BACK] || !valid[SONAR_FRONT]) return position;

    const float length = position.y + toCentre(SONAR_FRONT);
    position.yValid = is_close(length, ARENA_LENGTH_CM, geometry.sumToleranceCm);
    if (position.yValid || !geometry.seesGoals) return position;

    // Only with both goals in view is it certain that the rear sonar measured a goal.
    const float betweenGoals = ARENA_LENGTH_CM - 2.0f * GOAL_BACK_OFFSET_CM;
    if (!is_close(length, betweenGoals, geometry.sumToleranceCm)) return position;
    position.y += GOAL_BACK_OFFSET_CM;
    position.yValid = true;
    return position;
}

Geometry::Point locate_opponent(const SonarSide side, const float distance, const float psi,
                                const Geometry::Point robot, const SonarGeometry& geometry)
{
    const float bearing = psi + 0.5f * PI_F * static_cast<float>(side);
    const Geometry::Point offset = Geometry::fromBearing(bearing, distance + geometry.mountRadiusCm);
    return {robot.x + offset.x, robot.y + offset.y};
}
