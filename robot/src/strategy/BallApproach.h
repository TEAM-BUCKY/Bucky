#ifndef BUCKY_BALLAPPROACH_H
#define BUCKY_BALLAPPROACH_H

#include <helpers/math/Geometry.h>

constexpr float BEHIND_BALL_CM = 12.0f;

// PWS 5.1.2: point A on the bisector of BO and BC, at the mean of both lengths from the ball.
// Robot at the origin, x right, y towards the opponent's goal.
inline Geometry::Point find_approach_point(const Geometry::Point ball, const float behindCm = BEHIND_BALL_CM)
{
    const float ballDistance = Geometry::length(ball);
    const Geometry::Point behind = {ball.x, ball.y - behindCm};
    if (ballDistance < 1e-3f) return behind;

    Geometry::Point direction = {-ball.x / ballDistance, -ball.y / ballDistance - 1.0f};
    float norm = Geometry::length(direction);
    if (norm < 1e-3f) {
        direction = {1.0f, 0.0f};
        norm = 1.0f;
    }
    const float reach = 0.5f * (ballDistance + behindCm) / norm;
    return {ball.x + reach * direction.x, ball.y + reach * direction.y};
}

#endif
