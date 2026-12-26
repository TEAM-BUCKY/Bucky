#include "HeadingFilter.h"

#include <helpers/math/Math.h>

void HeadingFilter::init(const float psi, const float initialVariance)
{
    heading = Math::wrapRadians(psi);
    variance = initialVariance;
    lastD2 = 0.0f;
}

void HeadingFilter::predict(const float dt)
{
    variance += cfg.processVariance * dt;
}

void HeadingFilter::update(const float measuredPsi)
{
    const float innovation = Math::wrapRadians(measuredPsi - heading);
    const float s = variance + cfg.compassVariance;
    const float gain = variance / s;
    lastD2 = innovation * innovation / s;
    heading = Math::wrapRadians(heading + gain * innovation);
    variance *= 1.0f - gain;
}
