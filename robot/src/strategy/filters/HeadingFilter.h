#ifndef BUCKY_HEADINGFILTER_H
#define BUCKY_HEADINGFILTER_H

struct HeadingFilterConfig {
    float processVariance = 0.5f;
    float compassVariance = 0.0004f;
};

// PWS 8.2.1: one-state Kalman filter, the heading is assumed constant.
class HeadingFilter
{
    HeadingFilterConfig cfg;
    float heading = 0.0f;
    float variance = 0.0f;
    float lastD2 = 0.0f;

public:
    explicit HeadingFilter(const HeadingFilterConfig& config = {}) : cfg(config) {}

    void init(float psi, float initialVariance);
    void predict(float dt);
    void update(float measuredPsi);

    [[nodiscard]] float getHeading() const { return heading; }
    [[nodiscard]] float getVariance() const { return variance; }
    [[nodiscard]] float getLastD2() const { return lastD2; }
};

#endif
