#include <tests/tests.h>
#include <strategy/SonarPosition.h>

#include "measure.h"

constexpr int DIRECTION_COUNT = 8;
constexpr int DIRECTION_PINGS = 10;
constexpr float DIRECTION_SPEED = 0.3f;
constexpr uint32_t DIRECTION_DRIVE_MS = 600;

static void print_standstill(const TestContext& ctx) {
    float sum[SONAR_COUNT] = {};
    int count[SONAR_COUNT] = {};
    for (int i = 0; i < DIRECTION_PINGS; i++) {
        const auto [distance, valid] = ctx.sonar.read();
        for (int s = 0; s < SONAR_COUNT; s++) {
            if (!valid[s]) continue;
            sum[s] += distance[s];
            count[s]++;
        }
        delay(60);
    }
    for (int s = 0; s < SONAR_COUNT; s++)
        measure::print_value(count[s] > 0 ? sum[s] / static_cast<float>(count[s]) : -1.0f, 2);
    ctx.compass.update();
    measure::print_value(ctx.compass.getOffset(), 2);
}

// PWS 4: drive in 8 directions, the sonars measure where the robot really went.
void testMeasureDirection(const TestContext& ctx) {
    DBG_PRINTLN("=== Meting rijrichting: robot midden op het veld, voorkant naar het doel ===");
    DBG_DENY(DEBUG_SUBJ_POSITION);
    DBG_DENY(DEBUG_SUBJ_MOTOR);
    ctx.compass.update();
    ctx.compass.reset();

    while (true) {
        for (int i = 0; i < DIRECTION_COUNT; i++) {
            const float direction = 360.0f * static_cast<float>(i) / DIRECTION_COUNT;
            DBG_PRINT("Richting ");
            DBG_PRINTLN(direction, 0);
            measure::wait_for_button("de robot gaat RIJDEN");

            measure::begin_line("richting");
            measure::print_value(direction, 1);
            print_standstill(ctx);
            ctx.motorDriver.driveDegrees(direction, DIRECTION_SPEED, 0.0f);
            measure::run_motors(ctx.motorDriver, DIRECTION_DRIVE_MS);
            measure::stop_motors(ctx.motorDriver);
            delay(700);
            print_standstill(ctx);
            measure::end_line();
        }
        measure::end_series("richting");
    }
}
