#include <tests/tests.h>

#include "measure.h"

constexpr int COMPASS_SAMPLES = 200;
constexpr uint32_t COMPASS_INTERVAL_MS = 20;
constexpr float COMPASS_MOTOR_SPEED = 0.4f;

static void measure_compass(const TestContext& ctx, const char* type) {
    for (int i = 0; i < COMPASS_SAMPLES; i++) {
        if (ctx.compass.update()) {
            measure::begin_line(type);
            measure::print_value(ctx.compass.getHeading(), 3);
            measure::print_value(ctx.compass.getRawX(), 0);
            measure::print_value(ctx.compass.getRawY(), 0);
            measure::end_line();
        }
        measure::run_motors(ctx.motorDriver, COMPASS_INTERVAL_MS);
    }
    measure::end_series(type);
}

// PWS 8.2.1: 200 readings standing still, with the motors off and running, give r_psi.
void testMeasureCompass(const TestContext& ctx) {
    DBG_PRINTLN("=== Meting kompas: zet de robot op een blok, wielen VRIJ van de grond ===");

    while (true) {
        measure_compass(ctx, "kompas_uit");
        measure::wait_for_button("wielen gaan draaien");
        ctx.motorDriver.driveMotorsDirect(COMPASS_MOTOR_SPEED, COMPASS_MOTOR_SPEED, COMPASS_MOTOR_SPEED);
        measure::run_motors(ctx.motorDriver, 1000);
        measure_compass(ctx, "kompas_aan");
        measure::stop_motors(ctx.motorDriver);
        measure::wait_for_button("opnieuw meten");
    }
}
