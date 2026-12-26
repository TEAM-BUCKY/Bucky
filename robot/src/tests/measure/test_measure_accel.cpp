#include <tests/tests.h>

#include "measure.h"

constexpr int ACCEL_SAMPLES = 1000;

// PWS 8.2.2: offset and noise of the accelerometer, standing still at 200 Hz.
void testMeasureAccel(const TestContext& ctx) {
    DBG_PRINTLN("=== Meting versnelling: laat de robot stilstaan ===");

    while (true) {
        for (int i = 0; i < ACCEL_SAMPLES; i++) {
            float ax = 0, ay = 0, az = 0;
            if (ctx.accel.read(ax, ay, az)) {
                measure::begin_line("versnelling");
                measure::print_value(1000.0f * ax, 2);
                measure::print_value(1000.0f * ay, 2);
                measure::print_value(1000.0f * az, 2);
                measure::end_line();
            }
            delay(5);
        }
        measure::end_series("versnelling");
        delay(2000);
    }
}
