#include <tests/tests.h>

#include "measure.h"

constexpr int SONAR_SAMPLES = 100;
constexpr uint32_t SONAR_INTERVAL_MS = 60;

// PWS 8.2.2: 100 readings at a known distance give sigma_0.
void testMeasureSonar(const TestContext& ctx) {
    DBG_PRINTLN("=== Meting sonar: zet de robot stil op een bekende afstand ===");
    DBG_DENY(DEBUG_SUBJ_POSITION);

    while (true) {
        for (int i = 0; i < SONAR_SAMPLES; i++) {
            const uint32_t start = millis();
            const auto [distance, valid] = ctx.sonar.read();
            measure::begin_line("sonar");
            for (int s = 0; s < SONAR_COUNT; s++)
                measure::print_value(valid[s] ? distance[s] : -1.0f, 2);
            measure::end_line();
            while (millis() - start < SONAR_INTERVAL_MS) delay(1);
        }
        measure::end_series("sonar");
        delay(2000);
    }
}
