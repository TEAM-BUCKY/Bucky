#include <tests/tests.h>
#include <strategy/filters/StateEstimator.h>

#include "measure.h"

constexpr int TIMING_SAMPLES = 500;

template <typename Step>
static void measure_step(const char* name, Step step) {
    uint32_t total = 0, worst = 0;
    for (int i = 0; i < TIMING_SAMPLES; i++) {
        const uint32_t start = micros();
        step(i);
        const uint32_t took = micros() - start;
        total += took;
        worst = max(worst, took);
    }
    measure::begin_line("rekentijd");
    DBG_PRINT(';');
    DBG_PRINT(name);
    measure::print_value(static_cast<float>(total) / TIMING_SAMPLES, 2);
    measure::print_value(static_cast<float>(worst), 0);
    measure::end_line();
}

static void fill_frame(uint16_t* frame, const float angle, const float distance, const IRFitConfig& cfg) {
    for (uint8_t s = 0; s < cfg.sensors; s++)
        frame[s] = static_cast<uint16_t>(cfg.baselineCode + predict_sensor(s, angle, distance, cfg));
}

// PWS 8.3: do the fit and the filters fit in the 833 us between two IR cycles?
void testMeasureTiming(const TestContext&) {
    DBG_PRINTLN("=== Meting rekentijd ===");

    while (true) {
        const StateEstimatorConfig config;
        StateEstimator estimator(config);
        estimator.init(91.0f, 121.5f, 0.0f);
        uint16_t frames[8][GPort::SENSORS] = {};
        for (int i = 0; i < 8; i++)
            fill_frame(frames[i], 0.4f + 0.01f * static_cast<float>(i), 45.0f + static_cast<float>(i), config.ir);
        volatile float sink = 0.0f;

        measure_step("fit", [&](const int i) { sink = fit_ball(frames[i % 8], config.ir).distanceCm; });
        measure_step("fit_en_balfilter", [&](const int i) { estimator.updateIR(frames[i % 8], 833e-6f); });
        measure_step("positie_voorspellen", [&](const int) { estimator.updateAccelerometer(0.01f, 0.02f, 0.005f); });
        measure_step("positie_sonar", [&](const int) { estimator.updateSonar(SONAR_LEFT, 80.0f); });
        measure_step("kompas", [&](const int) { estimator.updateCompass(0.01f, 0.02f); });
        measure::end_series("rekentijd");
        delay(3000);
    }
}
