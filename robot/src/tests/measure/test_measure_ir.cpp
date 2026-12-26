#include <tests/tests.h>

#include "measure.h"

constexpr int IR_SAMPLES = 100;

// PWS 6.2: baseline and noise without a ball, K and sigma with a ball at known places.
void testMeasureIR(const TestContext& ctx) {
    DBG_PRINTLN("=== Meting IR: leg de bal op een bekende plek, of haal hem weg ===");
    if (ctx.irPort == nullptr) {
        DBG_PRINTLN("Geen G-poort voor de IR-ring.");
        return;
    }

    uint16_t frame[GPort::SENSORS];
    uint32_t lastSeq = ctx.irPort->frameSequence();
    while (true) {
        for (int i = 0; i < IR_SAMPLES;) {
            if (!ctx.irPort->hasNewFrame(lastSeq) || !ctx.irPort->readIR(frame)) {
                delay(1);
                continue;
            }
            lastSeq = ctx.irPort->frameSequence();
            measure::begin_line("ir");
            measure::print_value(static_cast<float>(micros()), 0);
            for (uint8_t s = 0; s < IRConfig{}.sensors; s++) measure::print_value(frame[s], 0);
            measure::end_line();
            i++;
        }
        measure::end_series("ir");
        delay(2000);
    }
}
