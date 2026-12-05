#include <tests/tests.h>
#include <debug.h>
#include <Arduino.h>

void testDriveForward(const TestContext& ctx) {
    DBG_PRINTLN("=== Drive Forward Test ===");

    ctx.motorDriver.driveDegrees(0, 0.5f, 0);

    while (true) {
        ctx.motorDriver.syncUpdateAllMotors();
        delay(5);
    }
}
