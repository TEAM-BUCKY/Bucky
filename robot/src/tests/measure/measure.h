#ifndef BUCKY_MEASURE_H
#define BUCKY_MEASURE_H

#include <Arduino.h>
#include <debug.h>

#include <hardware/motor/Motors.h>
#include <hardware/sensors/Button.h>

// Lines for simulation/backend/scripts/pws.py meet: "MEET;<type>;<values>", a series ends with "MEET;<type>;einde".
namespace measure
{
    inline void begin_line(const char* type)
    {
        DBG_PRINT("MEET;");
        DBG_PRINT(type);
    }

    inline void print_value(const float value, const int decimals)
    {
        DBG_PRINT(';');
        DBG_PRINT(value, decimals);
    }

    inline void end_line() { DBG_PRINTLN(); }

    inline void end_series(const char* type)
    {
        begin_line(type);
        DBG_PRINTLN(";einde");
    }

    inline void wait_for_button(const char* what)
    {
        DBG_PRINT("Druk op knop 1: ");
        DBG_PRINTLN(what);
        (void)button1.pressed();
        while (!button1.pressed()) delay(5);
        delay(1000);
    }

    inline void run_motors(Motors& motors, const uint32_t durationMs)
    {
        const uint32_t start = millis();
        while (millis() - start < durationMs) {
            motors.syncUpdateAllMotors();
            delay(2);
        }
    }

    inline void stop_motors(Motors& motors)
    {
        motors.driveMotorsDirect(0.0f, 0.0f, 0.0f);
        motors.syncUpdateAllMotors();
    }
}

#endif
