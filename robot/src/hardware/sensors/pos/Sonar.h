#ifndef BUCKY_SONAR_H
#define BUCKY_SONAR_H

#include <hardware/io/gpio/gpio.h>

static constexpr int SONAR_COUNT = 4;
static constexpr uint32_t SONAR_TIMEOUT_US = 20000;

struct SonarPins {
    PinName trigPin = NC;
    PinName echoPins[SONAR_COUNT] = {NC, NC, NC, NC};
};

struct SonarReading {
    float distance[SONAR_COUNT] = {};
    bool  valid[SONAR_COUNT] = {};
};

class Sonar {
        GpioPin trigGpio = {nullptr, 0};

        uint32_t trigStart = 0;
        bool reading = false;
        bool echoTaken[SONAR_COUNT] = {};
        SonarReading lastReading = {};

    public:
        void begin(const SonarPins& pins);

        void startRead();
        bool isReadComplete() const;
        SonarReading processRead();
        bool takeEcho(uint8_t sensor, float& distanceCm);
        [[nodiscard]] const SonarReading& last() const { return lastReading; }

        SonarReading read();
};

#endif
