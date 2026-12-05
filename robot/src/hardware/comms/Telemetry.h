#ifndef BUCKY_TELEMETRY_H
#define BUCKY_TELEMETRY_H

#include <Print.h>

#include <hardware/io/serial/SerialPort.h>

class Compass;
class Motors;
class Sonar;
class IRRing;
class LineSensor;
class EKF;

struct TelemetrySources {
    Compass* compass = nullptr;
    Motors* motors = nullptr;
    Sonar* sonar = nullptr;
    IRRing* irRing = nullptr;
    LineSensor* line = nullptr;
    EKF* ekf = nullptr;
};

class Telemetry {
public:
    static constexpr uint8_t PROTOCOL_VERSION = 1;
    static constexpr uint8_t MAX_LINKS = 2;

    void begin(const char* boardName, const TelemetrySources& sources);

    bool addLink(SerialPort& port, uint16_t periodMs);

    void setRawLogOutput(Print& out) { rawOut = &out; }
    void setLogBlocking(const bool on) { blockingRaw = on; }

    Print& logSink() { return sink; }

    void tick();

    [[nodiscard]] uint32_t droppedFrames() const { return drops; }

private:
    static constexpr size_t FRAME_SIZE = 640;
    static constexpr size_t LOG_LINE_SIZE = 160;

    struct Link {
        SerialPort* port;
        uint16_t periodMs;
        uint32_t lastSend;
        uint32_t seq;
        bool up;
    };

    class LogSink final : public Print {
    public:
        explicit LogSink(Telemetry& owner) : owner(owner) {}

        using Print::write;
        size_t write(const uint8_t* data, size_t len) override;
        size_t write(uint8_t b) override { return write(&b, 1); }
        int availableForWrite() override { return LOG_LINE_SIZE; }

    private:
        Telemetry& owner;
        char line[LOG_LINE_SIZE] = {};
        size_t len = 0;

        void flushLine();
    };

    void sendHello(Link& link);
    void sendState(Link& link);
    void sendLog(const char* text, size_t len);
    void writeRaw(const uint8_t* data, size_t len);
    bool send(Link& link, const char* data, size_t len);
    [[nodiscard]] bool anyLinkUp() const;
    [[nodiscard]] bool rawIsUpLink() const;

    const char* board = "";
    TelemetrySources src;
    Link links[MAX_LINKS] = {};
    uint8_t linkCount = 0;

    Print* rawOut = nullptr;
    bool blockingRaw = false;
    LogSink sink{*this};

    uint32_t drops = 0;
};

#endif
