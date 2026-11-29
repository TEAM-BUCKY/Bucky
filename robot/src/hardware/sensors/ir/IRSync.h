#ifndef BUCKY_IRSYNC_H
#define BUCKY_IRSYNC_H

#include <cstdint>

struct IRSyncConfig {
    uint32_t burstLen = 200;        // 8 × 25 µs
    uint32_t tBallMin = 600;
    uint32_t tBallMax = 1000;
    uint32_t detLatency = 35;
    int32_t readOffset = 10;
    uint32_t clrRecover = 20;
    uint32_t resetGapMin = 50;
    uint8_t redetectEvery = 8;
    float fitForget = 0.95f;
    uint32_t lockTol = 15;
    uint8_t acquireTimeouts = 3;
    uint32_t fallbackWait = 1750;
    uint32_t fallbackDither = 850;
    uint8_t fallbackRetryEvery = 10;
};

enum class IrMode : uint8_t {
    Acquire,
    Locked,
    Detect,
    Fallback,
};

enum class IrActionKind : uint8_t {
    Park,
    Scan,
};

struct IrAction {
    IrActionKind kind = IrActionKind::Park;
    uint32_t at = 0;
    uint32_t timeout = 0;
    uint8_t channel = 0;
};

struct IrFrameInfo {
    uint32_t tBurst = 0;
    uint16_t validMask = 0;
    IrMode mode = IrMode::Acquire;
    bool skipped = false;
};

class IRSync {
public:
    explicit IRSync(const IRSyncConfig& config = {}) : cfg(config) {}

    IrAction start();

    IrAction onJump(uint32_t tJump);
    IrAction onTimeout(uint32_t now);

    IrAction onFrameDone(uint32_t tResetFall, bool ballVisible = true);

    void setStrongest(const uint8_t channel) { strongest = channel & 15U; }

    void seed(const uint32_t s) { rng = s != 0 ? s : 1U; }

    [[nodiscard]] IrMode mode() const { return state; }
    [[nodiscard]] bool locked() const { return state == IrMode::Locked || state == IrMode::Detect; }
    [[nodiscard]] uint32_t period() const { return static_cast<uint32_t>(fitSlope + 0.5); }
    [[nodiscard]] const IrFrameInfo& frame() const { return info; }
    [[nodiscard]] const IRSyncConfig& config() const { return cfg; }
    [[nodiscard]] uint32_t relocks() const { return relockCount; }

private:
    static int32_t diff(const uint32_t a, const uint32_t b) { return static_cast<int32_t>(a - b); }

    IrAction park(uint8_t channel);
    IrAction scanAfter(uint32_t tStart, uint8_t first, IrMode frameMode, bool skipped);
    IrAction fallbackScan(uint32_t tResetFall);
    uint32_t nextRandom();

    // Burst start(n) = anchor + fitIntercept + fitSlope · n: weighted least squares over all detections.
    void fitReset(uint32_t tFirst, uint32_t tSecond, int32_t periods);
    void fitAdd(int32_t n, uint32_t t);
    void fitSolve();
    void fitRebase();
    [[nodiscard]] double fitTime(const int32_t n) const { return fitIntercept + fitSlope * n; }
    [[nodiscard]] uint32_t predictStart(const int32_t n) const
    {
        return anchor + static_cast<uint32_t>(static_cast<int32_t>(fitTime(n) + 0.5));
    }

    IRSyncConfig cfg;
    IrMode state = IrMode::Acquire;
    IrFrameInfo info;

    uint8_t strongest = 0;
    uint8_t parkedOn = 0;
    bool fallbackDetecting = false;

    bool havePrev = false;
    uint32_t prevStart = 0;

    uint32_t anchor = 0;
    double sw = 0, sn = 0, st = 0, snn = 0, snt = 0;
    double fitIntercept = 0.0, fitSlope = 0.0;
    int32_t lastIndex = 0;
    int32_t firstDetectIndex = 0;
    int32_t lastDetectIndex = 0;

    uint8_t sinceDetect = 0;
    uint8_t timeouts = 0;
    uint8_t fallbackScans = 0;
    uint32_t relockCount = 0;
    uint32_t rng = 0x9E3779B9U;
};

#endif // BUCKY_IRSYNC_H
