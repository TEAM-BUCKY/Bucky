#pragma once

#include <array>
#include <cmath>
#include <cstdint>

#include "core/world.h"
#include "devices/ir_frontend.h"
#include "hardware/io/encoder/Encoder.h"
#include "hardware/sensors/gport/GPort.h"
#include "hardware/sensors/pos/Sonar.h"
#include "io/io.h"

namespace sim {

class Lis2mdl final : public Device, public io::I2cDevice {
public:
    std::array<int16_t, 3> field{};
    bool is_present = true;

    uint8_t address() const override { return 0x1E; }
    bool present() const override { return is_present; }
    void reset() override;
    void write_reg(uint8_t reg, uint8_t value) override;
    void read_regs(uint8_t reg, uint8_t* out, size_t n) override;
    const std::array<uint8_t, 128>& regs() const { return regs_; }
    uint32_t samples_latched() const { return latched_; }

private:
    void latch();
    std::array<uint8_t, 128> regs_{};
    uint64_t mode_start_ = 0;
    uint64_t last_index_ = 0;
    uint32_t latched_ = 0;
};

class Lsm303Acc final : public Device, public io::I2cDevice {
public:
    std::array<int16_t, 3> raw{};
    bool is_present = true;

    uint8_t address() const override { return 0x19; }
    bool present() const override { return is_present; }
    void reset() override;
    void write_reg(uint8_t reg, uint8_t value) override;
    void read_regs(uint8_t reg, uint8_t* out, size_t n) override;
    const std::array<uint8_t, 128>& regs() const { return regs_; }

private:
    std::array<uint8_t, 128> regs_{};
};

class GPortBoard final : public Device {
public:
    GPortBoard(const GPortHardware& hw, GSensorKind kind);

    std::array<std::array<uint16_t, 16>, 4> values{};
    std::array<LineColor, 4> led_order{LineColor::Red, LineColor::Green, LineColor::Blue, LineColor::Dark};
    bool is_present = true;
    bool ir_physical = false;
    IrFrontEnd ir;

    void reset() override;
    void sync(uint64_t now) override;

    GSensorKind kind() const { return kind_; }
    uint32_t frame_length() const { return kind_ == GSensorKind::Line ? 64 : 16; }
    uint32_t mux() const { return mux_; }
    uint64_t samples() const { return samples_; }
    uint64_t resets() const { return resets_; }
    void skip_step() { advance_mux(); }

private:
    void on_rise(uint64_t gen);
    void on_fall(uint64_t gen);
    void advance_mux();
    uint16_t current_value();

    const GPortHardware& hw_;
    GSensorKind kind_;
    uint32_t mux_ = 0;
    bool scheduled_ = false;
    uint64_t gen_ = 0;
    uint64_t samples_ = 0;
    uint64_t resets_ = 0;
};

class SonarArray final : public Device {
public:
    explicit SonarArray(const SonarPins& pins);

    std::array<double, SONAR_COUNT> echo_us{NAN, NAN, NAN, NAN};
    double latency_us = 200.0;
    uint64_t pings() const { return pings_; }
    void reset() override;

private:
    void on_trigger(int level);
    SonarPins pins_;
    uint64_t rise_ns_ = 0;
    bool high_ = false;
    uint64_t pings_ = 0;
};

class EncoderPlant final : public Device {
public:
    explicit EncoderPlant(const EncoderPins (&pins)[3]);

    std::array<double, 3> rate{};
    void reset() override;
    void integrate(uint64_t t0, uint64_t t1) override;
    std::array<int64_t, 3> total_ticks() const { return total_; }

private:
    std::array<TIM_TypeDef*, 3> tims_{};
    std::array<double, 3> frac_{};
    std::array<int64_t, 3> total_{};
};

class PwmProbe final : public Device {
public:
    static constexpr int PADS = 7;

    PwmProbe(const PinName (&pads)[PADS]);
    void reset() override;
    void integrate(uint64_t t0, uint64_t t1) override;

    double duty_now(int i) const;
    std::array<double, PADS> take_average();
    std::array<double, PADS> take_max();

private:
    std::array<PinName, PADS> pads_{};
    std::array<double, PADS> acc_{};
    std::array<double, PADS> max_{};
    double span_ = 0;
};

struct Devices {
    Lis2mdl compass;
    Lsm303Acc accel;
    GPortBoard gport1;
    GPortBoard gport2;
    SonarArray sonar;
    EncoderPlant encoders;
    PwmProbe pwm;
};

Devices& devices();

}
