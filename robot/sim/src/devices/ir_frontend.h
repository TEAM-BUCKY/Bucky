#pragma once

#include <array>
#include <cstdint>
#include <random>

namespace sim {

struct IrBurstParams {
    double period_s = 833.333e-6;
    double period_ppm = 0.0;
    double jitter_s = 5e-6;
    int pulses = 8;
    double on_s = 12e-6;
    double off_s = 12e-6;

    double length_s() const { return pulses * (on_s + off_s) - off_s; }
};

struct IrFrontEndParams {
    double gain_v_per_a = 1.207e5;
    double i_sat_a = 3.5 / 220e3;
    double tau_bp_s = 7.92e-6;
    int envelope_order = 1;
    double tau_hold_s = 10e-3;
    double reset_width_s = 0.7e-6;
    double vref = 3.3;
    double noise_v = 10e-6;
    double adc_noise_lsb = 0.0;
};

class IrFrontEnd {
public:
    static constexpr int CHANNELS = 16;

    IrBurstParams burst;
    IrFrontEndParams params;
    std::array<double, CHANNELS> i_ambient{};
    std::array<double, CHANNELS> offset_v{};

    void seed(uint64_t s) { seed_ = s; }
    void reset(uint64_t now_ns);
    void set_drive(uint64_t now_ns, const std::array<double, CHANNELS>& i_on_a);
    void on_reset_pulse(uint64_t now_ns);
    uint16_t sample(uint64_t now_ns, uint32_t channel);

    const std::array<double, CHANNELS>& drive() const { return i_on_; }
    std::array<double, CHANNELS> hold_v() const { return v_; }
    std::array<double, CHANNELS> peek(uint64_t t_ns) const;
    uint64_t bursts() const { return n_; }
    double last_burst_start_s() const { return s_cur_; }
    double next_burst_start_s() const { return s_next_; }
    double amplitude(int k) const;

private:
    void catch_up(double t);
    void advance(double t0, double t1);
    double draw_next();
    double uniform();
    double normal();
    double envelope(double u) const;

    std::array<double, CHANNELS> i_on_{};
    std::array<double, CHANNELS> v_{};
    double t_last_ = 0.0;
    double blank_until_ = -1.0;
    double s_cur_ = -1e300;
    double s_next_ = 0.0;
    double phase_ = 0.0;
    uint64_t n_ = 0;
    uint64_t seed_ = 0;
    std::mt19937_64 rng_;
};

}
