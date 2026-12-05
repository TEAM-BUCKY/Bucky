#pragma once

#include <cstdint>
#include <functional>
#include <string>

#include <Arduino.h>

namespace sim::io {

constexpr uint32_t PORT_COUNT = 9;

inline PinName pad(const PinName p) { return static_cast<PinName>(p & PNAME_MASK); }

GPIO_TypeDef* port(uint32_t index);
int port_index(const volatile void* reg_in_port);

enum PinMode : uint32_t { MODE_INPUT = 0, MODE_OUTPUT = 1, MODE_AF = 2, MODE_ANALOG = 3 };
uint32_t pin_mode(PinName p);
uint32_t pin_af(PinName p);
int odr_level(PinName p);
int input_level(PinName p);

void set_input(PinName p, int level);

using OutputListener = std::function<void(int level)>;
void on_output(PinName p, OutputListener cb);

void on_input_edge(PinName p, OutputListener cb);

void exti_edge(uint32_t port, uint32_t line, bool rising);

constexpr uint64_t TIMER_CLOCK_HZ = 250'000'000;
constexpr uint64_t LPTIM_CLOCK_HZ = 250'000'000;

struct Waveform {
    bool timer = false;
    uint64_t period_ns = 0;
    double duty = 0.0;
    int static_level = 0;
    TIM_TypeDef* tim = nullptr;
    LPTIM_TypeDef* lptim = nullptr;
    uint8_t channel = 0;
};
Waveform pad_waveform(PinName p);

int adc_trigger_id(const Waveform& w);

bool adc_trigger(ADC_TypeDef* adc, int trigger_id, bool rising, PinName pin, uint16_t value);

class I2cDevice {
public:
    virtual ~I2cDevice() = default;
    virtual uint8_t address() const = 0;
    virtual bool present() const { return true; }
    virtual void write_reg(uint8_t reg, uint8_t value) = 0;
    virtual void read_regs(uint8_t reg, uint8_t* out, size_t n) = 0;
};
void i2c_attach(I2C_TypeDef* bus, I2cDevice* dev);

std::string& usb_tx();
std::string& usb_rx();
bool& usb_connected();
std::string& uart_tx(USART_TypeDef* u);
std::string& uart_rx(USART_TypeDef* u);

void set_analog(uint32_t pin, uint16_t value);
uint16_t analog(uint32_t pin);

}
