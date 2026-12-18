// Conversions from raw ADC counts to physical units.
//
// Hardware independent: the board passes its constants in, so this header can
// be unit-tested on a PC.
#pragma once

#include <cstdint>

namespace mc {

// Volts per ADC count.
constexpr float volts_per_count(float vref, int full_scale) { return vref / static_cast<float>(full_scale); }

// Low-side shunt current sensing with a bias offset.
//
// The amplifier output falls when current flows into the motor phase, so the
// current is (offset - raw) * scale. Same sign convention as MCSDK
// (r3_2_g4xx_pwm_curr_fdbk.c): positive = current flowing into the motor.
class ShuntCurrentScale {
public:
    constexpr ShuntCurrentScale(float vref, int full_scale, float shunt_ohm, float gain)
        : amps_per_count_(volts_per_count(vref, full_scale) / (shunt_ohm * gain)) {}

    constexpr float amps_per_count() const { return amps_per_count_; }

    constexpr float to_amps(std::int32_t raw, std::int32_t offset) const {
        return static_cast<float>(offset - raw) * amps_per_count_;
    }

    // Largest current that can be read in either direction from a given offset.
    constexpr float max_readable_amps(std::int32_t offset) const {
        return static_cast<float>(offset) * amps_per_count_;
    }

private:
    float amps_per_count_;
};

// Resistor-divider voltage measurement (e.g. DC bus).
class DividerVoltageScale {
public:
    constexpr DividerVoltageScale(float vref, int full_scale, float divider_ratio)
        : volts_per_count_(volts_per_count(vref, full_scale) / divider_ratio) {}

    constexpr float to_volts(std::int32_t raw) const { return static_cast<float>(raw) * volts_per_count_; }

private:
    float volts_per_count_;
};

// Linear temperature sensor: V = v0 + slope * (T - t0).
class LinearTemperatureScale {
public:
    constexpr LinearTemperatureScale(float vref, int full_scale, float v0, float t0, float slope)
        : volts_per_count_(volts_per_count(vref, full_scale)), v0_(v0), t0_(t0), slope_(slope) {}

    constexpr float to_celsius(std::int32_t raw) const {
        return t0_ + (static_cast<float>(raw) * volts_per_count_ - v0_) / slope_;
    }

private:
    float volts_per_count_;
    float v0_;
    float t0_;
    float slope_;
};

}  // namespace mc
