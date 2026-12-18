// Phase currents: OPAMP PGA -> ADC injected conversions triggered by TIM1.
// Reference: MCSDK r3_2_g4xx_pwm_curr_fdbk.c
#pragma once

#include <cstdint>

namespace board::current_sense {

struct PhaseRaw {
    std::uint16_t u;
    std::uint16_t v;
    std::uint16_t w;
};

using SampleCallback = void (*)(const PhaseRaw&);

// Call after pwm::init(): the PWM timer provides the trigger.
void init(SampleCallback on_sample);

// Blocking ADC1 regular conversion of an auxiliary channel.
enum class Aux : std::uint8_t { BusVoltage = 1, Temperature = 5, Potentiometer = 11, VrefInt = 18 };

// Analog supply (VDDA = ADC reference) from the internal reference, in volts.
float read_vdda();
std::uint16_t read_aux(Aux channel);

}  // namespace board::current_sense
