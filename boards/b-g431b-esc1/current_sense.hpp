// Phase-current and auxiliary analog acquisition.
//
// OPAMP1..3 run as PGAs (gain 16, inverting input biased through VINM0).
// ADC1 and ADC2 sample the three phases as injected conversions, triggered
// by TIM1_TRGO (= OC4REF) once per PWM period near the counter peak:
//   ADC1: U (IN3) then W (IN12)      ADC2: V (IN3)
// When the sequence completes, the ADC1_2 interrupt hands the raw counts to
// the registered callback.
//
// Bus voltage and temperature are read on demand as ADC1 regular conversions.
//
// Reference: MCSDK r3_2_g4xx_pwm_curr_fdbk.c and the generated MX_ADCx_Init()
// / MX_OPAMPx_Init(). Simplified: fixed channels per phase, no dynamic
// switching of the OPAMP3 output.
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
enum class Aux : std::uint8_t { BusVoltage = 1, Temperature = 5 };
std::uint16_t read_aux(Aux channel);

}  // namespace board::current_sense
