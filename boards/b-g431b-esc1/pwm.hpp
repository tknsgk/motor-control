// Three-phase complementary PWM on TIM1.
//
// Center-aligned at board::kPwmHz with hardware dead time. TIM1 also triggers
// the current-sense ADC conversions through channel 4 (see current_sense.cpp),
// so the timer keeps running even while the outputs are disabled.
//
// Reference: MCSDK r3_2_g4xx_pwm_curr_fdbk.c and the generated MX_TIM1_Init().
#pragma once

#include <cstdint>

namespace board::pwm {

void init();  // configure and start the timer, outputs disabled

// Outputs on/off (TIM1 main output enable). Off drives all gates low.
void enable_outputs();
void disable_outputs();
bool outputs_enabled();

// Duty cycle per phase in timer ticks, 0..kPwmArr. kPwmArr / 2 = 50 %.
void set_duty_ticks(std::uint16_t u, std::uint16_t v, std::uint16_t w);

}  // namespace board::pwm
