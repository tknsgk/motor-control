// Space-vector PWM: voltage vector -> three duty cycles.
//
// Implemented with min-max zero-sequence injection: compute the three phase
// voltages, then shift all of them by -(max + min) / 2 so the pattern is
// centered in the available bus range. This gives exactly the same duties as
// the classic sector-based SVPWM (MCSDK pwm_curr_fdbk.c, PWMC_SetPhaseVoltage)
// and reaches a phase amplitude of Vbus / sqrt(3), 15 % more than plain
// sinusoidal PWM (Vbus / 2).
#pragma once

#include "math.hpp"
#include "transforms.hpp"

namespace mc {

struct Duty {
    float a;  // 0..1, fraction of the PWM period the high-side switch is on
    float b;
    float c;
};

// Largest phase-voltage amplitude (peak, line-to-neutral) without clipping.
constexpr float svpwm_max_amplitude(float vbus) { return vbus * kInvSqrt3; }

// v: voltage vector in volts (alpha-beta, peak phase voltage). vbus in volts.
// Duties are clamped to [0, 1]; a vector longer than svpwm_max_amplitude()
// gets distorted, so callers should limit the amplitude first.
constexpr Duty svpwm(const AlphaBeta& v, float vbus) {
    const Abc p = inverse_clarke(v);
    const float offset = -0.5f * (max3(p.a, p.b, p.c) + min3(p.a, p.b, p.c));
    const float k = 1.0f / vbus;
    return {
        clamp(0.5f + (p.a + offset) * k, 0.0f, 1.0f),
        clamp(0.5f + (p.b + offset) * k, 0.0f, 1.0f),
        clamp(0.5f + (p.c + offset) * k, 0.0f, 1.0f),
    };
}

}  // namespace mc
