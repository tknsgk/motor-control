// SVPWM via min-max zero-sequence injection. Max amplitude Vbus/sqrt(3).
// Reference: MCSDK PWMC_SetPhaseVoltage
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

// v [V phase peak], duties clamped to 0..1 (limit |v| first to avoid distortion).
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
