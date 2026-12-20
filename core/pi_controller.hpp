// PI controller with clamped output and anti-windup.
// Reference: MCSDK pid_regulator.c
#pragma once

#include "math.hpp"

namespace mc {

struct PiGains {
    float kp;
    float ki;
};

class PiController {
public:
    constexpr PiController(PiGains g, float out_min, float out_max) : g_(g), min_(out_min), max_(out_max) {}

    void reset(float integral = 0.0f) { integral_ = clamp(integral, min_, max_); }

    void set_gains(PiGains g) { g_ = g; }
    PiGains gains() const { return g_; }

    void set_limits(float out_min, float out_max) {
        min_ = out_min;
        max_ = out_max;
        integral_ = clamp(integral_, min_, max_);
    }

    float update(float error, float dt) {
        const float p = g_.kp * error;
        const float unclamped = p + integral_;
        const bool saturated_high = unclamped >= max_ && error > 0.0f;
        const bool saturated_low = unclamped <= min_ && error < 0.0f;
        if (!saturated_high && !saturated_low) integral_ = clamp(integral_ + g_.ki * error * dt, min_, max_);
        return clamp(p + integral_, min_, max_);
    }

    float integral() const { return integral_; }

private:
    PiGains g_;
    float min_;
    float max_;
    float integral_ = 0.0f;
};

// Current-loop gains: PI zero cancels the R/L pole -> first-order closed loop.
constexpr PiGains current_loop_gains(float r_ohm, float l_henry, float bandwidth_rad_s) {
    return {l_henry * bandwidth_rad_s, r_ohm * bandwidth_rad_s};
}

// Speed-loop gains for the plant dw/dt = b * Iq: crossover at wc, PI zero at wc / 4.
constexpr PiGains speed_loop_gains(float b, float wc_rad_s) {
    const float kp = wc_rad_s / b;
    return {kp, kp * wc_rad_s * 0.25f};
}

}  // namespace mc
