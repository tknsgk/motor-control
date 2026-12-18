// PLL that tracks rotor angle and speed from the back-EMF vector.
// e = E (-sin theta, cos theta), E > 0 for forward rotation.
// Reference: MCSDK sto_pll_speed_pos_fdbk.c
#pragma once

#include <cmath>

#include "foc/transforms.hpp"
#include "math.hpp"

namespace mc {

struct PllGains {
    float kp;
    float ki;
};

// Critically damped second-order loop with natural frequency wn.
constexpr PllGains pll_gains(float wn_rad_s) { return {2.0f * wn_rad_s, wn_rad_s * wn_rad_s}; }

class EmfPll {
public:
    // Below e_min [V] the phase error is not used (angle coasts at the held speed).
    constexpr EmfPll(PllGains g, float e_min) : g_(g), e_min_(e_min) {}

    void reset(float angle, float speed) {
        angle_ = wrap_angle(angle);
        speed_ = speed;
    }

    void update(const AlphaBeta& e, float dt) {
        const float mag = std::sqrt(e.alpha * e.alpha + e.beta * e.beta);
        float err = 0.0f;
        if (mag > e_min_) {
            // sin(theta - angle)
            err = (-e.alpha * std::cos(angle_) - e.beta * std::sin(angle_)) / mag;
        }
        speed_ += g_.ki * err * dt;
        angle_ = wrap_angle(angle_ + (speed_ + g_.kp * err) * dt);
        error_ = err;
    }

    // Angle predicted for the next sample.
    float angle() const { return angle_; }
    float speed() const { return speed_; }
    float error() const { return error_; }

private:
    PllGains g_;
    float e_min_;
    float angle_ = 0.0f;
    float speed_ = 0.0f;
    float error_ = 0.0f;
};

}  // namespace mc
