// Open-loop drive with an imposed angle: align -> ramp -> run.
// Reference: MCSDK revup_ctrl.c, virtual_speed_sensor.c
#pragma once

#include <cmath>

#include "foc/transforms.hpp"
#include "math.hpp"

namespace mc {

struct OpenLoopProfile {
    float align_s;           // alignment time
    float align_volts;       // voltage at the end of alignment
    float ramp_s;            // time from 0 to target speed
    float target_erad_s;     // final electrical speed
    float boost_volts;       // voltage offset (covers the resistive drop)
    float volts_per_erad_s;  // back-EMF constant used for V/f
    float max_volts;         // hard limit on the amplitude
    bool s_curve = false;    // smoothstep speed ramp: zero acceleration at both ends
};

class OpenLoopDrive {
public:
    enum class Phase { Stopped, Align, Ramp, Run };

    explicit constexpr OpenLoopDrive(const OpenLoopProfile& p) : p_(p) {}

    void start() {
        phase_ = Phase::Align;
        time_ = 0.0f;
        angle_ = 0.0f;
        speed_ = 0.0f;
        volts_ = 0.0f;
    }

    void stop() {
        phase_ = Phase::Stopped;
        speed_ = 0.0f;
        volts_ = 0.0f;
    }

    // Advance by dt seconds.
    void step(float dt) {
        switch (phase_) {
            case Phase::Stopped:
                return;
            case Phase::Align:
                time_ += dt;
                volts_ = p_.align_volts * clamp(time_ / p_.align_s, 0.0f, 1.0f);
                if (time_ >= p_.align_s) {
                    phase_ = Phase::Ramp;
                    time_ = 0.0f;
                }
                return;
            case Phase::Ramp:
                time_ += dt;
                {
                    const float x = clamp(time_ / p_.ramp_s, 0.0f, 1.0f);
                    speed_ = p_.target_erad_s * (p_.s_curve ? x * x * (3.0f - 2.0f * x) : x);
                }
                if (time_ >= p_.ramp_s) phase_ = Phase::Run;
                break;
            case Phase::Run:
                speed_ = p_.target_erad_s;
                break;
        }
        angle_ = wrap_angle(angle_ + speed_ * dt);
        volts_ = clamp(p_.boost_volts + p_.volts_per_erad_s * speed_, 0.0f, p_.max_volts);
    }

    // Voltage vector along the imposed angle.
    AlphaBeta voltage() const { return {volts_ * std::cos(angle_), volts_ * std::sin(angle_)}; }

    Phase phase() const { return phase_; }
    float angle() const { return angle_; }
    float speed_erad_s() const { return speed_; }
    float volts() const { return volts_; }

private:
    OpenLoopProfile p_;
    Phase phase_ = Phase::Stopped;
    float time_ = 0.0f;
    float angle_ = 0.0f;
    float speed_ = 0.0f;
    float volts_ = 0.0f;
};

}  // namespace mc
