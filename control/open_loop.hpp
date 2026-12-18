// Open-loop V/f drive: the controller imposes the electrical angle and a
// voltage amplitude, and the rotor is dragged along by the rotating field.
//
// Sequence:
//   Align : angle fixed at 0, voltage ramps up to align_volts so the rotor
//           settles on phase a without a jerk.
//   Ramp  : electrical speed rises linearly to target speed.
//   Run   : constant speed.
// Voltage during Ramp/Run: V = boost_volts + volts_per_erad_s * speed, i.e.
// an IR drop term plus the expected back-EMF.
//
// No current feedback: the current is whatever the voltage produces. That is
// fine for a light load at low speed and is exactly what MCSDK's rev-up does
// before it switches to the observer (revup_ctrl.c, virtual_speed_sensor.c),
// except that MCSDK already regulates the current there.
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
                speed_ = p_.target_erad_s * clamp(time_ / p_.ramp_s, 0.0f, 1.0f);
                if (time_ >= p_.ramp_s) phase_ = Phase::Run;
                break;
            case Phase::Run:
                speed_ = p_.target_erad_s;
                break;
        }
        angle_ = wrap_angle(angle_ + speed_ * dt);
        volts_ = clamp(p_.boost_volts + p_.volts_per_erad_s * speed_, 0.0f, p_.max_volts);
    }

    // Voltage vector to apply, aligned with the imposed angle (pure d-axis
    // of the imposed frame).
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
