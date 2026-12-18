// dq current controller: PI on d and q, voltage circle limit (d first).
// Reference: MCSDK FOC_CurrControllerM1, circle_limitation.c
#pragma once

#include <cmath>

#include "math.hpp"
#include "pi_controller.hpp"
#include "transforms.hpp"

namespace mc {

class CurrentController {
public:
    constexpr CurrentController(PiGains gains, float vmax)
        : d_(gains, -vmax, vmax), q_(gains, -vmax, vmax), vmax_(vmax) {}

    void reset() {
        d_.reset();
        q_.reset();
    }

    // Start both integrators at v (bumpless hand-over).
    void preset(const Dq& v) {
        d_.reset(v.d);
        q_.reset(v.q);
    }

    void set_vmax(float vmax) {
        vmax_ = vmax;
        d_.set_limits(-vmax, vmax);
        q_.set_limits(-vmax, vmax);
    }

    Dq update(const Dq& ref, const Dq& meas, float dt) {
        Dq v{d_.update(ref.d - meas.d, dt), q_.update(ref.q - meas.q, dt)};
        // Circle limitation, d first.
        const float vq_room_sq = vmax_ * vmax_ - v.d * v.d;
        const float vq_room = vq_room_sq > 0.0f ? std::sqrt(vq_room_sq) : 0.0f;
        if (v.q > vq_room) v.q = vq_room;
        if (v.q < -vq_room) v.q = -vq_room;
        return v;
    }

    float vmax() const { return vmax_; }

private:
    PiController d_;
    PiController q_;
    float vmax_;
};

}  // namespace mc
