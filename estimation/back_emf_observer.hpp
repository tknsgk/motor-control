// Back-EMF observer in the stationary frame for a surface PM motor.
// Model:    L di/dt = v - R i - e,   de/dt = J w e   (e rotates at speed w)
// Observer: Luenberger, both error poles at -wo.
// Reference: MCSDK sto_speed_pos_fdbk.c
#pragma once

#include "foc/transforms.hpp"

namespace mc {

class BackEmfObserver {
public:
    constexpr BackEmfObserver(float r_ohm, float l_henry, float wo_rad_s)
        : r_(r_ohm), l_(l_henry), l1_(2.0f * wo_rad_s - r_ohm / l_henry), l2_(l_henry * wo_rad_s * wo_rad_s) {}

    void reset() {
        i_ = {0.0f, 0.0f};
        e_ = {0.0f, 0.0f};
    }

    // i: current measured now; v: voltage acting until the next sample;
    // w: electrical speed estimate.
    void update(const AlphaBeta& i, const AlphaBeta& v, float w, float dt) {
        const float ea = i.alpha - i_.alpha;
        const float eb = i.beta - i_.beta;
        const AlphaBeta di{(v.alpha - r_ * i_.alpha - e_.alpha) / l_ + l1_ * ea,
                           (v.beta - r_ * i_.beta - e_.beta) / l_ + l1_ * eb};
        const AlphaBeta de{-w * e_.beta - l2_ * ea, w * e_.alpha - l2_ * eb};
        i_.alpha += di.alpha * dt;
        i_.beta += di.beta * dt;
        e_.alpha += de.alpha * dt;
        e_.beta += de.beta * dt;
    }

    // e = lambda * w * (-sin theta, cos theta)
    const AlphaBeta& emf() const { return e_; }
    const AlphaBeta& current() const { return i_; }

private:
    float r_;
    float l_;
    float l1_;
    float l2_;
    AlphaBeta i_{0.0f, 0.0f};
    AlphaBeta e_{0.0f, 0.0f};
};

}  // namespace mc
