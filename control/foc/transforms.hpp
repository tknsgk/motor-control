// Reference-frame transforms for three-phase quantities.
//
//   abc  : phase quantities (a, b, c)
//   ab   : stationary two-axis frame (alpha, beta), alpha aligned with phase a
//   dq   : rotating frame aligned with the rotor flux at electrical angle theta
//
// Amplitude-invariant convention (factor 2/3): a sinusoid of peak X in abc
// gives a vector of length X in alpha-beta and dq. MCSDK uses the same scaling
// (mc_math.c, MCM_Clarke / MCM_Park / MCM_Rev_Park).
#pragma once

#include "math.hpp"

namespace mc {

struct Abc {
    float a;
    float b;
    float c;
};

struct AlphaBeta {
    float alpha;
    float beta;
};

struct Dq {
    float d;
    float q;
};

// abc -> alpha-beta. Does not assume a + b + c = 0.
constexpr AlphaBeta clarke(const Abc& x) {
    return {(2.0f * x.a - x.b - x.c) / 3.0f, (x.b - x.c) * kInvSqrt3};
}

// alpha-beta -> abc (zero-sequence component = 0).
constexpr Abc inverse_clarke(const AlphaBeta& x) {
    return {
        x.alpha,
        -0.5f * x.alpha + kSqrt3Over2 * x.beta,
        -0.5f * x.alpha - kSqrt3Over2 * x.beta,
    };
}

// alpha-beta -> dq, with sin/cos of the electrical angle precomputed.
constexpr Dq park(const AlphaBeta& x, float sin_t, float cos_t) {
    return {x.alpha * cos_t + x.beta * sin_t, -x.alpha * sin_t + x.beta * cos_t};
}

// dq -> alpha-beta.
constexpr AlphaBeta inverse_park(const Dq& x, float sin_t, float cos_t) {
    return {x.d * cos_t - x.q * sin_t, x.d * sin_t + x.q * cos_t};
}

}  // namespace mc
