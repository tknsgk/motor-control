#include "foc/transforms.hpp"

#include <cmath>

#include "check.hpp"

namespace {
// Balanced three-phase set of amplitude `amp` at electrical angle `t`.
mc::Abc balanced(float amp, float t) {
    return {amp * std::cos(t), amp * std::cos(t - 2.0f * mc::kPi / 3.0f), amp * std::cos(t + 2.0f * mc::kPi / 3.0f)};
}
}  // namespace

TEST_CASE(clarke_is_amplitude_invariant) {
    for (float t = 0.0f; t < mc::kTwoPi; t += 0.3f) {
        const mc::AlphaBeta ab = mc::clarke(balanced(2.0f, t));
        CHECK_NEAR(ab.alpha, 2.0f * std::cos(t), 1e-5);
        CHECK_NEAR(ab.beta, 2.0f * std::sin(t), 1e-5);
    }
}

TEST_CASE(clarke_ignores_common_mode) {
    const mc::AlphaBeta x = mc::clarke({1.0f, 1.0f, 1.0f});
    CHECK_NEAR(x.alpha, 0.0, 1e-6);
    CHECK_NEAR(x.beta, 0.0, 1e-6);
}

TEST_CASE(inverse_clarke_round_trip) {
    const mc::AlphaBeta in{0.7f, -1.3f};
    const mc::AlphaBeta out = mc::clarke(mc::inverse_clarke(in));
    CHECK_NEAR(out.alpha, in.alpha, 1e-6);
    CHECK_NEAR(out.beta, in.beta, 1e-6);
    const mc::Abc p = mc::inverse_clarke(in);
    CHECK_NEAR(p.a + p.b + p.c, 0.0, 1e-6);
}

TEST_CASE(park_of_rotating_vector_is_constant) {
    // A vector rotating with the frame appears fixed on the d axis.
    for (float t = 0.0f; t < mc::kTwoPi; t += 0.25f) {
        const mc::AlphaBeta ab{3.0f * std::cos(t), 3.0f * std::sin(t)};
        const mc::Dq dq = mc::park(ab, std::sin(t), std::cos(t));
        CHECK_NEAR(dq.d, 3.0, 1e-5);
        CHECK_NEAR(dq.q, 0.0, 1e-5);
    }
}

TEST_CASE(park_inverse_park_round_trip) {
    const float t = 1.1f;
    const mc::Dq in{0.4f, 2.5f};
    const mc::Dq out = mc::park(mc::inverse_park(in, std::sin(t), std::cos(t)), std::sin(t), std::cos(t));
    CHECK_NEAR(out.d, in.d, 1e-5);
    CHECK_NEAR(out.q, in.q, 1e-5);
}

TEST_CASE(q_axis_leads_d_axis_by_90_degrees) {
    // At angle 0, pure q maps to +beta.
    const mc::AlphaBeta ab = mc::inverse_park({0.0f, 1.0f}, 0.0f, 1.0f);
    CHECK_NEAR(ab.alpha, 0.0, 1e-6);
    CHECK_NEAR(ab.beta, 1.0, 1e-6);
}
