#include "foc/svpwm.hpp"

#include <cmath>

#include "check.hpp"

namespace {
// Line-to-line voltage produced by the duties: (da - db) * vbus.
float vab(const mc::Duty& d, float vbus) { return (d.a - d.b) * vbus; }
float vbc(const mc::Duty& d, float vbus) { return (d.b - d.c) * vbus; }
}  // namespace

TEST_CASE(svpwm_zero_vector_is_50_percent) {
    const mc::Duty d = mc::svpwm({0.0f, 0.0f}, 15.0f);
    CHECK_NEAR(d.a, 0.5, 1e-6);
    CHECK_NEAR(d.b, 0.5, 1e-6);
    CHECK_NEAR(d.c, 0.5, 1e-6);
}

TEST_CASE(svpwm_reproduces_line_voltages) {
    // The line-to-line voltages must match those of the requested vector,
    // whatever zero-sequence offset was injected.
    const float vbus = 15.0f;
    for (float t = 0.0f; t < mc::kTwoPi; t += 0.2f) {
        const mc::AlphaBeta v{4.0f * std::cos(t), 4.0f * std::sin(t)};
        const mc::Abc p = mc::inverse_clarke(v);
        const mc::Duty d = mc::svpwm(v, vbus);
        CHECK_NEAR(vab(d, vbus), p.a - p.b, 1e-4);
        CHECK_NEAR(vbc(d, vbus), p.b - p.c, 1e-4);
    }
}

TEST_CASE(svpwm_pattern_is_centered) {
    // Min-max injection: largest and smallest duty are symmetric around 50 %.
    const mc::Duty d = mc::svpwm({3.0f, 1.0f}, 15.0f);
    CHECK_NEAR(mc::max3(d.a, d.b, d.c) + mc::min3(d.a, d.b, d.c), 1.0, 1e-6);
}

TEST_CASE(svpwm_reaches_vbus_over_sqrt3_without_clipping) {
    const float vbus = 12.0f;
    const float amp = mc::svpwm_max_amplitude(vbus);  // 6.93 V
    CHECK_NEAR(amp, 6.9282, 1e-3);
    for (float t = 0.0f; t < mc::kTwoPi; t += 0.05f) {
        const mc::Duty d = mc::svpwm({amp * std::cos(t), amp * std::sin(t)}, vbus);
        CHECK(d.a >= -1e-6f && d.a <= 1.0f + 1e-6f);
        CHECK(mc::max3(d.a, d.b, d.c) <= 1.0f + 1e-5f);
        CHECK(mc::min3(d.a, d.b, d.c) >= -1e-5f);
    }
    // At 30 degrees the full range is used exactly.
    const float t = mc::kPi / 6.0f;
    const mc::Duty d = mc::svpwm({amp * std::cos(t), amp * std::sin(t)}, vbus);
    CHECK_NEAR(mc::max3(d.a, d.b, d.c) - mc::min3(d.a, d.b, d.c), 1.0, 1e-4);
}

TEST_CASE(svpwm_clamps_overmodulation) {
    const mc::Duty d = mc::svpwm({20.0f, 0.0f}, 12.0f);
    CHECK(d.a <= 1.0f && d.b >= 0.0f && d.c >= 0.0f);
}
