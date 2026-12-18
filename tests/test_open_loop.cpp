#include "open_loop.hpp"

#include <cmath>

#include "check.hpp"

namespace {
constexpr mc::OpenLoopProfile kProfile{
    .align_s = 0.5f,
    .align_volts = 1.0f,
    .ramp_s = 2.0f,
    .target_erad_s = 400.0f,
    .boost_volts = 1.0f,
    .volts_per_erad_s = 0.002f,
    .max_volts = 3.0f,
};
constexpr float kDt = 1.0f / 16000.0f;

void run_for(mc::OpenLoopDrive& d, float seconds) {
    const int n = static_cast<int>(seconds / kDt + 0.5f);
    for (int i = 0; i < n; ++i) d.step(kDt);
}
}  // namespace

TEST_CASE(open_loop_stopped_until_started) {
    mc::OpenLoopDrive d{kProfile};
    run_for(d, 0.1f);
    CHECK(d.phase() == mc::OpenLoopDrive::Phase::Stopped);
    CHECK_NEAR(d.volts(), 0.0, 1e-9);
}

TEST_CASE(open_loop_align_holds_angle_and_ramps_voltage) {
    mc::OpenLoopDrive d{kProfile};
    d.start();
    run_for(d, 0.25f);
    CHECK(d.phase() == mc::OpenLoopDrive::Phase::Align);
    CHECK_NEAR(d.angle(), 0.0, 1e-9);
    CHECK_NEAR(d.volts(), 0.5, 1e-3);  // halfway through alignment
    const mc::AlphaBeta v = d.voltage();
    CHECK_NEAR(v.alpha, 0.5, 1e-3);  // vector on phase a
    CHECK_NEAR(v.beta, 0.0, 1e-6);
}

TEST_CASE(open_loop_ramps_speed_linearly) {
    mc::OpenLoopDrive d{kProfile};
    d.start();
    run_for(d, 0.5f + 1.0f);  // align + half the ramp
    CHECK(d.phase() == mc::OpenLoopDrive::Phase::Ramp);
    CHECK_NEAR(d.speed_erad_s(), 200.0, 0.5);
    CHECK_NEAR(d.volts(), 1.0 + 0.002 * 200.0, 1e-3);
}

TEST_CASE(open_loop_s_curve_starts_and_ends_without_acceleration) {
    mc::OpenLoopProfile p = kProfile;
    p.s_curve = true;
    mc::OpenLoopDrive d{p};
    d.start();
    run_for(d, 0.5f + 0.1f);  // 5 % into the ramp
    CHECK_NEAR(d.speed_erad_s(), 400.0 * (3 * 0.0025 - 2 * 0.000125), 0.5);
    run_for(d, 0.9f);  // halfway
    CHECK_NEAR(d.speed_erad_s(), 200.0, 0.5);
    run_for(d, 0.9f);  // 95 %
    CHECK_NEAR(d.speed_erad_s(), 400.0 * (1.0 - (3 * 0.0025 - 2 * 0.000125)), 0.5);
}

TEST_CASE(open_loop_reaches_run_at_target) {
    mc::OpenLoopDrive d{kProfile};
    d.start();
    run_for(d, 0.5f + 2.0f + 0.1f);
    CHECK(d.phase() == mc::OpenLoopDrive::Phase::Run);
    CHECK_NEAR(d.speed_erad_s(), 400.0, 1e-3);
    CHECK_NEAR(d.volts(), 1.8, 1e-3);
}

TEST_CASE(open_loop_angle_advances_by_speed_and_wraps) {
    mc::OpenLoopDrive d{kProfile};
    d.start();
    run_for(d, 0.5f + 2.0f + 0.1f);  // now at constant 400 rad/s
    const float a0 = d.angle();
    run_for(d, 0.01f);  // 160 steps -> +4.0 rad
    float delta = d.angle() - a0;
    if (delta < 0.0f) delta += mc::kTwoPi;
    CHECK_NEAR(delta, 4.0, 1e-3);
    CHECK(d.angle() >= 0.0f && d.angle() < mc::kTwoPi);
}

TEST_CASE(open_loop_voltage_is_limited) {
    mc::OpenLoopProfile p = kProfile;
    p.target_erad_s = 5000.0f;  // 1 + 10 V requested
    mc::OpenLoopDrive d{p};
    d.start();
    run_for(d, 3.0f);
    CHECK_NEAR(d.volts(), 3.0, 1e-6);
    const mc::AlphaBeta v = d.voltage();
    CHECK_NEAR(std::sqrt(v.alpha * v.alpha + v.beta * v.beta), 3.0, 1e-4);
}

TEST_CASE(open_loop_stop_resets_output) {
    mc::OpenLoopDrive d{kProfile};
    d.start();
    run_for(d, 1.0f);
    d.stop();
    CHECK(d.phase() == mc::OpenLoopDrive::Phase::Stopped);
    CHECK_NEAR(d.volts(), 0.0, 1e-9);
    CHECK_NEAR(d.speed_erad_s(), 0.0, 1e-9);
}
