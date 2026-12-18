#include "pi_controller.hpp"

#include "check.hpp"

TEST_CASE(pi_proportional_and_integral_parts) {
    mc::PiController pi{{2.0f, 10.0f}, -100.0f, 100.0f};
    // First call: integral += 10 * 1 * 0.1 = 1, output = 2 * 1 + 1 = 3
    CHECK_NEAR(pi.update(1.0f, 0.1f), 3.0, 1e-6);
    CHECK_NEAR(pi.update(1.0f, 0.1f), 4.0, 1e-6);
    CHECK_NEAR(pi.integral(), 2.0, 1e-6);
}

TEST_CASE(pi_output_is_clamped) {
    mc::PiController pi{{100.0f, 0.0f}, -1.0f, 1.0f};
    CHECK_NEAR(pi.update(5.0f, 0.001f), 1.0, 1e-6);
    CHECK_NEAR(pi.update(-5.0f, 0.001f), -1.0, 1e-6);
}

TEST_CASE(pi_anti_windup_stops_integrating_when_saturated) {
    mc::PiController pi{{0.5f, 100.0f}, -1.0f, 1.0f};
    for (int k = 0; k < 1000; ++k) pi.update(10.0f, 0.001f);  // long saturation
    CHECK(pi.integral() <= 1.0f);
    // As soon as the error reverses, the output leaves saturation right away.
    const float u = pi.update(-1.0f, 0.001f);
    CHECK(u < 1.0f);
}

TEST_CASE(pi_reset_and_limits) {
    mc::PiController pi{{1.0f, 1.0f}, -2.0f, 2.0f};
    pi.reset(5.0f);  // clamped to the range
    CHECK_NEAR(pi.integral(), 2.0, 1e-6);
    pi.set_limits(-0.5f, 0.5f);
    CHECK_NEAR(pi.integral(), 0.5, 1e-6);
}

TEST_CASE(current_loop_gains_cancel_rl_pole) {
    const mc::PiGains g = mc::current_loop_gains(0.4f, 148e-6f, 3141.6f);
    CHECK_NEAR(g.kp, 0.465, 1e-3);
    CHECK_NEAR(g.ki, 1256.6, 0.5);
    CHECK_NEAR(g.ki / g.kp, 0.4 / 148e-6, 1.0);  // PI zero = R / L
}

TEST_CASE(speed_loop_gains_settle_integrator_plant) {
    constexpr float b = 28800.0f;  // erad/s^2 per A
    constexpr float wc = 2.0f * mc::kPi * 10.0f;
    constexpr float dt = 1.0f / 16000.0f;
    const mc::PiGains g = mc::speed_loop_gains(b, wc);
    CHECK_NEAR(g.kp, wc / b, 1e-9);
    CHECK_NEAR(g.ki, g.kp * wc / 4.0, 1e-6);

    mc::PiController pi{g, -2.0f, 2.0f};
    constexpr float friction_amps = 0.1f;
    float w = 0.0f;
    float w_max = 0.0f;
    const float ref = 200.0f;
    for (int k = 0; k < 8000; ++k) {  // 0.5 s
        const float iq = pi.update(ref - w, dt);
        w += b * (iq - friction_amps) * dt;
        if (w > w_max) w_max = w;
    }
    CHECK_NEAR(w, ref, 1.0);
    CHECK(w_max < 1.35f * ref);
}
