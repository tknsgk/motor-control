#include "analog.hpp"

#include "check.hpp"

// B-G431B-ESC1 front-end values (kept literal here so the test does not
// depend on board headers).
constexpr float kVref = 3.3f;
constexpr int kFullScale = 4096;

TEST_CASE(current_scale_matches_esc1_front_end) {
    constexpr mc::ShuntCurrentScale s{kVref, kFullScale, 0.003f, 9.14f};
    // 3.3 V / 4096 / (3 mOhm * 9.14) = 0.029382 A per count
    CHECK_NEAR(s.amps_per_count(), 0.029382, 1e-6);
    // MCSDK reports 60.2 A max readable current for a mid-scale (2048) offset.
    CHECK_NEAR(s.max_readable_amps(2048), 60.2, 0.05);
}

TEST_CASE(current_sign_follows_mcsdk_convention) {
    constexpr mc::ShuntCurrentScale s{kVref, kFullScale, 0.003f, 9.14f};
    CHECK_NEAR(s.to_amps(2540, 2540), 0.0, 1e-9);
    // Amplifier output below offset -> positive current (into the motor).
    CHECK(s.to_amps(2500, 2540) > 0.0f);
    CHECK(s.to_amps(2580, 2540) < 0.0f);
    CHECK_NEAR(s.to_amps(2540 - 34, 2540), 34 * (3.3 / 4096 / (0.003 * 9.14)), 1e-4);
}

TEST_CASE(scales_are_constexpr) {
    constexpr mc::ShuntCurrentScale s{kVref, kFullScale, 0.003f, 9.14f};
    constexpr float a = s.to_amps(2000, 2048);
    static_assert(a > 1.4f && a < 1.42f, "48 counts is about 1.41 A");
    CHECK(a > 0.0f);
}

TEST_CASE(bus_voltage_divider) {
    constexpr mc::DividerVoltageScale bus{kVref, kFullScale, 0.09625565f};
    // Measured on the bench: ~15.1 V reads as ~1804 counts.
    CHECK_NEAR(bus.to_volts(1804), 15.10, 0.01);
    CHECK_NEAR(bus.to_volts(0), 0.0, 1e-9);
}

TEST_CASE(linear_temperature_sensor) {
    constexpr mc::LinearTemperatureScale t{kVref, kFullScale, 1.4f, 25.0f, 0.019f};
    // V0 = 1.4 V -> 25 degC
    const int counts_at_v0 = static_cast<int>(1.4 / (3.3 / 4096) + 0.5);
    CHECK_NEAR(t.to_celsius(counts_at_v0), 25.0, 0.05);
    // +0.19 V -> +10 degC
    const int counts_plus = static_cast<int>(1.59 / (3.3 / 4096) + 0.5);
    CHECK_NEAR(t.to_celsius(counts_plus), 35.0, 0.1);
}
