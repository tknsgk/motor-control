#include "foc/current_controller.hpp"

#include <cmath>

#include "check.hpp"

namespace {

constexpr float kR = 0.4f;
constexpr float kL = 148e-6f;
constexpr float kDt = 1.0f / 16000.0f;
constexpr float kBandwidth = 2.0f * mc::kPi * 500.0f;

// Locked-rotor R-L winding; voltage acts one period late, as on the board.
struct RlPlant {
    mc::Dq i{0.0f, 0.0f};
    void apply(const mc::Dq& v) {
        const float a = std::exp(-kR / kL * kDt);
        i.d = a * i.d + (1.0f - a) * v.d / kR;
        i.q = a * i.q + (1.0f - a) * v.q / kR;
    }
};

struct StepResult {
    float final_d;
    float overshoot;   // max(id) / ref - 1
    float t90;         // time to reach 90 % [s]
};

StepResult step_response(float ref, float vmax) {
    mc::CurrentController cc{mc::current_loop_gains(kR, kL, kBandwidth), vmax};
    RlPlant plant;
    mc::Dq v{0.0f, 0.0f};
    float max_d = 0.0f;
    float t90 = -1.0f;
    for (int k = 0; k < 1600; ++k) {  // 100 ms
        const mc::Dq meas = plant.i;  // sample
        plant.apply(v);               // previous voltage acts during this period
        v = cc.update({ref, 0.0f}, meas, kDt);
        if (meas.d > max_d) max_d = meas.d;
        if (t90 < 0.0f && meas.d >= 0.9f * ref) t90 = k * kDt;
    }
    return {plant.i.d, max_d / ref - 1.0f, t90};
}

}  // namespace

TEST_CASE(current_loop_tracks_step_without_error) {
    const StepResult r = step_response(1.0f, 4.0f);
    CHECK_NEAR(r.final_d, 1.0, 1e-3);
}

TEST_CASE(current_loop_step_is_fast_and_well_damped) {
    const StepResult r = step_response(1.0f, 4.0f);
    // Ideal t90 at 500 Hz is 0.73 ms; allow for the one-period delay.
    CHECK(r.t90 > 0.0f && r.t90 < 1.5e-3f);
    CHECK(r.overshoot < 0.10f);
}

TEST_CASE(current_loop_respects_voltage_circle) {
    mc::CurrentController cc{mc::current_loop_gains(kR, kL, kBandwidth), 2.0f};
    const mc::Dq v = cc.update({10.0f, 10.0f}, {0.0f, 0.0f}, kDt);
    CHECK(std::sqrt(v.d * v.d + v.q * v.q) <= 2.0f + 1e-5f);
    CHECK_NEAR(v.d, 2.0, 1e-5);  // d has priority
    CHECK_NEAR(v.q, 0.0, 1e-3);
}

TEST_CASE(current_loop_limited_by_voltage_still_settles) {
    // 0.3 V allows only 0.75 A: saturate without windup, then recover.
    mc::CurrentController cc{mc::current_loop_gains(kR, kL, kBandwidth), 0.3f};
    RlPlant plant;
    mc::Dq v{0.0f, 0.0f};
    for (int k = 0; k < 1600; ++k) {
        const mc::Dq meas = plant.i;
        plant.apply(v);
        v = cc.update({2.0f, 0.0f}, meas, kDt);
    }
    CHECK_NEAR(plant.i.d, 0.75, 0.01);
    for (int k = 0; k < 1600; ++k) {
        const mc::Dq meas = plant.i;
        plant.apply(v);
        v = cc.update({0.5f, 0.0f}, meas, kDt);
    }
    CHECK_NEAR(plant.i.d, 0.5, 1e-3);
}
