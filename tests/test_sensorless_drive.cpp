#include "sensorless_drive.hpp"

#include <cmath>
#include <initializer_list>

#include "check.hpp"

namespace {

constexpr int kP = 7;
constexpr float kR = 0.4f;
constexpr float kL = 148e-6f;
constexpr float kLambda = 2.0e-3f;
constexpr float kJ = 5.1e-6f;
constexpr float kCoulomb = 1.0e-3f;  // N m
constexpr float kViscous = 8.0e-6f;  // N m s/rad
constexpr float kDt = 1.0f / 16000.0f;

mc::SensorlessConfig config() {
    const float b = kP * 1.5f * kP * kLambda / kJ;
    return {
        .pole_pairs = kP,
        .r_ohm = kR,
        .l_henry = kL,
        .lambda = kLambda,
        .current_gains = mc::current_loop_gains(kR, kL, mc::kTwoPi * 500.0f),
        .vmax = 6.0f,
        .observer_wo = mc::kTwoPi * 400.0f,
        .pll_gains = mc::pll_gains(mc::kTwoPi * 40.0f),
        .pll_emin = 0.05f,
        .speed_gains = mc::speed_loop_gains(b, mc::kTwoPi * 10.0f),
        .iq_max = 2.0f,
        .start_amps = 2.0f,
        .align_ramp_s = 0.3f,
        .align_s = 0.5f,
        .if_ramp_s = 3.0f,
        .handover_rpm = 600.0f,
        .lock_angle_rad = 5.0f * mc::kPi / 180.0f,
        .lock_speed_tol = 0.05f,
        .lock_emf_tol = 0.3f,
        .lock_s = 0.2f,
        .lock_timeout_s = 1.0f,
        .id_fade_s = 0.5f,
        .accel_rpm_s = 1000.0f,
        .run_min_rpm = 500.0f,
        .run_max_rpm = 3000.0f,
        .stop_rpm = 400.0f,
        .min_rpm = 300.0f,
        .max_rpm = 3600.0f,
        .angle_lead_periods = -1.5f,
    };
}

// Surface PM motor with inertia and friction.
struct Motor {
    float theta = 1.0f;  // electrical
    float w_mech = 0.0f;
    mc::AlphaBeta i{0.0f, 0.0f};
    bool locked = false;
    float r = kR;  // actual winding, may differ from the drive's model
    float l = kL;

    float rpm() const { return w_mech * 60.0f / mc::kTwoPi; }

    void advance(const mc::AlphaBeta& v, float dt) {
        constexpr int kSub = 10;
        const float h = dt / kSub;
        for (int k = 0; k < kSub; ++k) {
            const float s = std::sin(theta);
            const float c = std::cos(theta);
            const float we = kP * w_mech;
            const mc::AlphaBeta e{-kLambda * we * s, kLambda * we * c};
            i.alpha += (v.alpha - r * i.alpha - e.alpha) / l * h;
            i.beta += (v.beta - r * i.beta - e.beta) / l * h;
            if (!locked) {
                const float iq = -i.alpha * s + i.beta * c;
                const float torque = 1.5f * kP * kLambda * iq;
                const float friction = kCoulomb * mc::clamp(w_mech / 0.5f, -1.0f, 1.0f) + kViscous * w_mech;
                w_mech += (torque - friction) / kJ * h;
            }
            theta = mc::wrap_angle(theta + kP * w_mech * h);
        }
    }
};

struct Rig {
    explicit Rig(const mc::SensorlessConfig& c = config()) : drive{c} {}

    mc::SensorlessDrive drive;
    Motor motor;
    mc::AlphaBeta v_prev{0.0f, 0.0f};

    // The voltage computed now acts from the next period on.
    void run(float seconds) {
        const int n = static_cast<int>(seconds / kDt + 0.5f);
        for (int k = 0; k < n; ++k) {
            const mc::AlphaBeta v = drive.step(motor.i, kDt);
            motor.advance(v_prev, kDt);
            v_prev = v;
        }
    }
};

using State = mc::SensorlessDrive::State;
using Fault = mc::SensorlessDrive::Fault;

}  // namespace

TEST_CASE(sensorless_starts_hands_over_and_holds_speed) {
    Rig r;
    r.drive.set_speed_rpm(1500.0f);
    r.drive.start();
    r.run(0.4f);
    CHECK(r.drive.state() == State::Align);
    r.run(3.4f);  // through the I/f ramp
    CHECK(r.drive.state() == State::Run);
    CHECK(std::fabs(r.drive.handover_angle_error()) < 5.0f * mc::kPi / 180.0f);
    r.run(3.0f);
    CHECK(r.drive.state() == State::Run);
    CHECK_NEAR(r.drive.reference_rpm(), 1500.0, 1e-3);
    CHECK_NEAR(r.drive.speed_rpm(), 1500.0, 20.0);
    CHECK_NEAR(r.motor.rpm(), 1500.0, 20.0);
    CHECK_NEAR(r.drive.current_dq().d, 0.0, 0.05);
}

TEST_CASE(sensorless_follows_command_at_slew_rate) {
    Rig r;
    r.drive.set_speed_rpm(1000.0f);
    r.drive.start();
    r.run(5.0f);
    CHECK_NEAR(r.motor.rpm(), 1000.0, 20.0);
    r.drive.set_speed_rpm(2000.0f);
    r.run(0.5f);  // 1000 rpm/s
    CHECK_NEAR(r.drive.reference_rpm(), 1500.0, 1.0);
    r.run(1.5f);
    CHECK_NEAR(r.motor.rpm(), 2000.0, 30.0);
}

TEST_CASE(sensorless_clamps_command) {
    Rig r;
    r.drive.set_speed_rpm(100.0f);
    r.drive.start();
    r.run(5.0f);
    CHECK(r.drive.state() == State::Run);
    CHECK_NEAR(r.drive.reference_rpm(), 500.0, 1e-3);
}

TEST_CASE(sensorless_stop_decelerates_then_coasts) {
    Rig r;
    r.drive.set_speed_rpm(1200.0f);
    r.drive.start();
    r.run(5.0f);
    r.drive.stop();
    CHECK(r.drive.state() == State::Stopping);
    r.run(1.5f);  // 1200 -> 400 rpm at 1000 rpm/s
    CHECK(r.drive.state() == State::Idle);
    CHECK(r.drive.fault() == Fault::None);
    const mc::AlphaBeta v = r.drive.step(r.motor.i, kDt);
    CHECK_NEAR(v.alpha, 0.0, 1e-9);
    CHECK_NEAR(v.beta, 0.0, 1e-9);
}

TEST_CASE(sensorless_stop_before_hand_over_is_immediate) {
    Rig r;
    r.drive.start();
    r.run(1.0f);
    CHECK(r.drive.state() == State::OpenLoop);
    r.drive.stop();
    CHECK(r.drive.state() == State::Idle);
}

TEST_CASE(sensorless_faults_without_lock_on_stalled_rotor) {
    Rig r;
    r.motor.locked = true;
    r.drive.start();
    r.run(3.5f + 0.9f);
    CHECK(r.drive.active());
    r.run(0.2f);
    CHECK(r.drive.state() == State::Fault);
    CHECK(r.drive.fault() == Fault::NoLock);
}

// On a stalled rotor, an inductance larger than the model leaves w * dL * Id on
// the q axis: an "EMF" that rotates with the I/f current. It must not pass for a lock.
TEST_CASE(sensorless_no_lock_on_stalled_rotor_with_inductance_mismatch) {
    for (const float scale : {1.5f, 2.0f}) {
        Rig r;
        r.motor.locked = true;
        r.motor.l = kL * scale;
        r.drive.start();
        r.run(5.0f);
        CHECK(r.drive.state() == State::Fault);
        CHECK(r.drive.fault() == Fault::NoLock);
    }
}

namespace {
// |Vd - (R Id - w L Iq)| at 3000 rpm: the d-axis voltage not explained by the
// winding model, i.e. back-EMF leaking into d through an angle error.
float vd_error_at_3000rpm(float lead) {
    mc::SensorlessConfig c = config();
    c.angle_lead_periods = lead;
    Rig r{c};
    r.drive.set_speed_rpm(3000.0f);
    r.drive.start();
    r.run(7.0f);
    float sum = 0.0f;
    constexpr int kN = 1600;
    for (int k = 0; k < kN; ++k) {
        r.run(kDt);
        const float w = kP * r.motor.w_mech;
        const mc::Dq i = r.drive.current_dq();
        sum += r.drive.voltage_dq().d - (kR * i.d - w * kL * i.q);
    }
    return std::fabs(sum / kN);
}
}  // namespace

TEST_CASE(sensorless_angle_lead_removes_d_axis_emf_leak) {
    const float e0 = vd_error_at_3000rpm(0.0f);
    float best = e0;
    for (float lead = -0.5f; lead >= -3.0f; lead -= 0.5f) {
        const float e = vd_error_at_3000rpm(lead);
        if (e < best) best = e;
    }
    CHECK(e0 > 0.2f);           // uncompensated: clear leak at 3000 rpm
    CHECK(best < 0.1f * e0);    // a negative lead removes almost all of it
}

TEST_CASE(sensorless_tuning_while_running) {
    Rig r;
    r.drive.set_speed_rpm(1000.0f);
    r.drive.start();
    r.run(5.0f);
    CHECK(r.drive.state() == State::Run);
    CHECK_NEAR(r.drive.current_reference().d, 0.0, 1e-6);

    // Faster slew.
    r.drive.set_accel_rpm_s(4000.0f);
    CHECK(r.drive.accel_rpm_s() == 4000.0f);
    r.drive.set_speed_rpm(2000.0f);
    r.run(0.1f);
    CHECK_NEAR(r.drive.reference_rpm(), 1400.0, 1.0);

    // Iq limit bounds the speed-loop output.
    r.drive.set_iq_max(0.05f);
    r.run(0.01f);
    CHECK(r.drive.current_reference().q <= 0.05f + 1e-6f);

    // Gains round-trip.
    r.drive.set_speed_gains({0.001f, 0.01f});
    CHECK(r.drive.speed_gains().kp == 0.001f);
    CHECK(r.drive.speed_gains().ki == 0.01f);
    r.drive.set_current_gains({0.3f, 800.0f});
    CHECK(r.drive.current_gains().kp == 0.3f);
    CHECK(r.drive.current_gains().ki == 800.0f);
}
