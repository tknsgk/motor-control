#include <cmath>

#include "back_emf_observer.hpp"
#include "check.hpp"
#include "emf_pll.hpp"

namespace {

constexpr float kR = 0.4f;
constexpr float kL = 148e-6f;
constexpr float kLambda = 2.0e-3f;
constexpr float kDt = 1.0f / 16000.0f;
constexpr float kObserverWo = 2.0f * mc::kPi * 400.0f;
constexpr float kPllWn = 2.0f * mc::kPi * 40.0f;

// Surface PM motor at a fixed electrical speed, driven by a rotating voltage.
struct SpinningMotor {
    float w;
    float theta = 0.3f;
    mc::AlphaBeta i{0.0f, 0.0f};

    mc::AlphaBeta emf() const { return {-kLambda * w * std::sin(theta), kLambda * w * std::cos(theta)}; }

    // Voltage leading the EMF a little: some current flows.
    mc::AlphaBeta drive_voltage() const {
        const mc::AlphaBeta e = emf();
        return {e.alpha * 1.1f + 0.3f * std::cos(theta), e.beta * 1.1f + 0.3f * std::sin(theta)};
    }

    void advance(const mc::AlphaBeta& v, float dt) {
        constexpr int kSub = 20;
        const float h = dt / kSub;
        for (int k = 0; k < kSub; ++k) {
            const mc::AlphaBeta e = emf();
            i.alpha += (v.alpha - kR * i.alpha - e.alpha) / kL * h;
            i.beta += (v.beta - kR * i.beta - e.beta) / kL * h;
            theta = mc::wrap_angle(theta + w * h);
        }
    }
};

float angle_of(const mc::AlphaBeta& e) { return mc::wrap_angle(std::atan2(-e.alpha, e.beta)); }

}  // namespace

TEST_CASE(observer_tracks_emf_with_known_speed) {
    SpinningMotor m{440.0f};
    mc::BackEmfObserver obs{kR, kL, kObserverWo};
    for (int k = 0; k < 1600; ++k) {  // 100 ms
        const mc::AlphaBeta v = m.drive_voltage();
        obs.update(m.i, v, m.w, kDt);
        m.advance(v, kDt);
    }
    const mc::AlphaBeta e = m.emf();
    const float mag = kLambda * m.w;
    CHECK_NEAR(obs.emf().alpha, e.alpha, 0.03 * mag);
    CHECK_NEAR(obs.emf().beta, e.beta, 0.03 * mag);
}

TEST_CASE(pll_locks_to_ideal_emf) {
    constexpr float w = 440.0f;
    mc::EmfPll pll{mc::pll_gains(kPllWn), 0.05f};
    pll.reset(0.0f, 0.0f);
    float theta = 1.0f;
    for (int k = 0; k < 8000; ++k) {  // 0.5 s
        theta = mc::wrap_angle(theta + w * kDt);
        pll.update({-kLambda * w * std::sin(theta), kLambda * w * std::cos(theta)}, kDt);
    }
    CHECK_NEAR(pll.speed(), w, 1.0);
    CHECK_NEAR(mc::wrap_angle_signed(pll.angle() - (theta + w * kDt)), 0.0, 0.01);
}

TEST_CASE(observer_and_pll_converge_from_zero) {
    SpinningMotor m{440.0f};
    mc::BackEmfObserver obs{kR, kL, kObserverWo};
    mc::EmfPll pll{mc::pll_gains(kPllWn), 0.05f};
    pll.reset(0.0f, 0.0f);
    for (int k = 0; k < 8000; ++k) {  // 0.5 s
        const mc::AlphaBeta v = m.drive_voltage();
        obs.update(m.i, v, pll.speed(), kDt);
        pll.update(obs.emf(), kDt);
        m.advance(v, kDt);
    }
    CHECK_NEAR(pll.speed(), m.w, 2.0);
    // Observer state is one step ahead of the sample, the PLL one more.
    CHECK_NEAR(mc::wrap_angle_signed(pll.angle() - (m.theta + m.w * kDt)), 0.0, 0.03);
    CHECK_NEAR(mc::wrap_angle_signed(angle_of(obs.emf()) - m.theta), 0.0, 0.03);
}

TEST_CASE(pll_coasts_below_emf_threshold) {
    mc::EmfPll pll{mc::pll_gains(kPllWn), 0.05f};
    pll.reset(0.0f, 100.0f);
    for (int k = 0; k < 160; ++k) pll.update({0.01f, 0.0f}, kDt);  // 10 ms
    CHECK_NEAR(pll.speed(), 100.0, 1e-3);
    CHECK_NEAR(pll.angle(), 1.0, 1e-3);
}

TEST_CASE(wrap_angle_signed_range) {
    CHECK_NEAR(mc::wrap_angle_signed(3.5f), 3.5 - 2.0 * mc::kPi, 1e-6);
    CHECK_NEAR(mc::wrap_angle_signed(-3.5f), -3.5 + 2.0 * mc::kPi, 1e-6);
    CHECK_NEAR(mc::wrap_angle_signed(0.5f), 0.5, 1e-6);
}
