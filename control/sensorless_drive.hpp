// Sensorless FOC sequence: align -> I/f ramp -> hand-over -> speed loop -> stop.
// Reference: MCSDK mc_tasks_foc.c, revup_ctrl.c
#pragma once

#include <cmath>
#include <cstdint>

#include "back_emf_observer.hpp"
#include "emf_pll.hpp"
#include "foc/current_controller.hpp"
#include "foc/transforms.hpp"
#include "math.hpp"
#include "open_loop.hpp"
#include "pi_controller.hpp"

namespace mc {

struct SensorlessConfig {
    int pole_pairs;
    float r_ohm;
    float l_henry;
    float lambda;            // flux linkage [V s/rad]
    PiGains current_gains;
    float vmax;              // |Vdq| limit
    float observer_wo;       // observer error poles [rad/s]
    PllGains pll_gains;
    float pll_emin;          // V
    PiGains speed_gains;     // A per erad/s
    float iq_max;
    float start_amps;        // Id during alignment and I/f
    float align_ramp_s;      // Id 0 -> start_amps
    float align_s;
    float if_ramp_s;         // 0 -> handover_rpm, S-curve
    float handover_rpm;
    float lock_angle_rad;    // hand-over when the estimate matches the I/f angle...
    float lock_speed_tol;    // ...and speed (relative)...
    float lock_emf_tol;      // ...and |EMF| matches lambda * w (relative)...
    float lock_s;            // ...for this long
    float lock_timeout_s;    // at handover_rpm without lock -> fault
    float id_fade_s;         // Id -> 0 after the hand-over
    float accel_rpm_s;       // speed reference slew rate
    float run_min_rpm;       // speed command range
    float run_max_rpm;
    float stop_rpm;          // stop: decelerate to this, then coast
    float min_rpm;           // estimate below this while running -> fault
    float max_rpm;           // estimate above this -> fault
    // Angle correction after the hand-over, in PWM periods at the estimated
    // speed: angle = PLL angle + angle_lead_periods * w * dt.
    float angle_lead_periods;
};

class SensorlessDrive {
public:
    enum class State : std::uint8_t { Idle, Align, OpenLoop, Run, Stopping, Fault };
    enum class Fault : std::uint8_t { None, NoLock, EstimateLost, Overspeed };

    explicit constexpr SensorlessDrive(const SensorlessConfig& c)
        : c_(c),
          ol_(OpenLoopProfile{
              .align_s = c.align_s,
              .align_volts = 0.0f,
              .ramp_s = c.if_ramp_s,
              .target_erad_s = rpm_to_erad_s(c.handover_rpm, c.pole_pairs),
              .boost_volts = 0.0f,
              .volts_per_erad_s = 0.0f,
              .max_volts = 0.0f,
              .s_curve = true,
          }),
          current_(c.current_gains, c.vmax),
          observer_(c.r_ohm, c.l_henry, c.observer_wo),
          pll_(c.pll_gains, c.pll_emin),
          speed_pi_(c.speed_gains, -c.iq_max, c.iq_max),
          lead_(c.angle_lead_periods) {}

    // From Idle or Fault.
    void start() {
        if (active()) return;
        current_.reset();
        observer_.reset();
        pll_.reset(0.0f, 0.0f);
        speed_pi_.reset();
        ol_.start();
        sin_ = 0.0f;
        cos_ = 1.0f;
        v_acting_ = {0.0f, 0.0f};
        idq_ = idq_ref_ = vdq_ = {0.0f, 0.0f};
        t_ = lock_t_ = at_speed_t_ = 0.0f;
        dtheta_ = 0.0f;
        fault_ = Fault::None;
        state_ = State::Align;
    }

    void stop() {
        if (state_ == State::Run) {
            state_ = State::Stopping;
        } else if (state_ == State::Align || state_ == State::OpenLoop) {
            off(State::Idle);
        }
    }

    // Outputs off at once (external fault).
    void abort() { off(State::Idle); }

    void set_speed_rpm(float rpm) { command_rpm_ = rpm; }
    float command_rpm() const { return command_rpm_; }
    void set_angle_lead(float periods) { lead_ = periods; }
    float angle_lead() const { return lead_; }

    // Tuning while running.
    void set_current_gains(PiGains g) { current_.set_gains(g); }
    PiGains current_gains() const { return current_.gains(); }
    void set_speed_gains(PiGains g) { speed_pi_.set_gains(g); }
    PiGains speed_gains() const { return speed_pi_.gains(); }
    void set_iq_max(float a) {
        c_.iq_max = a;
        speed_pi_.set_limits(-a, a);
    }
    float iq_max() const { return c_.iq_max; }
    void set_accel_rpm_s(float a) { c_.accel_rpm_s = a; }
    float accel_rpm_s() const { return c_.accel_rpm_s; }

    // One PWM period. i: currents sampled now. Returns the voltage for the next period.
    AlphaBeta step(const AlphaBeta& i, float dt) {
        if (!active()) return {0.0f, 0.0f};

        idq_ = park(i, sin_, cos_);
        observer_.update(i, v_acting_, pll_.speed(), dt);
        pll_.update(observer_.emf(), dt);
        t_ += dt;

        float angle;
        if (state_ == State::Align || state_ == State::OpenLoop) {
            const float id_ref = c_.start_amps * clamp(t_ / c_.align_ramp_s, 0.0f, 1.0f);
            idq_ref_ = {id_ref, 0.0f};
            vdq_ = current_.update(idq_ref_, idq_, dt);
            ol_.step(dt);
            angle = ol_.angle();
            if (ol_.phase() != OpenLoopDrive::Phase::Align) state_ = State::OpenLoop;
            dtheta_ = wrap_angle_signed(angle - pll_.angle());
            if (ol_.phase() == OpenLoopDrive::Phase::Run) {
                at_speed_t_ += dt;
                const float w_if = ol_.speed_erad_s();
                const AlphaBeta& e = observer_.emf();
                const float e_mag = std::sqrt(e.alpha * e.alpha + e.beta * e.beta);
                const float e_expected = c_.lambda * w_if;
                const bool locked = std::fabs(dtheta_) < c_.lock_angle_rad &&
                                    std::fabs(pll_.speed() - w_if) < c_.lock_speed_tol * w_if &&
                                    std::fabs(e_mag - e_expected) < c_.lock_emf_tol * e_expected;
                lock_t_ = locked ? lock_t_ + dt : 0.0f;
                if (lock_t_ >= c_.lock_s) {
                    hand_over(id_ref);
                } else if (at_speed_t_ >= c_.lock_timeout_s) {
                    return fail(Fault::NoLock);
                }
            }
        } else {
            const float tc = t_ - closed_since_;
            const float id_ref = id_handover_ * clamp(1.0f - tc / c_.id_fade_s, 0.0f, 1.0f);
            const float target =
                state_ == State::Stopping ? c_.stop_rpm : clamp(command_rpm_, c_.run_min_rpm, c_.run_max_rpm);
            const float max_step = c_.accel_rpm_s * dt;
            ref_rpm_ += clamp(target - ref_rpm_, -max_step, max_step);

            const float rpm_est = speed_rpm();
            if (state_ == State::Stopping && ref_rpm_ <= c_.stop_rpm && rpm_est < 1.1f * c_.stop_rpm) {
                off(State::Idle);
                return {0.0f, 0.0f};
            }
            if (rpm_est < c_.min_rpm) return fail(Fault::EstimateLost);
            if (rpm_est > c_.max_rpm) return fail(Fault::Overspeed);

            const float iq_ref = speed_pi_.update(rpm_to_erad_s(ref_rpm_, c_.pole_pairs) - pll_.speed(), dt);
            idq_ref_ = {id_ref, iq_ref};
            vdq_ = current_.update(idq_ref_, idq_, dt);
            angle = wrap_angle(pll_.angle() + lead_ * pll_.speed() * dt);
            dtheta_ = 0.0f;
        }

        sin_ = std::sin(angle);
        cos_ = std::cos(angle);
        v_acting_ = inverse_park(vdq_, sin_, cos_);
        return v_acting_;
    }

    bool active() const { return state_ != State::Idle && state_ != State::Fault; }
    State state() const { return state_; }
    Fault fault() const { return fault_; }
    const Dq& current_dq() const { return idq_; }
    const Dq& current_reference() const { return idq_ref_; }
    const Dq& voltage_dq() const { return vdq_; }
    float speed_rpm() const { return erad_s_to_rpm(pll_.speed(), c_.pole_pairs); }
    // Speed reference: I/f speed before the hand-over, ramped command after.
    float reference_rpm() const {
        return (state_ == State::Run || state_ == State::Stopping) ? ref_rpm_
                                                                    : erad_s_to_rpm(ol_.speed_erad_s(), c_.pole_pairs);
    }
    float handover_angle_error() const { return handover_dtheta_; }

private:
    void hand_over(float id_ref) {
        // Same current and voltage vectors, expressed in the estimated frame.
        const float c = std::cos(dtheta_);
        const float s = std::sin(dtheta_);
        id_handover_ = id_ref * c;
        current_.preset({vdq_.d * c - vdq_.q * s, vdq_.d * s + vdq_.q * c});
        speed_pi_.reset(id_ref * s);
        ref_rpm_ = erad_s_to_rpm(ol_.speed_erad_s(), c_.pole_pairs);
        closed_since_ = t_;
        handover_dtheta_ = dtheta_;
        state_ = State::Run;
    }

    AlphaBeta fail(Fault f) {
        fault_ = f;
        off(State::Fault);
        return {0.0f, 0.0f};
    }

    void off(State s) {
        state_ = s;
        ol_.stop();
        idq_ref_ = vdq_ = {0.0f, 0.0f};
        v_acting_ = {0.0f, 0.0f};
    }

    SensorlessConfig c_;
    OpenLoopDrive ol_;
    CurrentController current_;
    BackEmfObserver observer_;
    EmfPll pll_;
    PiController speed_pi_;

    State state_ = State::Idle;
    Fault fault_ = Fault::None;
    float command_rpm_ = 0.0f;
    float ref_rpm_ = 0.0f;
    float sin_ = 0.0f;
    float cos_ = 1.0f;
    AlphaBeta v_acting_{0.0f, 0.0f};
    Dq idq_{0.0f, 0.0f};
    Dq idq_ref_{0.0f, 0.0f};
    Dq vdq_{0.0f, 0.0f};
    float t_ = 0.0f;
    float lock_t_ = 0.0f;
    float at_speed_t_ = 0.0f;
    float closed_since_ = 0.0f;
    float id_handover_ = 0.0f;
    float dtheta_ = 0.0f;
    float handover_dtheta_ = 0.0f;
    float lead_;
};

}  // namespace mc
