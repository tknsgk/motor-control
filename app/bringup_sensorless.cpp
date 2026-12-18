// Sensorless FOC: I/f start, then hand-over to the back-EMF observer + PLL angle
// with a speed PI loop (600 -> 1200 rpm).

#include <array>
#include <cmath>
#include <cstdint>

#include "analog.hpp"
#include "back_emf_observer.hpp"
#include "board.hpp"
#include "current_sense.hpp"
#include "emf_pll.hpp"
#include "foc/current_controller.hpp"
#include "foc/svpwm.hpp"
#include "foc/transforms.hpp"
#include "math.hpp"
#include "offset_calibrator.hpp"
#include "open_loop.hpp"
#include "pwm.hpp"
#include "sunnysky_v2806.hpp"
#include "system.hpp"
#include "text_format.hpp"
#include "uart.hpp"

namespace {

using motor::kLambda;
using motor::kLphase;
using motor::kPolePairs;
using motor::kRphase;

// ---- Current loop -------------------------------------------------------------
constexpr float kBandwidthRadS = mc::kTwoPi * 500.0f;
constexpr mc::PiGains kCurrentGains = mc::current_loop_gains(kRphase, kLphase, kBandwidthRadS);
constexpr float kVmax = 4.0f;        // limit on |Vdq|, below Vbus / sqrt(3)
constexpr float kIfAmps = 2.0f;      // current vector magnitude while dragging
// Alignment: Id ramps 0 -> kStepFromAmps, then steps to kIfAmps with the rotor
// already on the d axis, so the step produces no torque.
constexpr float kAlignRampS = 0.3f;
constexpr float kStepFromAmps = 1.0f;
constexpr float kStepAtS = 0.4f;

// ---- Estimation -----------------------------------------------------------------
constexpr float kObserverWo = mc::kTwoPi * 400.0f;
constexpr mc::PllGains kPllGains = mc::pll_gains(mc::kTwoPi * 40.0f);
constexpr float kPllEmin = 0.05f;  // V, ~25 rpm

// ---- Hand-over and speed loop -----------------------------------------------------
// Hand over once the estimate has matched the I/f angle and speed for kLockS.
constexpr float kLockAngleRad = 5.0f * mc::kPi / 180.0f;
constexpr float kLockSpeedTol = 0.05f;   // relative
constexpr float kLockS = 0.2f;
constexpr float kIdFadeS = 0.5f;         // Id -> 0 after the hand-over
constexpr float kSpeedFromRpm = 600.0f;
constexpr float kSpeedToRpm = 1200.0f;
constexpr float kSpeedRampS = 2.0f;      // starts after the Id fade
// Speed step for identification: kStepRpm added kStepAfterS after the ramp.
constexpr float kStepAfterS = 1.0f;
constexpr float kStepRpm = 300.0f;
constexpr int kCaptureDecimation = 16;   // 1 kHz
constexpr int kCaptureSamples = 400;
// Electrical acceleration per q-axis amp [erad/s^2 per A].
constexpr float kSpeedPlantGain = kPolePairs * motor::kTorquePerAmp / motor::kInertia;
constexpr mc::PiGains kSpeedGains = mc::speed_loop_gains(kSpeedPlantGain, mc::kTwoPi * 10.0f);
constexpr float kIqMax = 2.0f;
constexpr float kMinClosedRpm = 300.0f;  // below: estimate unreliable -> fault
constexpr float kMaxRpm = 2000.0f;

constexpr mc::OpenLoopProfile kProfile{
    .align_s = 0.5f,
    .align_volts = 0.0f,      // voltage fields unused: the current loop sets the voltage
    .ramp_s = 3.0f,
    .target_erad_s = mc::rpm_to_erad_s(600.0f, kPolePairs),
    .boost_volts = 0.0f,
    .volts_per_erad_s = 0.0f,
    .max_volts = 0.0f,
    .s_curve = true,
};

// ---- Protection and timing ------------------------------------------------------
constexpr float kTripAmps = 8.0f;
constexpr float kVbusMin = 8.0f;
constexpr float kVbusMax = 18.4f;
constexpr float kDt = 1.0f / static_cast<float>(board::kPwmHz);
constexpr std::uint32_t kCalibrationSamples = 2048;
constexpr std::uint32_t kReportPeriodMs = 200;
constexpr std::uint32_t kButtonPollMs = 10;
constexpr int kButtonDebouncePolls = 3;

constexpr mc::ShuntCurrentScale kCurrentScale{board::kAdcVref, board::kAdcFullScale, board::kShuntOhm,
                                              board::kCurrentSenseGain};
constexpr mc::DividerVoltageScale kBusScale{board::kAdcVref, board::kAdcFullScale, board::kBusDividerRatio};
constexpr mc::LinearTemperatureScale kTempScale{board::kAdcVref, board::kAdcFullScale, board::kTempV0,
                                                board::kTempT0, board::kTempSlope};

enum class State : std::uint8_t { Calibrating, Off, Running, Fault };

volatile State g_state = State::Calibrating;
mc::OffsetCalibrator<3> g_calibrator{kCalibrationSamples};
std::array<std::int32_t, 3> g_offsets{};
mc::OpenLoopDrive g_drive{kProfile};
mc::CurrentController g_current{kCurrentGains, kVmax};
mc::BackEmfObserver g_observer{kRphase, kLphase, kObserverWo};
mc::EmfPll g_pll{kPllGains, kPllEmin};
mc::AlphaBeta g_v_acting{0.0f, 0.0f};  // voltage acting until the next sample
mc::PiController g_speed_pi{kSpeedGains, -kIqMax, kIqMax};

enum class Mode : std::uint8_t { InjectedAngle, Sensorless };
volatile Mode g_mode = Mode::InjectedAngle;
std::uint32_t g_lock_ticks = 0;
float g_closed_since = 0.0f;  // s
float g_id_handover = 0.0f;
volatile float g_speed_ref = 0.0f;  // erad/s, sensorless mode
volatile float g_handover_dtheta = 0.0f;
volatile bool g_handover_event = false;
volatile float g_vbus = 15.0f;

// sin/cos of the angle used for the PWM currently being applied.
float g_sin = 0.0f;
float g_cos = 1.0f;

struct Window {
    float id, iq, vd, vq;  // sums
    float w_ref, w_est, dtheta, emf;  // sums
    float peak;
    std::uint32_t count;
};
Window g_window{};

std::uint32_t g_ticks = 0;  // PWM periods since start

struct CaptureSample {
    float w_est, iq;
};
std::array<CaptureSample, kCaptureSamples> g_capture{};
volatile int g_capture_len = 0;
int g_capture_div = 0;

float g_fault_value = 0.0f;
const char* volatile g_fault_reason = "";

float abs_f(float x) { return x < 0.0f ? -x : x; }

void apply_duty(const mc::Duty& d) {
    const auto ticks = [](float duty) { return static_cast<std::uint16_t>(duty * board::kPwmArr + 0.5f); };
    board::pwm::set_duty_ticks(ticks(d.a), ticks(d.b), ticks(d.c));
}

void stop_power_stage() {
    board::pwm::disable_outputs();
    board::pwm::set_duty_ticks(board::kPwmArr / 2, board::kPwmArr / 2, board::kPwmArr / 2);
    g_drive.stop();
}

void trip(const char* reason, float value) {
    stop_power_stage();
    g_fault_reason = reason;
    g_fault_value = value;
    g_state = State::Fault;
}

// ADC1_2 interrupt, 16 kHz.
void on_sample(const board::current_sense::PhaseRaw& raw) {
    if (g_state == State::Calibrating) {
        if (g_calibrator.add({raw.u, raw.v, raw.w})) {
            g_offsets = g_calibrator.offsets();
            g_state = State::Off;
        }
        return;
    }

    const mc::Abc i{
        kCurrentScale.to_amps(raw.u, g_offsets[0]),
        kCurrentScale.to_amps(raw.v, g_offsets[1]),
        kCurrentScale.to_amps(raw.w, g_offsets[2]),
    };
    const float peak = mc::max3(abs_f(i.a), abs_f(i.b), abs_f(i.c));
    if (peak > kTripAmps && board::pwm::outputs_enabled()) trip("overcurrent [A]", peak);
    if (peak > g_window.peak) g_window.peak = peak;

    if (g_state != State::Running) return;

    // Currents were sampled during the PWM built with (g_sin, g_cos).
    const mc::AlphaBeta iab = mc::clarke(i);
    const mc::Dq idq = mc::park(iab, g_sin, g_cos);

    g_observer.update(iab, g_v_acting, g_pll.speed(), kDt);
    g_pll.update(g_observer.emf(), kDt);
    const float w_est = g_pll.speed();
    const float t = static_cast<float>(g_ticks++) * kDt;

    mc::Dq vdq;
    float angle;
    float dtheta = 0.0f;
    if (g_mode == Mode::InjectedAngle) {
        const float id_ref = t >= kStepAtS ? kIfAmps : kStepFromAmps * mc::clamp(t / kAlignRampS, 0.0f, 1.0f);
        vdq = g_current.update({id_ref, 0.0f}, idq, kDt);
        g_drive.step(kDt);
        angle = g_drive.angle();

        dtheta = mc::wrap_angle_signed(angle - g_pll.angle());
        const float w_if = g_drive.speed_erad_s();
        const bool locked = g_drive.phase() == mc::OpenLoopDrive::Phase::Run && abs_f(dtheta) < kLockAngleRad &&
                            abs_f(w_est - w_if) < kLockSpeedTol * w_if;
        g_lock_ticks = locked ? g_lock_ticks + 1 : 0;
        if (g_lock_ticks >= static_cast<std::uint32_t>(kLockS / kDt)) {
            // Same current and voltage vectors, expressed in the estimated frame.
            const float c = std::cos(dtheta);
            const float s = std::sin(dtheta);
            g_id_handover = id_ref * c;
            g_current.preset({vdq.d * c - vdq.q * s, vdq.d * s + vdq.q * c});
            g_speed_pi.reset(id_ref * s);
            g_speed_ref = w_if;
            g_closed_since = t;
            g_handover_dtheta = dtheta;
            g_handover_event = true;
            g_mode = Mode::Sensorless;
        }
    } else {
        const float tc = t - g_closed_since;
        const float id_ref = g_id_handover * mc::clamp(1.0f - tc / kIdFadeS, 0.0f, 1.0f);
        const float ramp = mc::clamp((tc - kIdFadeS) / kSpeedRampS, 0.0f, 1.0f);
        const bool stepped = tc >= kIdFadeS + kSpeedRampS + kStepAfterS;
        const float rpm_ref = kSpeedFromRpm + (kSpeedToRpm - kSpeedFromRpm) * ramp + (stepped ? kStepRpm : 0.0f);
        g_speed_ref = mc::rpm_to_erad_s(rpm_ref, kPolePairs);
        const float iq_ref = g_speed_pi.update(g_speed_ref - w_est, kDt);

        // Capture from 10 ms before the step.
        if (tc >= kIdFadeS + kSpeedRampS + kStepAfterS - 0.01f && g_capture_len < kCaptureSamples &&
            ++g_capture_div >= kCaptureDecimation) {
            g_capture_div = 0;
            g_capture[g_capture_len] = {w_est, idq.q};
            g_capture_len = g_capture_len + 1;
        }
        vdq = g_current.update({id_ref, iq_ref}, idq, kDt);
        angle = g_pll.angle();

        const float rpm_est = mc::erad_s_to_rpm(w_est, kPolePairs);
        if (rpm_est < kMinClosedRpm) trip("estimate lost [rpm]", rpm_est);
        if (rpm_est > kMaxRpm) trip("overspeed [rpm]", rpm_est);
    }

    g_sin = std::sin(angle);
    g_cos = std::cos(angle);
    const mc::AlphaBeta vab = mc::inverse_park(vdq, g_sin, g_cos);
    apply_duty(mc::svpwm(vab, g_vbus));
    g_v_acting = vab;  // PWM preload: acts from the next period

    g_window.id += idq.d;
    g_window.iq += idq.q;
    g_window.vd += vdq.d;
    g_window.vq += vdq.q;
    const mc::AlphaBeta e = g_observer.emf();
    g_window.w_ref += g_mode == Mode::Sensorless ? g_speed_ref : g_drive.speed_erad_s();
    g_window.w_est += g_pll.speed();
    g_window.dtheta += dtheta;
    g_window.emf += std::sqrt(e.alpha * e.alpha + e.beta * e.beta);
    ++g_window.count;
}

Window take_window() {
    __disable_irq();
    const Window w = g_window;
    g_window = Window{};
    __enable_irq();
    return w;
}

const char* state_name() {
    switch (g_state) {
        case State::Calibrating: return "CAL  ";
        case State::Off: return "OFF  ";
        case State::Fault: return "FAULT";
        case State::Running:
            if (g_mode == Mode::Sensorless) return "SLESS";
            switch (g_drive.phase()) {
                case mc::OpenLoopDrive::Phase::Align: return "ALIGN";
                case mc::OpenLoopDrive::Phase::Ramp: return "RAMP ";
                case mc::OpenLoopDrive::Phase::Run: return "RUN  ";
                case mc::OpenLoopDrive::Phase::Stopped: return "STOP ";
            }
    }
    return "?";
}

void print_line(mc::TextBuffer& t) {
    t.str("\r\n");
    board::uart::write(t.c_str(), t.size());
    t.clear();
}

void report(float temp) {
    const Window w = take_window();
    char buf[200];
    mc::TextBuffer t{buf, sizeof buf};
    t.str(state_name());
    if (w.count > 0) {
        const float n = static_cast<float>(w.count);
        t.str(" ref=").fixed(mc::erad_s_to_rpm(w.w_ref / n, kPolePairs), 0);
        t.str(" Id=").fixed(w.id / n, 3).str(" Iq=").fixed(w.iq / n, 3);
        t.str(" Vd=").fixed(w.vd / n, 2).str(" Vq=").fixed(w.vq / n, 2);
        t.str(" est_rpm=").fixed(mc::erad_s_to_rpm(w.w_est / n, kPolePairs), 0);
        t.str(" dth=").fixed(w.dtheta / n * 180.0f / mc::kPi, 1);
        t.str(" E=").fixed(w.emf / n, 3).str("/").fixed(kLambda * w.w_est / n, 3);
    }
    t.str(" Ipk=").fixed(w.peak, 2).str(" T=").fixed(temp, 1);
    print_line(t);
}

void start() {
    g_current.reset();
    g_drive.start();
    g_sin = 0.0f;
    g_cos = 1.0f;
    g_observer.reset();
    g_pll.reset(0.0f, 0.0f);
    g_v_acting = {0.0f, 0.0f};
    g_speed_pi.reset();
    g_mode = Mode::InjectedAngle;
    g_lock_ticks = 0;
    g_ticks = 0;
    g_capture_len = 0;
    g_capture_div = 0;
    board::pwm::set_duty_ticks(board::kPwmArr / 2, board::kPwmArr / 2, board::kPwmArr / 2);
    g_state = State::Running;
    board::pwm::enable_outputs();
}

void handle_button_press() {
    switch (g_state) {
        case State::Off:
            start();
            board::uart::write("start: align, I/f to 600 rpm, hand-over, speed loop to 1200 rpm\r\n");
            break;
        case State::Running:
            g_state = State::Off;
            stop_power_stage();
            board::uart::write("stop\r\n");
            break;
        case State::Fault:
            g_state = State::Off;
            board::uart::write("fault cleared\r\n");
            break;
        case State::Calibrating:
            break;
    }
}

}  // namespace

int main() {
    board::init_clock();
    board::init_systick();
    board::gpio::enable_clocks();
    board::gpio::set_input(GPIOC, 10);
    board::uart::init();
    board::uart::write("\r\nmotor-control: sensorless FOC (I/f start, observer + PLL)\r\n");

    board::pwm::init();
    board::current_sense::init(on_sample);
    while (g_state == State::Calibrating) {
    }
    {
        char buf[112];
        mc::TextBuffer t{buf, sizeof buf};
        t.str("offsets U=").integer(g_offsets[0]).str(" V=").integer(g_offsets[1]).str(" W=").integer(g_offsets[2]);
        print_line(t);
        t.str("current PI kp=").fixed(kCurrentGains.kp, 3).str(" V/A ki=").fixed(kCurrentGains.ki, 0);
        t.str(" V/(A*s)  press the button to start/stop");
        print_line(t);
    }

    std::uint32_t last_report = board::millis();
    std::uint32_t last_poll = last_report;
    int pressed_polls = 0;
    bool reported_fault = false;
    bool capture_printed = false;

    for (;;) {
        const std::uint32_t now = board::millis();

        if (now - last_poll >= kButtonPollMs) {
            last_poll = now;
            const float vbus = kBusScale.to_volts(board::current_sense::read_aux(board::current_sense::Aux::BusVoltage));
            g_vbus = vbus;
            if (g_state == State::Running && (vbus < kVbusMin || vbus > kVbusMax)) trip("bus voltage [V]", vbus);

            const bool pressed = !board::gpio::read(GPIOC, 10);
            if (pressed) {
                if (pressed_polls < kButtonDebouncePolls && ++pressed_polls == kButtonDebouncePolls) {
                    if (g_state == State::Off) capture_printed = false;
                    handle_button_press();
                }
            } else {
                pressed_polls = 0;
            }
        }

        if (!capture_printed && g_capture_len >= kCaptureSamples) {
            capture_printed = true;
            char buf[64];
            mc::TextBuffer t{buf, sizeof buf};
            t.str("SSTEP n t_ms rpm iq  (ref +").fixed(kStepRpm, 0).str(" rpm at t=10 ms)");
            print_line(t);
            for (int n = 0; n < kCaptureSamples; ++n) {
                t.str("SSTEP ").integer(n).str(" ").integer(n);
                t.str(" ").fixed(mc::erad_s_to_rpm(g_capture[n].w_est, kPolePairs), 1);
                t.str(" ").fixed(g_capture[n].iq, 3);
                print_line(t);
            }
        }

        if (g_handover_event) {
            g_handover_event = false;
            char buf[64];
            mc::TextBuffer t{buf, sizeof buf};
            t.str("hand-over to sensorless, dth=").fixed(g_handover_dtheta * 180.0f / mc::kPi, 1).str(" deg");
            print_line(t);
        }

        if (g_state == State::Fault && !reported_fault) {
            char buf[64];
            mc::TextBuffer t{buf, sizeof buf};
            t.str("FAULT ").str(g_fault_reason).str(" ").fixed(g_fault_value, 2).str(", power stage OFF");
            print_line(t);
            reported_fault = true;
        } else if (g_state != State::Fault) {
            reported_fault = false;
        }

        if (now - last_report >= kReportPeriodMs) {
            last_report = now;
            report(kTempScale.to_celsius(board::current_sense::read_aux(board::current_sense::Aux::Temperature)));
        }
    }
}
