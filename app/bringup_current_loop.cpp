// dq current PI loop with an imposed angle (I/f).
// Prints the Id step response (STEP lines) after each start.

#include <array>
#include <cmath>
#include <cstdint>

#include "analog.hpp"
#include "board.hpp"
#include "current_sense.hpp"
#include "foc/current_controller.hpp"
#include "foc/svpwm.hpp"
#include "foc/transforms.hpp"
#include "math.hpp"
#include "offset_calibrator.hpp"
#include "open_loop.hpp"
#include "pwm.hpp"
#include "system.hpp"
#include "text_format.hpp"
#include "uart.hpp"

namespace {

// ---- Motor: SunnySky V2806-KV400 ----------------------------------------------
constexpr int kPolePairs = 7;
constexpr float kRphase = 0.4f;      // ohm, phase incl. wiring and switches
constexpr float kLphase = 148e-6f;   // henry, catalog 296 uH taken as line-to-line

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
constexpr int kCaptureSamples = 160;  // 10 ms at 16 kHz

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
volatile float g_vbus = 15.0f;

// sin/cos of the angle used for the PWM currently being applied.
float g_sin = 0.0f;
float g_cos = 1.0f;

struct Window {
    float id, iq, vd, vq;  // sums
    float peak;
    std::uint32_t count;
};
Window g_window{};

struct CaptureSample {
    float id, iq, vd;
};
std::array<CaptureSample, kCaptureSamples> g_capture{};
volatile int g_capture_len = 0;
std::uint32_t g_ticks = 0;  // PWM periods since start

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
    const mc::Dq idq = mc::park(mc::clarke(i), g_sin, g_cos);
    const float t = static_cast<float>(g_ticks++) * kDt;
    const float id_ref = t >= kStepAtS ? kIfAmps : kStepFromAmps * mc::clamp(t / kAlignRampS, 0.0f, 1.0f);
    const mc::Dq vdq = g_current.update({id_ref, 0.0f}, idq, kDt);

    const int n = g_capture_len;
    if (t >= kStepAtS - kDt && n < kCaptureSamples) {
        g_capture[n] = {idq.d, idq.q, vdq.d};
        g_capture_len = n + 1;
    }

    g_drive.step(kDt);
    g_sin = std::sin(g_drive.angle());
    g_cos = std::cos(g_drive.angle());
    apply_duty(mc::svpwm(mc::inverse_park(vdq, g_sin, g_cos), g_vbus));

    g_window.id += idq.d;
    g_window.iq += idq.q;
    g_window.vd += vdq.d;
    g_window.vq += vdq.q;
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
    char buf[140];
    mc::TextBuffer t{buf, sizeof buf};
    t.str(state_name());
    t.str(" rpm=").fixed(mc::erad_s_to_rpm(g_drive.speed_erad_s(), kPolePairs), 0);
    if (w.count > 0) {
        const float n = static_cast<float>(w.count);
        t.str(" Id=").fixed(w.id / n, 3).str(" Iq=").fixed(w.iq / n, 3);
        t.str(" Vd=").fixed(w.vd / n, 2).str(" Vq=").fixed(w.vq / n, 2);
    }
    t.str(" Ipk=").fixed(w.peak, 2).str(" Vbus=").fixed(g_vbus, 2).str(" T=").fixed(temp, 1);
    print_line(t);
}

void print_capture() {
    char buf[64];
    mc::TextBuffer t{buf, sizeof buf};
    t.str("STEP n t_us id iq vd  (Id ref ").fixed(kStepFromAmps, 2).str(" -> ").fixed(kIfAmps, 2).str(" A)");
    print_line(t);
    for (int n = 0; n < kCaptureSamples; ++n) {
        const CaptureSample& s = g_capture[n];
        t.str("STEP ").integer(n).str(" ").integer(n * 1'000'000 / static_cast<int>(board::kPwmHz));
        t.str(" ").fixed(s.id, 3).str(" ").fixed(s.iq, 3).str(" ").fixed(s.vd, 3);
        print_line(t);
    }
}

void start() {
    g_current.reset();
    g_drive.start();
    g_sin = 0.0f;
    g_cos = 1.0f;
    g_capture_len = 0;
    g_ticks = 0;
    board::pwm::set_duty_ticks(board::kPwmArr / 2, board::kPwmArr / 2, board::kPwmArr / 2);
    g_state = State::Running;
    board::pwm::enable_outputs();
}

void handle_button_press() {
    switch (g_state) {
        case State::Off:
            start();
            board::uart::write("start: align, Id step, I/f ramp to 600 rpm\r\n");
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
    board::uart::write("\r\nmotor-control: dq current loop, I/f\r\n");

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
    bool capture_printed = true;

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
            print_capture();
            capture_printed = true;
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
