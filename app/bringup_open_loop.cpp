// Open-loop V/f rotation (align -> ramp -> 600 rpm). Button: start/stop.

#include <array>
#include <cmath>
#include <cstdint>

#include "analog.hpp"
#include "board.hpp"
#include "current_sense.hpp"
#include "foc/svpwm.hpp"
#include "foc/transforms.hpp"
#include "math.hpp"
#include "offset_calibrator.hpp"
#include "open_loop.hpp"
#include "pwm.hpp"
#include "system.hpp"
#include "text_format.hpp"
#include "uart.hpp"
#include "wave_capture.hpp"

namespace {

// ---- Motor and profile (SunnySky V2806-KV400, 7 pole pairs) -----------------
constexpr int kPolePairs = 7;
// Back-EMF [V phase peak per electrical rad/s] from Kv = 400 rpm/V.
constexpr float kLambda = 60.0f / (mc::kTwoPi * 400.0f * mc::kSqrt3 * kPolePairs);  // ~1.97e-3

constexpr mc::OpenLoopProfile kProfile{
    .align_s = 0.5f,
    .align_volts = 0.6f,   // ~1.5 A in phase a at standstill
    .ramp_s = 3.0f,
    .target_erad_s = mc::rpm_to_erad_s(600.0f, kPolePairs),
    .boost_volts = 0.5f,
    .volts_per_erad_s = kLambda,
    .max_volts = 3.0f,     // far below Vbus / sqrt(3)
};

constexpr float kTripAmps = 8.0f;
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
volatile float g_vbus = 15.0f;  // updated from the main loop

struct Window {
    float sum_amplitude;  // sum of |I| (alpha-beta vector length)
    float peak;           // largest |phase current|
    std::uint32_t count;
};
Window g_window{};
mc::WaveCapture<1024> g_wave;  // 64 ms
float g_fault_amps = 0.0f;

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

// ADC interrupt, 16 kHz: measure, then set the next duties.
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
    if (peak > kTripAmps && board::pwm::outputs_enabled()) {
        stop_power_stage();
        g_fault_amps = peak;
        g_state = State::Fault;
    }

    g_wave.add(i.a, i.b, i.c);
    const mc::AlphaBeta iab = mc::clarke(i);
    g_window.sum_amplitude += std::sqrt(iab.alpha * iab.alpha + iab.beta * iab.beta);
    if (peak > g_window.peak) g_window.peak = peak;
    ++g_window.count;

    if (g_state == State::Running) {
        g_drive.step(kDt);
        apply_duty(mc::svpwm(g_drive.voltage(), g_vbus));
    }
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
    char buf[128];
    mc::TextBuffer t{buf, sizeof buf};
    t.str(state_name());
    t.str(" rpm=").fixed(mc::erad_s_to_rpm(g_drive.speed_erad_s(), kPolePairs), 0);
    t.str(" V=").fixed(g_drive.volts(), 2);
    if (w.count > 0) {
        t.str(" |I|=").fixed(w.sum_amplitude / static_cast<float>(w.count), 3);
        t.str(" Ipk=").fixed(w.peak, 2);
    }
    t.str(" Vbus=").fixed(g_vbus, 2).str(" T=").fixed(temp, 1);
    print_line(t);
}

void handle_button_press() {
    switch (g_state) {
        case State::Off:
            g_drive.start();  // drive state is only touched by the ISR while Running
            board::pwm::set_duty_ticks(board::kPwmArr / 2, board::kPwmArr / 2, board::kPwmArr / 2);
            g_state = State::Running;
            board::pwm::enable_outputs();
            board::uart::write("start: align, ramp to 600 rpm\r\n");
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
    board::uart::write("\r\nmotor-control: open-loop V/f\r\n");

    board::pwm::init();
    board::current_sense::init(on_sample);
    while (g_state == State::Calibrating) {
    }
    {
        char buf[96];
        mc::TextBuffer t{buf, sizeof buf};
        t.str("offsets U=").integer(g_offsets[0]).str(" V=").integer(g_offsets[1]);
        t.str(" W=").integer(g_offsets[2]).str("  press the button to start/stop");
        print_line(t);
    }

    std::uint32_t last_report = board::millis();
    std::uint32_t last_poll = last_report;
    int pressed_polls = 0;
    bool reported_fault = false;
    float temp = 0.0f;
    std::uint32_t run_since = 0;
    bool captured = false;

    for (;;) {
        const std::uint32_t now = board::millis();

        if (now - last_poll >= kButtonPollMs) {
            last_poll = now;
            // Bus voltage feeds the SVPWM scaling, so refresh it often.
            g_vbus = kBusScale.to_volts(board::current_sense::read_aux(board::current_sense::Aux::BusVoltage));

            const bool pressed = !board::gpio::read(GPIOC, 10);
            if (pressed) {
                if (pressed_polls < kButtonDebouncePolls && ++pressed_polls == kButtonDebouncePolls)
                    handle_button_press();
            } else {
                pressed_polls = 0;
            }
        }

        // Capture once per start, 1 s into the constant-speed phase.
        const bool running = g_state == State::Running && g_drive.phase() == mc::OpenLoopDrive::Phase::Run;
        if (!running) {
            run_since = now;
            if (g_state != State::Running) captured = false;
        } else if (!captured && now - run_since >= 1000) {
            g_wave.arm("vf", mc::erad_s_to_rpm(g_drive.speed_erad_s(), kPolePairs));
            captured = true;
        }
        if (g_wave.full()) {
            g_wave.print(static_cast<int>(board::kPwmHz), [](const char* d, std::size_t n) { board::uart::write(d, n); });
        }

        if (g_state == State::Fault && !reported_fault) {
            char buf[64];
            mc::TextBuffer t{buf, sizeof buf};
            t.str("OVERCURRENT trip at ").fixed(g_fault_amps, 2).str(" A, power stage OFF");
            print_line(t);
            reported_fault = true;
        } else if (g_state != State::Fault) {
            reported_fault = false;
        }

        if (now - last_report >= kReportPeriodMs) {
            last_report = now;
            temp = kTempScale.to_celsius(board::current_sense::read_aux(board::current_sense::Aux::Temperature));
            report(temp);
        }
    }
}
