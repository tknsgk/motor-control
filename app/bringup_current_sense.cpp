// Stage 1 bring-up: PWM + phase-current sensing.
//
// What it does:
//   1. Starts TIM1 PWM at 16 kHz with the power stage OFF. The timer still
//      triggers the ADC every period.
//   2. Calibrates the zero-current offset of the three phase channels.
//   3. Prints phase currents, bus voltage and temperature over the ST-LINK
//      virtual COM port (115200 8N1) every 200 ms.
//   4. The user button (PC10) toggles the power stage ON/OFF. ON means all three
//      phases switch at a fixed 50 % duty: zero voltage across the motor, so no
//      rotation and (ideally) no current. This checks gate driving and
//      sampling with the power stage active.
//   5. Software overcurrent trip: any phase above kTripAmps switches the power
//      stage OFF and latches a fault. A button press clears it.
//
// No hardware overcurrent protection (comparator -> TIM1 break) yet; keep the
// duty at 50 % in this stage.

#include <array>
#include <cstdint>

#include "analog.hpp"
#include "board.hpp"
#include "current_sense.hpp"
#include "offset_calibrator.hpp"
#include "pwm.hpp"
#include "system.hpp"
#include "text_format.hpp"
#include "uart.hpp"

namespace {

constexpr float kTripAmps = 8.0f;
constexpr std::uint32_t kCalibrationSamples = 2048;  // 128 ms at 16 kHz
constexpr std::uint32_t kReportPeriodMs = 200;
constexpr std::uint32_t kButtonPollMs = 10;
constexpr int kButtonDebouncePolls = 3;

constexpr mc::ShuntCurrentScale kCurrentScale{board::kAdcVref, board::kAdcFullScale, board::kShuntOhm,
                                              board::kCurrentSenseGain};
constexpr mc::DividerVoltageScale kBusScale{board::kAdcVref, board::kAdcFullScale, board::kBusDividerRatio};
constexpr mc::LinearTemperatureScale kTempScale{board::kAdcVref, board::kAdcFullScale, board::kTempV0,
                                                board::kTempT0, board::kTempSlope};

enum class State : std::uint8_t { Calibrating, Off, On, Fault };

volatile State g_state = State::Calibrating;
mc::OffsetCalibrator<3> g_calibrator{kCalibrationSamples};
std::array<std::int32_t, 3> g_offsets{};

// Statistics over one report window, shared with the ADC interrupt.
struct Window {
    float sum[3];
    float peak;  // largest |phase current| seen
    std::uint32_t count;
};
Window g_window{};
float g_fault_amps = 0.0f;

float abs_f(float x) { return x < 0.0f ? -x : x; }

// Runs in the ADC1_2 interrupt, once per PWM period (16 kHz).
void on_sample(const board::current_sense::PhaseRaw& raw) {
    if (g_state == State::Calibrating) {
        if (g_calibrator.add({raw.u, raw.v, raw.w})) {
            g_offsets = g_calibrator.offsets();
            g_state = State::Off;
        }
        return;
    }

    const float i[3] = {
        kCurrentScale.to_amps(raw.u, g_offsets[0]),
        kCurrentScale.to_amps(raw.v, g_offsets[1]),
        kCurrentScale.to_amps(raw.w, g_offsets[2]),
    };

    for (int k = 0; k < 3; ++k) {
        const float a = abs_f(i[k]);
        if (a > g_window.peak) g_window.peak = a;
        if (a > kTripAmps && board::pwm::outputs_enabled()) {
            board::pwm::disable_outputs();
            g_fault_amps = i[k];
            g_state = State::Fault;
        }
        g_window.sum[k] += i[k];
    }
    ++g_window.count;
}

Window take_window() {
    __disable_irq();
    const Window w = g_window;
    g_window = Window{};
    __enable_irq();
    return w;
}

const char* state_name(State s) {
    switch (s) {
        case State::Calibrating: return "CAL";
        case State::Off: return "OFF";
        case State::On: return "ON ";
        case State::Fault: return "FLT";
    }
    return "?";
}

void print_line(mc::TextBuffer& t) {
    t.str("\r\n");
    board::uart::write(t.c_str(), t.size());
    t.clear();
}

void report() {
    const Window w = take_window();
    const float vbus = kBusScale.to_volts(board::current_sense::read_aux(board::current_sense::Aux::BusVoltage));
    const float temp = kTempScale.to_celsius(board::current_sense::read_aux(board::current_sense::Aux::Temperature));

    char buf[128];
    mc::TextBuffer t{buf, sizeof buf};
    t.str(state_name(g_state));
    if (w.count > 0) {
        const float n = static_cast<float>(w.count);
        const float iu = w.sum[0] / n, iv = w.sum[1] / n, iw = w.sum[2] / n;
        t.str(" Iu=").fixed(iu, 3).str(" Iv=").fixed(iv, 3).str(" Iw=").fixed(iw, 3);
        t.str(" sum=").fixed(iu + iv + iw, 3).str(" peak=").fixed(w.peak, 3);
    }
    t.str(" Vbus=").fixed(vbus, 2).str(" T=").fixed(temp, 1);
    print_line(t);
}

void handle_button_press() {
    switch (g_state) {
        case State::Off:
            board::pwm::set_duty_ticks(board::kPwmArr / 2, board::kPwmArr / 2, board::kPwmArr / 2);
            board::pwm::enable_outputs();
            g_state = State::On;
            board::uart::write("power stage ON (50% duty)\r\n");
            break;
        case State::On:
            board::pwm::disable_outputs();
            g_state = State::Off;
            board::uart::write("power stage OFF\r\n");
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
    board::gpio::set_input(GPIOC, 10);  // user button
    board::uart::init();

    board::uart::write("\r\nmotor-control stage 1: PWM + current sense\r\n");

    board::pwm::init();  // outputs stay off
    board::current_sense::init(on_sample);

    while (g_state == State::Calibrating) {
    }
    {
        char buf[96];
        mc::TextBuffer t{buf, sizeof buf};
        // Zero-current level set by the board's bias network (~2.04 V on ESC1).
        constexpr float kVoltsPerCount = mc::volts_per_count(board::kAdcVref, board::kAdcFullScale);
        t.str("offsets U=").integer(g_offsets[0]).str(" V=").integer(g_offsets[1]);
        t.str(" W=").integer(g_offsets[2]).str(" counts (");
        t.fixed(static_cast<float>(g_offsets[0]) * kVoltsPerCount, 3).str(" V)");
        print_line(t);
        t.str("A/count=").fixed(kCurrentScale.amps_per_count(), 5);
        t.str("  press the button to toggle the power stage");
        print_line(t);
    }

    std::uint32_t last_report = board::millis();
    std::uint32_t last_poll = last_report;
    int pressed_polls = 0;
    bool reported_fault = false;

    for (;;) {
        const std::uint32_t now = board::millis();

        if (now - last_poll >= kButtonPollMs) {
            last_poll = now;
            const bool pressed = !board::gpio::read(GPIOC, 10);  // active low
            if (pressed) {
                if (pressed_polls < kButtonDebouncePolls && ++pressed_polls == kButtonDebouncePolls)
                    handle_button_press();
            } else {
                pressed_polls = 0;
            }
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
            report();
        }
    }
}
