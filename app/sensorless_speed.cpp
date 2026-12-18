// Sensorless speed control: button start/stop, potentiometer speed command.
// Retries the start after a lost estimate; trips on current, bus voltage,
// temperature and overspeed. Captures phase-current waveforms at the end of
// the I/f ramp and whenever the speed has been steady at a new command.
// Once per start, when steady at >= kSweepMinRpm, sweeps the angle lead and
// prints Vd/Vq/Iq for each value.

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
#include "pwm.hpp"
#include "sensorless_drive.hpp"
#include "sunnysky_v2806.hpp"
#include "system.hpp"
#include "text_format.hpp"
#include "uart.hpp"
#include "wave_capture.hpp"

namespace {

using State = mc::SensorlessDrive::State;
using DriveFault = mc::SensorlessDrive::Fault;

// ---- Drive ----------------------------------------------------------------------
constexpr float kSpeedPlantGain = motor::kPolePairs * motor::kTorquePerAmp / motor::kInertia;

constexpr mc::SensorlessConfig kDriveConfig{
    .pole_pairs = motor::kPolePairs,
    .r_ohm = motor::kRphase,
    .l_henry = motor::kLphase,
    .lambda = motor::kLambda,
    .current_gains = mc::current_loop_gains(motor::kRphase, motor::kLphase, mc::kTwoPi * 500.0f),
    .vmax = 6.0f,
    .observer_wo = mc::kTwoPi * 400.0f,
    .pll_gains = mc::pll_gains(mc::kTwoPi * 40.0f),
    .pll_emin = 0.05f,
    .speed_gains = mc::speed_loop_gains(kSpeedPlantGain, mc::kTwoPi * 10.0f),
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
    // The PLL angle is ahead of the sample by ~1.5 periods (measured: Vd vs lead at 3000 rpm).
    .angle_lead_periods = -1.5f,
};

// ---- Application ------------------------------------------------------------------
constexpr int kMaxStartAttempts = 3;
constexpr std::uint32_t kRetryDelayMs = 1000;
constexpr float kPotFilter = 0.1f;  // per 10 ms poll
constexpr std::uint32_t kSteadyMs = 1000;     // steady this long before a capture
constexpr float kSteadyRpm = 5.0f;
constexpr float kRecaptureRpm = 50.0f;        // new capture once the command moved this far
constexpr float kSweepMinRpm = 2900.0f;
constexpr std::array<float, 7> kSweepLeads{0.0f, -0.5f, -1.0f, -1.5f, -2.0f, -2.5f, -3.0f};
constexpr std::uint32_t kSweepSettleMs = 500;
constexpr std::uint32_t kSweepMeasureMs = 1000;

// ---- Protection and timing ----------------------------------------------------------
constexpr float kTripAmps = 8.0f;
constexpr float kVbusMin = 8.0f;
constexpr float kVbusMax = 18.4f;
constexpr float kTempMax = 70.0f;
constexpr float kDt = 1.0f / static_cast<float>(board::kPwmHz);
constexpr std::uint32_t kCalibrationSamples = 2048;
constexpr std::uint32_t kReportPeriodMs = 200;
constexpr std::uint32_t kPollMs = 10;
constexpr int kButtonDebouncePolls = 3;

constexpr mc::ShuntCurrentScale kCurrentScale{board::kAdcVref, board::kAdcFullScale, board::kShuntOhm,
                                              board::kCurrentSenseGain};
constexpr mc::DividerVoltageScale kBusScale{board::kAdcVref, board::kAdcFullScale, board::kBusDividerRatio};
constexpr mc::LinearTemperatureScale kTempScale{board::kAdcVref, board::kAdcFullScale, board::kTempV0,
                                                board::kTempT0, board::kTempSlope};

volatile bool g_calibrated = false;
mc::OffsetCalibrator<3> g_calibrator{kCalibrationSamples};
std::array<std::int32_t, 3> g_offsets{};
constinit mc::SensorlessDrive g_drive{kDriveConfig};
volatile float g_vbus = 15.0f;
mc::WaveCapture<1024> g_wave;  // 64 ms

// Trip raised in the ISR, handled in the main loop.
const char* volatile g_trip_reason = nullptr;
volatile float g_trip_value = 0.0f;

struct Window {
    float id, iq, vd, vq, ref, est;  // sums
    float peak;
    std::uint32_t count;
};
Window g_window{};
Window g_sweep{};  // separate sums for the angle-lead sweep

float abs_f(float x) { return x < 0.0f ? -x : x; }

// Potentiometer reads full scale at its counter-clockwise end: clockwise = faster.
float pot_to_rpm(float raw) {
    const float x = 1.0f - raw / static_cast<float>(board::kAdcFullScale);
    return kDriveConfig.run_min_rpm + (kDriveConfig.run_max_rpm - kDriveConfig.run_min_rpm) * x;
}

void outputs_off() {
    board::pwm::disable_outputs();
    board::pwm::set_duty_ticks(board::kPwmArr / 2, board::kPwmArr / 2, board::kPwmArr / 2);
}

void apply_duty(const mc::Duty& d) {
    const auto ticks = [](float duty) { return static_cast<std::uint16_t>(duty * board::kPwmArr + 0.5f); };
    board::pwm::set_duty_ticks(ticks(d.a), ticks(d.b), ticks(d.c));
}

// ADC1_2 interrupt, 16 kHz.
void on_sample(const board::current_sense::PhaseRaw& raw) {
    if (!g_calibrated) {
        if (g_calibrator.add({raw.u, raw.v, raw.w})) {
            g_offsets = g_calibrator.offsets();
            g_calibrated = true;
        }
        return;
    }

    const mc::Abc i{
        kCurrentScale.to_amps(raw.u, g_offsets[0]),
        kCurrentScale.to_amps(raw.v, g_offsets[1]),
        kCurrentScale.to_amps(raw.w, g_offsets[2]),
    };
    g_wave.add(i.a, i.b, i.c);
    const float peak = mc::max3(abs_f(i.a), abs_f(i.b), abs_f(i.c));
    if (peak > g_window.peak) g_window.peak = peak;
    if (peak > kTripAmps && g_drive.active()) {
        g_drive.abort();
        outputs_off();
        g_trip_reason = "overcurrent [A]";
        g_trip_value = peak;
        return;
    }
    if (!g_drive.active()) return;

    const mc::AlphaBeta v = g_drive.step(mc::clarke(i), kDt);
    if (!g_drive.active()) {
        outputs_off();
        return;
    }
    apply_duty(mc::svpwm(v, g_vbus));

    const mc::Dq idq = g_drive.current_dq();
    const mc::Dq vdq = g_drive.voltage_dq();
    g_window.id += idq.d;
    g_window.iq += idq.q;
    g_window.vd += vdq.d;
    g_window.vq += vdq.q;
    g_window.ref += g_drive.reference_rpm();
    g_window.est += g_drive.speed_rpm();
    ++g_window.count;
    g_sweep.id += idq.d;
    g_sweep.iq += idq.q;
    g_sweep.vd += vdq.d;
    g_sweep.vq += vdq.q;
    g_sweep.est += g_drive.speed_rpm();
    ++g_sweep.count;
}

Window take(Window& w) {
    __disable_irq();
    const Window out = w;
    w = Window{};
    __enable_irq();
    return out;
}

void start_drive() {
    board::pwm::set_duty_ticks(board::kPwmArr / 2, board::kPwmArr / 2, board::kPwmArr / 2);
    __disable_irq();
    g_drive.start();
    __enable_irq();
    board::pwm::enable_outputs();
}

void stop_drive() {
    __disable_irq();
    g_drive.stop();
    __enable_irq();
    if (!g_drive.active()) outputs_off();
}

void abort_drive() {
    __disable_irq();
    g_drive.abort();
    __enable_irq();
    outputs_off();
}

const char* state_name(State s) {
    switch (s) {
        case State::Idle: return "IDLE ";
        case State::Align: return "ALIGN";
        case State::OpenLoop: return "I/F  ";
        case State::Run: return "RUN  ";
        case State::Stopping: return "STOP ";
        case State::Fault: return "FAULT";
    }
    return "?";
}

const char* fault_name(DriveFault f) {
    switch (f) {
        case DriveFault::None: return "none";
        case DriveFault::NoLock: return "no lock at hand-over";
        case DriveFault::EstimateLost: return "estimate lost";
        case DriveFault::Overspeed: return "overspeed";
    }
    return "?";
}

void print_line(mc::TextBuffer& t) {
    t.str("\r\n");
    board::uart::write(t.c_str(), t.size());
    t.clear();
}

void print_message(const char* a, const char* b = "", int n = -1) {
    char buf[96];
    mc::TextBuffer t{buf, sizeof buf};
    t.str(a).str(b);
    if (n >= 0) t.integer(n);
    print_line(t);
}

}  // namespace

int main() {
    board::init_clock();
    board::init_systick();
    board::gpio::enable_clocks();
    board::gpio::set_input(GPIOC, 10);
    board::uart::init();
    board::uart::write("\r\nmotor-control: sensorless speed control\r\n");

    board::pwm::init();
    board::current_sense::init(on_sample);
    while (!g_calibrated) {
    }
    print_message("button: start/stop, potentiometer: 500..3000 rpm");

    // Operator intent and start attempts; the drive state lives in g_drive.
    bool want_run = false;
    bool latched = false;  // protection trip: wait for a button press
    int attempts = 0;
    std::uint32_t retry_at = 0;
    State last_state = State::Idle;
    bool captured_if = false;
    float captured_rpm = -1.0f;
    std::uint32_t steady_since = 0;
    float rpm_filtered = 0.0f;  // estimated speed, low-passed per poll
    int sweep_step = -1;        // -1: not started, kSweepLeads.size(): done
    std::uint32_t sweep_t0 = 0;
    bool sweep_measuring = false;

    float pot = static_cast<float>(board::current_sense::read_aux(board::current_sense::Aux::Potentiometer));
    float temp = 25.0f;
    float vdda_min = 9.0f;
    float vdda_max = 0.0f;
    int pressed_polls = 0;
    std::uint32_t last_poll = board::millis();
    std::uint32_t last_report = last_poll;

    for (;;) {
        const std::uint32_t now = board::millis();

        if (now - last_poll >= kPollMs) {
            last_poll = now;
            using board::current_sense::Aux;
            g_vbus = kBusScale.to_volts(board::current_sense::read_aux(Aux::BusVoltage));
            temp = kTempScale.to_celsius(board::current_sense::read_aux(Aux::Temperature));
            const float vdda = board::current_sense::read_vdda();
            if (vdda < vdda_min) vdda_min = vdda;
            if (vdda > vdda_max) vdda_max = vdda;
            pot += kPotFilter * (static_cast<float>(board::current_sense::read_aux(Aux::Potentiometer)) - pot);
            const float cmd = pot_to_rpm(pot);
            g_drive.set_speed_rpm(cmd);
            rpm_filtered += kPotFilter * (g_drive.speed_rpm() - rpm_filtered);

            if (g_drive.active() && !g_trip_reason) {
                if (g_vbus < kVbusMin || g_vbus > kVbusMax) {
                    g_trip_reason = "bus voltage [V]";
                    g_trip_value = g_vbus;
                } else if (temp > kTempMax) {
                    g_trip_reason = "temperature [C]";
                    g_trip_value = temp;
                }
            }

            const bool pressed = !board::gpio::read(GPIOC, 10);
            if (pressed) {
                if (pressed_polls < kButtonDebouncePolls && ++pressed_polls == kButtonDebouncePolls) {
                    if (want_run || g_drive.active()) {
                        want_run = false;
                        stop_drive();
                        print_message("stop");
                    } else {
                        want_run = true;
                        latched = false;
                        attempts = 1;
                        captured_if = false;
                        captured_rpm = -1.0f;
                        sweep_step = -1;
                        start_drive();
                        print_message("start, attempt ", "", attempts);
                    }
                }
            } else {
                pressed_polls = 0;
            }
        }

        // Protection trips: power off, no retry.
        if (g_trip_reason) {
            abort_drive();
            char buf[80];
            mc::TextBuffer t{buf, sizeof buf};
            t.str("TRIP ").str(g_trip_reason).str(" ").fixed(g_trip_value, 2).str(", press the button");
            print_line(t);
            g_trip_reason = nullptr;
            want_run = false;
            latched = true;
        }

        // Drive state changes.
        const State s = g_drive.state();
        if (s != last_state) {
            if (s == State::Run) print_message("hand-over to sensorless");
            if (s == State::Fault) {
                const DriveFault f = g_drive.fault();
                print_message("drive fault: ", fault_name(f));
                if (want_run && f != DriveFault::Overspeed && attempts < kMaxStartAttempts) {
                    retry_at = now + kRetryDelayMs;
                } else {
                    want_run = false;
                    latched = true;
                }
            }
            if (s == State::Idle && last_state == State::Stopping) print_message("stopped");
            last_state = s;
        }
        if (want_run && s == State::Fault && static_cast<std::int32_t>(now - retry_at) >= 0) {
            ++attempts;
            start_drive();
            print_message("restart, attempt ", "", attempts);
        }

        // Angle-lead sweep.
        if (s != State::Run && sweep_step >= 0 && sweep_step < static_cast<int>(kSweepLeads.size())) {
            g_drive.set_angle_lead(kDriveConfig.angle_lead_periods);
            sweep_step = static_cast<int>(kSweepLeads.size());
            print_message("LEAD sweep aborted");
        }
        if (s == State::Run && sweep_step < 0 && g_drive.reference_rpm() >= kSweepMinRpm &&
            now - steady_since >= kSteadyMs && abs_f(g_drive.reference_rpm() - rpm_filtered) < kSteadyRpm) {
            sweep_step = 0;
            sweep_t0 = now;
            sweep_measuring = false;
            g_drive.set_angle_lead(kSweepLeads[0]);
            print_message("LEAD c Vd Vq Id Iq rpm  (c in PWM periods)");
        }
        if (s == State::Run && sweep_step >= 0 && sweep_step < static_cast<int>(kSweepLeads.size())) {
            if (!sweep_measuring && now - sweep_t0 >= kSweepSettleMs) {
                take(g_sweep);
                sweep_measuring = true;
            } else if (sweep_measuring && now - sweep_t0 >= kSweepSettleMs + kSweepMeasureMs) {
                const Window w = take(g_sweep);
                const float n = w.count > 0 ? static_cast<float>(w.count) : 1.0f;
                char buf[96];
                mc::TextBuffer t{buf, sizeof buf};
                t.str("LEAD ").fixed(kSweepLeads[sweep_step], 1).str(" ").fixed(w.vd / n, 3);
                t.str(" ").fixed(w.vq / n, 3).str(" ").fixed(w.id / n, 3).str(" ").fixed(w.iq / n, 3);
                t.str(" ").fixed(w.est / n, 0);
                print_line(t);
                ++sweep_step;
                sweep_t0 = now;
                sweep_measuring = false;
                if (sweep_step < static_cast<int>(kSweepLeads.size())) {
                    g_drive.set_angle_lead(kSweepLeads[sweep_step]);
                } else {
                    g_drive.set_angle_lead(kDriveConfig.angle_lead_periods);
                    print_message("LEAD sweep done");
                }
            }
        }

        // Waveform capture.
        if (!g_wave.armed() && !g_wave.full()) {
            const float ref = g_drive.reference_rpm();
            if (s == State::OpenLoop && !captured_if && ref >= kDriveConfig.handover_rpm - 0.5f) {
                g_wave.arm("if", ref);
                captured_if = true;
            }
            const bool steady = s == State::Run && abs_f(ref - rpm_filtered) < kSteadyRpm &&
                                abs_f(ref - pot_to_rpm(pot)) < kSteadyRpm;
            if (!steady) steady_since = now;
            if (steady && now - steady_since >= kSteadyMs && abs_f(ref - captured_rpm) > kRecaptureRpm) {
                g_wave.arm("foc", ref);
                captured_rpm = ref;
            }
        }
        if (g_wave.full()) {
            g_wave.print(static_cast<int>(board::kPwmHz), [](const char* d, std::size_t n) { board::uart::write(d, n); });
            steady_since = board::millis();  // printing blocks for ~3 s
        }

        if (now - last_report >= kReportPeriodMs) {
            last_report = now;
            const Window w = take(g_window);
            char buf[200];
            mc::TextBuffer t{buf, sizeof buf};
            t.str(latched && !g_drive.active() ? "TRIP " : state_name(s));
            t.str(" cmd=").fixed(pot_to_rpm(pot),
                                 0);
            if (w.count > 0) {
                const float n = static_cast<float>(w.count);
                t.str(" ref=").fixed(w.ref / n, 0).str(" rpm=").fixed(w.est / n, 0);
                t.str(" Id=").fixed(w.id / n, 3).str(" Iq=").fixed(w.iq / n, 3);
                t.str(" Vd=").fixed(w.vd / n, 2).str(" Vq=").fixed(w.vq / n, 2);
            }
            t.str(" Ipk=").fixed(w.peak, 2).str(" Vbus=").fixed(g_vbus, 2).str(" T=").fixed(temp, 1);
            t.str(" VDDA=").fixed(vdda_min, 3).str("/").fixed(vdda_max, 3);
            print_line(t);
            vdda_min = 9.0f;
            vdda_max = 0.0f;
        }
    }
}
