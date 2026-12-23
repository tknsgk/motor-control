# motor-control

Sensorless FOC for the ST B-G431B-ESC1: an independent C++20 implementation
on bare-metal CMSIS (no HAL, no MCSDK code).

- Back-EMF observer + PLL, I/f start with a checked hand-over, speed PI from measured inertia
- Every stage verified on the bench, with measured waveforms and step responses
- Host unit tests against a simulated motor
- Browser UI: live plots, tuning, step-response metrics — <https://tknsgk.github.io/motor-control/>

![Browser UI with the motor running: speed, current and voltage plots, parameters and step-response metrics](docs/images/ui.png)

## Hardware

| Item | Details |
|---|---|
| Board | ST B-G431B-ESC1 (STM32G431CB, Cortex-M4F 170 MHz, on-board ST-LINK/V2-1) |
| Motor | SunnySky outrunner, 7 pole pairs, Rs 0.6 Ω, Ls 0.3 mH |
| Supply | 8–18 V DC (15 V nominal) |

## Repository layout

| Path | Contents |
|---|---|
| `core/` | Hardware-independent blocks (scaling, calibration, PI, math) |
| `control/` | Open-loop drive, sensorless sequence; `foc/`: transforms, current loop, SVPWM |
| `estimation/` | Position / speed estimation (observer + PLL) |
| `app/` | Applications, state machine, protections |
| `comm/` | UART log formatting, waveform capture, PC link (commands, telemetry frames) |
| `boards/b-g431b-esc1/` | Board support: startup, clocks, PWM, ADC/OPAMP, UART |
| `motors/` | Motor constants (physical units) |
| `reference/mcsdk-baseline/` | How the MCSDK reference firmware was configured (image kept locally, not in git) |
| `third_party/cmsis/` | Arm CMSIS-Core and ST device headers (Apache-2.0) |
| `tests/` | Host unit tests |
| `tools/` | Build, flash, monitor and test scripts (Windows `.ps1`, Linux `.sh`); `ui/`: browser UI |

## Roadmap

1. **PWM + current sensing** — done, verified on hardware with the power stage off and on (`app/bringup_current_sense.cpp`)
2. **Open-loop rotation** — done: V/f to 600 rpm, smooth, ~2.2 A (`app/bringup_open_loop.cpp`)
3. **Current PI control** — done: dq PI loop, Id = 2 A with imposed angle (I/f) to 600 rpm (`app/bringup_current_loop.cpp`)
4. **Sensorless** — done: back-EMF observer + PLL, hand-over from I/f at 600 rpm, speed PI to 1200 rpm (`app/bringup_sensorless.cpp`)
5. **Speed control** — done: speed PI from identified inertia, state machine, potentiometer command, protections (`app/sensorless_speed.cpp`)

## Getting started

### Tools

| | Windows | Linux (Debian/Ubuntu) |
|---|---|---|
| ARM compiler | [Arm GNU Toolchain](https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads) (`arm-none-eabi`), or the copy inside STM32CubeIDE | `sudo apt install gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib` |
| CMake + Ninja | `winget install Kitware.CMake Ninja-build.Ninja` | `sudo apt install cmake ninja-build` |
| Flashing | built-in drag & drop, or [xPack OpenOCD](https://xpack-dev-tools.github.io/openocd-xpack/) | `sudo apt install openocd` |
| Host compiler (tests) | MSYS2 UCRT64 g++ (`pacman -S mingw-w64-ucrt-x86_64-gcc`) | `sudo apt install g++` |

The Windows scripts fall back to the cmake, ninja, compiler and OpenOCD bundled
with STM32CubeIDE (`C:\ST\STM32CubeIDE_*`) when they are not on `PATH`.

On Linux, add yourself to the `dialout` group for the serial port, and install
the ST-LINK udev rules (the `openocd` package ships them) to use OpenOCD
without root.

### Build

```powershell
# Windows
powershell -ExecutionPolicy Bypass -File tools\build.ps1          # -> build\release\*.elf/.bin/.hex
```

```bash
# Linux
tools/build.sh                                                      # -> build/release/*.elf/.bin/.hex
```

Manual equivalent:
`cmake -S . -B build/release -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake && cmake --build build/release`

### Flash

Connect the board by USB. It appears as a USB drive named `DIS_G431CB` and a
virtual COM port.

```powershell
# Windows: OpenOCD, program + verify + reset (default image: bringup_current_sense)
powershell -ExecutionPolicy Bypass -File tools\flash.ps1
# Windows: drag & drop instead
powershell -ExecutionPolicy Bypass -File tools\flash.ps1 -Image build\release\bringup_current_sense.bin
```

```bash
# Linux
tools/flash.sh
# or drag & drop
cp build/release/bringup_current_sense.bin /media/$USER/DIS_G431CB/
```

To go back to the known-good MCSDK firmware, see
[reference/mcsdk-baseline](reference/mcsdk-baseline/README.md).

### Watch the output

UART at 921600 8N1 on the ST-LINK virtual COM port.

```powershell
powershell -ExecutionPolicy Bypass -File tools\monitor.ps1        # Windows (auto-detects the COM port)
```

```bash
tools/monitor.sh /dev/ttyACM0                                      # Linux
```

Any terminal works too (PuTTY, Tera Term, `screen /dev/ttyACM0 921600`, `picocom -b 921600 /dev/ttyACM0`).
For `sensorless_speed`, the [browser UI](#pc-interface) shows the same data as plots.

### Unit tests

The hardware-independent code (`core/`, `comm/`, `control/`, `estimation/`) is tested on the PC.

```powershell
powershell -ExecutionPolicy Bypass -File tools\test.ps1            # Windows
```

```bash
tools/test.sh                                                       # Linux
```

Status: the firmware build, flashing and tests are verified on Windows 11.
The Linux scripts are written for the standard Debian/Ubuntu packages but
have not been run yet.

## PWM + current sensing

`app/bringup_current_sense.cpp`:

1. Starts the 16 kHz center-aligned PWM with the power stage **off**; the timer
   still triggers the ADC every period.
2. Calibrates the zero-current offsets of the three phase channels.
3. Prints phase currents, their sum, peak, bus voltage and temperature every 200 ms.
4. The user button toggles the power stage at a fixed 50 % duty on all phases
   (zero voltage across the motor: no rotation, near-zero current).
5. Software over-current trip at 8 A, latched until the next button press.

Example output:

```
motor-control: PWM + current sense
offsets U=2543 V=2521 W=2539 counts (2.049 V)
A/count=0.02938  press the button to toggle the power stage
OFF Iu=-0.014 Iv=0.002 Iw=0.015 sum=0.002 peak=0.118 Vbus=15.14 T=30.4
```

## Open-loop V/f rotation

`app/bringup_open_loop.cpp` with `control/open_loop.hpp`, `control/foc/transforms.hpp`
and `control/foc/svpwm.hpp`:

1. Button press: align the rotor (voltage vector held on phase a, 0.5 s),
   ramp the imposed electrical speed to 600 rpm in 3 s, then hold.
2. Voltage amplitude V = 0.5 V + lambda * omega (lambda from Kv = 400 rpm/V),
   applied through min-max SVPWM, recomputed every PWM period (16 kHz).
3. The current is measured (|I| from the Clarke transform) but not regulated.

Result on the bench (15 V, no load):

```
RAMP  rpm=304 V=0.94 |I|=1.892 Ipk=2.06 Vbus=15.11 T=35.4
RUN   rpm=600 V=1.37 |I|=2.200 Ipk=2.41 Vbus=15.10 T=35.9
```

The first attempt used a 1.0 V boost and drew ~4 A: near standstill 1.03 V
gave 2.5 A, i.e. ~0.4 ohm per phase, so the catalog 0.61 ohm is line-to-line.

## dq current loop (I/f)

`app/bringup_current_loop.cpp` with `core/pi_controller.hpp` and
`control/foc/current_controller.hpp`:

1. Align: Id ramps 0 -> 1 A in 0.3 s on phase a, then steps 1 -> 2 A with
   the rotor already on the d axis (no torque).
2. I/f: Id = 2 A, Iq = 0 on the imposed angle, which follows an S-curve
   speed ramp to 600 rpm in 3 s.
3. PI gains by pole-zero cancellation with a 500 Hz bandwidth:
   Kp = L * wc = 0.465 V/A, Ki = R * wc = 1257 V/(A s) (R = 0.4 ohm, L = 148 uH).
   Anti-windup by conditional integration; the voltage vector is limited to
   a circle of 4 V with d priority.
4. The first 10 ms of the Id step are captured at 16 kHz and printed as
   `STEP n t_us id iq vd` lines.

Result on the bench (15 V, no load):

```
STEP 4 250 1.763 0.034 0.710
STEP 16 1000 1.920 0.034 0.769
RUN   rpm=600 Id=2.000 Iq=0.000 Vd=0.82 Vq=1.01 Ipk=2.09 Vbus=15.11 T=34.3
```

No overshoot; ~90 % in 1 ms. Supply draw at 600 rpm: 0.183 A at 2 A,
0.075 A at 1 A, 0.21 A for the V/f drive. The rotor still oscillates
briefly at the start of the ramp (cogging against the current "spring",
no damping); 2 A reduces it slightly compared to 1 A. The MCSDK
baseline (2 A, 0 -> 300 rpm in 1 s) shows the same oscillation.

## Sensorless FOC

`app/bringup_sensorless.cpp` with `estimation/back_emf_observer.hpp` and
`estimation/emf_pll.hpp`:

1. Back-EMF observer in alpha-beta (model L di/dt = v - R i - e, de/dt = J w e),
   both error poles at 2*pi*400 rad/s. The voltage input is the command that
   acts until the next sample (PWM preload).
2. PLL on the estimated EMF (critically damped, wn = 2*pi*40 rad/s) gives the
   angle and speed. Below 0.05 V of EMF it coasts.
3. Start as in the I/f drive. Once the estimate matches the I/f angle within
   5 deg and the speed within 5 % for 0.2 s, control switches to the estimated
   angle. The current-loop integrators and the speed PI are preset so that the
   current and voltage vectors do not change at the switch.
4. Id fades to 0 in 0.5 s; a speed PI sets Iq (limit 2 A) and the speed
   reference ramps 600 -> 1200 rpm in 2 s.
5. Trips: estimated speed < 300 rpm (estimate lost) or > 2000 rpm.

Result on the bench (15 V, no load):

```
RUN   ref=600 Id=2.000 Iq=0.000 Vd=0.82 Vq=1.01 est_rpm=600 dth=-0.3 ...
hand-over to sensorless, dth=-1.6 deg
SLESS ref=1200 Id=0.000 Iq=0.096 Vd=0.10 Vq=1.95 est_rpm=1200 ... Ipk=0.24
```

No visible jerk at the hand-over; smooth at 1200 rpm with 0.1 A of Iq.
The speed dips to ~550 rpm right after the hand-over and lags the ramp by
~30 rpm (speed PI tuning). The estimate is usable from ~300 rpm; below that
the EMF is a few tens of mV.

## Sensorless speed control

`app/sensorless_speed.cpp` with `control/sensorless_drive.hpp`:

- States: Idle -> Align -> I/f (OpenLoop) -> Run -> Stopping -> Idle, plus Fault.
  Stop before the hand-over cuts the power at once; from Run the speed
  ramps down to 400 rpm, then the motor coasts.
- Speed command from the potentiometer (PB12): 500 rpm (counter-clockwise end)
  to 3000 rpm, slew-limited to 1000 rpm/s.
- Speed PI from the plant dw/dt = b * Iq, b = p * Kt / J, with the rotor
  inertia J = 5.1e-6 kg m^2 identified from a speed step (0.215 A of Iq
  gave ~890 rad/s^2). Crossover 10 Hz, PI zero at 2.5 Hz.
- Angle correction after the hand-over: the PLL angle is used 1.5 PWM periods
  earlier (`angle_lead_periods = -1.5`). Without it, the angle is ~12 deg ahead
  at 3000 rpm and back-EMF leaks into Vd. Measured by sweeping the correction
  at 3000 rpm (the `sweep` command repeats this while running):

  | Lead [periods] | 0 | -0.5 | -1.0 | **-1.5** | -2.0 | -3.0 |
  |---|---|---|---|---|---|---|
  | Vd [V] | 0.929 | 0.596 | 0.268 | **-0.062** | -0.391 | -1.043 |
  | Vq [V] | 4.748 | 4.812 | 4.844 | **4.852** | 4.837 | 4.742 |

  Expected Vd with no angle error: R Id - w L Iq = -0.044 V. The host
  simulation gives the same optimum (`tests/test_sensorless_drive.cpp`).
- Drive faults: no lock within 1 s at the hand-over speed, estimate below
  300 rpm, overspeed above 3600 rpm. The first two restart the sequence
  after 1 s, up to 3 attempts.
- Protection trips (latched until the next start): phase current > 8 A,
  bus voltage outside 8..18.4 V, board temperature > 70 C.
- Hand-over also requires |EMF| within 30 % of lambda * w. On a stalled
  rotor, an inductance mismatch leaves w * dL * Id on the q axis, which the
  observer and PLL otherwise take for a rotating back-EMF.

Checked on hardware:

| Case | Result |
|---|---|
| Rotor held by hand during start | `no lock at hand-over` three times, 1 s apart, then latched |
| Rotor released after the first fault | attempt 2 starts and hands over normally |
| Temperature limit lowered to 36 C for the test | `TRIP temperature [C] 36.04` at 3000 rpm, latched |

Known issue: once, at 3000 rpm, phase-current readings spiked to 8.6 A
(overcurrent trip) and kept reading up to 5.5 A for ~0.4 s with the outputs
already off, while the temperature reading dipped by 3 C. Both point at the
analog measurement rather than real current. It has not happened again; the
log now includes the VDDA range (from VREFINT) to catch a reference shift.

The sequence is tested on the host against a simulated motor (electrical
and mechanical model, one-period voltage delay): `tests/test_sensorless_drive.cpp`.

Result on the bench (15 V, no load): reference and estimated speed agree
within 1-2 rpm while the knob is turned between 500 and 1040 rpm;
Iq ~0.09 A, phase peak ~0.24 A.

```
RUN  cmd=958 ref=979 rpm=980 Iq=0.089 Ipk=0.24
stop
STOP cmd=1043 ref=553 rpm=554 Iq=0.067 Ipk=0.21
stopped
```

## PC interface

`sensorless_speed` also takes text commands on the UART and can stream
telemetry, for the browser UI in [`tools/ui/`](tools/ui/README.md)
(Chrome, or Firefox 151+; no install, no build). It is also hosted at
**<https://tknsgk.github.io/motor-control/>**: open it, plug in the board and
press Connect. The page talks to the board only through the browser's serial
port; nothing is sent anywhere else.

| Command | Effect |
|---|---|
| `start`, `stop` | Same as the button |
| `rpm <value>` | Speed command from the PC (500..3000 rpm) instead of the potentiometer |
| `pot` | Speed command from the potentiometer again |
| `tel on` / `tel off` | Binary telemetry frames at 1 kHz |
| `get`, `set <name> <value>` | List / change parameters: current and speed PI gains, Iq limit, slew rate, angle lead (not saved) |
| `wave` | Capture the phase currents now |
| `sweep` | Step the angle lead and print Vd/Vq/Id/Iq for each value |
| `help` | List the commands |

Telemetry: each frame carries the state, fault, speed command, reference and
estimate, Id/Iq references and measurements, Vd/Vq (averaged over the 16 PWM
periods of the frame), peak phase current, bus voltage and temperature, framed
as `A5 5A len payload crc8` between the text lines (`comm/telemetry.hpp`).
UART transmission goes through a queue drained by DMA, so the main loop does
not wait for the serial line. With telemetry on, waveform captures happen only
on request (`wave`).

The UI plots speed, currents and voltages, sets the command and parameters,
shows waveform captures and measures speed step responses. Bench results
(15 V, no load, speed PI as above):

| Step [rpm] | Slew [rpm/s] | 10→90 % [ms] | to 90 % [ms] | Overshoot [%] | Settling [ms] | Lag on the ramp [ms] |
|---|---|---|---|---|---|---|
| 999 → 1500 | 1000 | 393 | 449 | 2.3 | 541 | 1 |
| 1391 → 3000 | 1000 | 1289 | 1451 | 1.1 | 1610 | 1 |
| 1330 → 1470 | 1000 | 101 | 128 | 8.7 | 203 | 6 |
| 1500 → 1000 | 10000 | 36 | 53 | 17.7 | 158 | – |

With the 1000 rpm/s slew rate, the time to 90 % is set by the ramp; the
speed follows the ramp within ~1 ms because the loop has two integrators (PI
and the mechanics), so a constant-slope reference leaves no steady error.
Short ramps end before the response settles, hence the larger overshoot of
small steps.

## Measurements

Phase-current waveforms for V/f, I/f and sensorless FOC, with how the ESC
board's shunt/OPAMP/ADC chain samples them: [docs/measurements.md](docs/measurements.md).

## About MCSDK

Development started from a known-good configuration generated with ST's Motor
Control SDK (MCSDK 6.4.2); each part was re-implemented with its own design
and compared against that baseline on the bench.

The MCSDK sources are © STMicroelectronics (license SLA0044) and are not
included. The code here is an independent implementation; where a part was studied
from MCSDK, the source file says so ("Reference: MCSDK ...").
`reference/mcsdk-baseline` documents the MCSDK configuration used for
comparison; the MCSDK-built image itself is not distributed.

## How it was made

Developed with an AI coding assistant (Claude Code). Design choices, bench
tests and measurements are done by the author on real hardware.

## License

Own code: MIT, see [LICENSE](LICENSE). `third_party/cmsis`: Apache-2.0 (see
the license files in that folder).

This drives real power electronics and motors. It is not a certified or
production-tested product; use at your own risk.
