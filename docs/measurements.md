# Phase-current measurements

Phase currents of the SunnySky V2806-KV400 driven by the B-G431B-ESC1, measured
with the board's own current sensing and compared across the drive methods.

## Setup

| Item | Value |
|---|---|
| Board | B-G431B-ESC1 (STM32G431CB, three low-side shunts) |
| Motor | SunnySky V2806-KV400, no load |
| Supply | 15 V bench supply |
| PWM | 16 kHz, center-aligned, 370 ns dead time |
| Capture | 1024 samples at 16 kHz (64 ms), int16 in mA |
| Firmware | `bringup_open_loop` (V/f), `sensorless_speed` (I/f and FOC) |

### How the ESC board measures current

```
phase leg low-side --- 3 mOhm shunt --- GND
                          |
                OPAMP (PGA x16, bias network) -> ADC (12 bit)
```

- One 3 mOhm shunt per phase in the low-side leg. The voltage across a shunt
  is only valid while that phase's low-side switch conducts.
- The STM32G431 internal OPAMP1..3 amplify the shunt voltage (PGA gain 16,
  total gain 9.14 including the resistor network). Zero current sits at
  ~2540 counts (~2.04 V), not at mid-scale.
- Scale: 3.3 V / 4096 / (0.003 ohm * 9.14) = **0.0294 A per count**.
  This is the resolution limit of every measurement below.
- ADC1 converts U and W, ADC2 converts V, triggered by TIM1 OC4REF (via TRGO)
  0.5 us before the counter peak. At the peak all three low-side switches are
  on, so the samples sit in the middle of the low-side conduction time and
  away from the switching edges.
- No averaging: one conversion per phase per PWM period.

## Results

| Drive | Speed [rpm] | f1 [Hz] | Fundamental [A] | Peak [A] | RMS a/b/c [A] | THD a [%] |
|---|---|---|---|---|---|---|
| V/f open loop | 600 | 70.0 | 2.270 | 2.41 | 1.606 / 1.642 / 1.579 | 2.7 |
| I/f (Id = 2 A, imposed angle) | 600 | 70.0 | 1.995 | 2.09 | 1.409 / 1.425 / 1.410 | 1.7 |
| Sensorless FOC | 1044 | 121.8 | 0.094 | 0.23 | 0.084 / 0.084 / 0.077 | (49) |
| Sensorless FOC | 1607 | 187.5 | 0.109 | 0.26 | 0.100 / 0.095 / 0.083 | (68) |

Fundamental and THD are computed over a whole number of electrical periods
(harmonics 2..13). THD in parentheses is dominated by quantization, see below.

### V/f open loop, 600 rpm

![V/f 600 rpm](images/waves/vf_600rpm.svg)

The voltage is set from V = 0.5 V + lambda * omega without current feedback.
At no load almost all of the 2.27 A is reactive (the boost voltage across the
winding resistance), not torque-producing. Copper loss 1.5 * R * I^2 = 3.1 W
matches the ~3.2 W the supply delivered.

### I/f, 600 rpm

![I/f 600 rpm](images/waves/if_600rpm.svg)

The current loop holds Id = 2 A on the imposed angle: the fundamental is
1.995 A (amplitude-invariant transforms, so the phase amplitude equals |Idq|).
The waveform is cleaner than V/f (THD 1.7 % vs 2.7 %) because the PI loop
corrects the dead-time distortion within its 500 Hz bandwidth.

### Sensorless FOC, 1044 rpm and 1607 rpm

![FOC 1044 rpm](images/waves/foc_1044rpm.svg)

![FOC 1607 rpm](images/waves/foc_1607rpm.svg)

With the angle estimated, the current is only what friction needs:
Iq ~0.09-0.10 A. That is about 3 counts of the ADC, so the plots show the
29 mA quantization steps (15-17 distinct values) and PWM-synchronous noise
rather than a sine wave. The fundamental still comes out at 0.094 / 0.109 A,
consistent with the Iq reported by the controller. Copper loss drops from
watts to ~6 mW.

## Reproduce

1. Flash `bringup_open_loop`, start, wait 1 s at 600 rpm: a `vf` capture is
   printed over the UART.
2. Flash `sensorless_speed`, start (telemetry off, the default): an `if` capture is taken just before the
   hand-over, and a `foc` capture each time the speed has been steady at a new
   speed command for 1 s. The `wave` command captures on request.
3. Save the serial output and plot it:

```sh
# Linux
python3 tools/plot_waves.py serial.log docs/images/waves
# Windows
python tools\plot_waves.py serial.log docs\images\waves
```

`tools/monitor.ps1` / `tools/monitor.sh` print the serial output; redirect it
to a file to keep it.

The raw captures for the table above are in
[`data/waves-sunnysky-15v-noload.log`](data/waves-sunnysky-15v-noload.log).
