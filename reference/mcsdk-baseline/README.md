# MCSDK baseline firmware

Known-good firmware generated with ST Motor Control SDK 6.4.2 (MC Workbench)
for the B-G431B-ESC1 driving the SunnySky motor (sensorless FOC, STO + PLL).
Everything written here is compared against it.

The firmware itself is not in this repository: it is built from the MCSDK
sources, © STMicroelectronics (license SLA0044). Generate it with MC Workbench
using the parameters below, build it in STM32CubeIDE, and put the images in
`local/` (ignored by git):

| File | Description |
|---|---|
| `local/sunnysky_test.bin` | Raw image, load at 0x08000000 (~40 KB) |
| `local/sunnysky_test.hex` | Same image as Intel HEX |

## Flash

Windows:

```powershell
# drag & drop: copy the .bin onto the ST-LINK USB drive (DIS_G431CB)
powershell -ExecutionPolicy Bypass -File tools\flash.ps1 -Image reference\mcsdk-baseline\local\sunnysky_test.bin
# or OpenOCD with verify
powershell -ExecutionPolicy Bypass -File tools\flash.ps1 -Image reference\mcsdk-baseline\local\sunnysky_test.hex
```

Linux:

```bash
cp reference/mcsdk-baseline/local/sunnysky_test.bin /media/$USER/DIS_G431CB/
# or
tools/flash.sh reference/mcsdk-baseline/local/sunnysky_test.hex
```

## Run

1. Connect the motor phases to U/V/W and an 8–18 V DC supply (15 V nominal).
2. Press the user button (PC10, on the ST-LINK daughterboard, the part with
   the USB connector): open-loop rev-up, then sensorless
   closed loop at 1200 rpm. Press again to stop.
3. Speed and monitoring are available over the UART (ST-LINK virtual COM port,
   1 843 200 baud) with ST Motor Pilot.

## Parameters built into this image

| Item | Value |
|---|---|
| Pole pairs | 7 |
| Rs / Ls | 0.6 Ω / 0.3 mH |
| Ke | 2.1 Vrms/krpm (ph-ph) |
| Nominal current / Iq max | 5 A / 5 A |
| PWM | 16 kHz, dead time 370 ns (+ gate driver) |
| Control mode / target | Speed / 1200 rpm (max 4000 rpm) |
| Speed PI (Kp / Ki) | 2698 / 30 (MCSDK units) |
| Torque & flux PI (Kp / Ki) | 1000 / 4000 (MCSDK units) |
| PLL (Kp / Ki) | 931 / 41 |
| Rev-up | 5 steps of 1 s at 2 A: 0 → 300 → 600 → 900 → 1200 rpm |
| Over / under voltage | 18.4 V / 8.0 V |

The firmware in this repository uses its own constants in physical units:
[`motors/sunnysky_v2806.hpp`](../../motors/sunnysky_v2806.hpp).
