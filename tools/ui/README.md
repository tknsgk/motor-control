# Browser UI

A single HTML page that talks to `sensorless_speed` over the ST-LINK virtual
COM port with the Web Serial API. No install, no build, no dependencies.

![Browser UI](../../docs/images/ui.png)

## Requirements

- Desktop Chrome, or Firefox 151 or newer (Safari has no Web Serial).
- Nothing else may hold the serial port (close `monitor.ps1` / `monitor.sh`, terminals).
- Linux: your user in the `dialout` group (log out and in after `sudo usermod -aG dialout $USER`).

## Start

Open <https://tknsgk.github.io/motor-control/> (this folder, published by
`.github/workflows/pages.yml`), or `tools/ui/index.html` from a clone. Press
**Connect** and pick the ST-LINK port (`STLink Virtual COM Port`, `/dev/ttyACM0`).
The board must run `sensorless_speed`.

If the browser does not offer the port from a `file://` page, serve the
folder on localhost (Web Serial needs `localhost`, `file://` or https):

```powershell
# Windows (any Python 3, e.g. MSYS2's)
cd tools\ui
python -m http.server 8000 --bind 127.0.0.1
```

```bash
# Linux
cd tools/ui && python3 -m http.server 8000 --bind 127.0.0.1
```

and open <http://localhost:8000/>.

Status: verified on Windows 11 with Chrome and Firefox 162 (`file://`).
Not yet run on Linux.

## What it does

| Panel | Contents |
|---|---|
| Drive | Start / Stop; speed command from the board (blue potentiometer on the ESC) or from the PC (slider) |
| Status | Speed, reference, Iq/Id, Vq/Vd, peak phase current, bus voltage, temperature |
| Parameters | Current and speed PI gains, Iq limit, slew rate, angle lead; changes are lost on reset |
| Live | Speed, current and voltage plots at 1 kHz (2/5/10 s window), pause, CSV export |
| Step response | On each command step in RUN: rise time, time to 90 %, overshoot, settling time, lag on the slew ramp |
| Phase currents | The last waveform capture (`Capture currents` or automatic ones) |
| Console | The text log and replies; any command can be typed (`help`) |

On connect the page sends `tel on` and `get`; on disconnect, `tel off`.

## Protocol

921600 baud 8N1. PC to board: text lines (`help` lists them). Board to PC:
text lines, and with `tel on` binary frames between them:

```
A5 5A  len=52  payload  crc8
payload: u16 seq, u8 state, u8 fault, 12 x f32 (little endian):
  cmd_rpm ref_rpm rpm id_ref iq_ref id iq vd vq ipk vbus temp
crc8: polynomial 0x07, initial 0, over len and payload
```

The firmware side is `comm/telemetry.hpp`; keep `FIELDS` in `index.html` in
the same order.
