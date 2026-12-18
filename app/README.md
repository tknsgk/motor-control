# app

Applications and the control state machine (stop / start / run / fault), start-up sequence and protections.

| File | Purpose |
|---|---|
| `bringup_current_sense.cpp` | PWM + phase-current sensing |
| `bringup_open_loop.cpp` | Open-loop V/f rotation |
| `bringup_current_loop.cpp` | dq current PI loop with imposed angle (I/f) |
| `bringup_sensorless.cpp` | Sensorless FOC: I/f start, observer + PLL, speed PI, speed-step capture |
| `sensorless_speed.cpp` | Speed control: state machine, potentiometer command, protections |
