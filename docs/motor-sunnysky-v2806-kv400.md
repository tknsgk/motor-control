# Motor: SunnySky V2806 KV400

Outrunner brushless motor for multirotors, used with the B-G431B-ESC1.

Sources:
- Akizuki Denshi product page (part 130949): https://akizukidenshi.com/catalog/g/g130949/
- Manufacturer datasheet (linked from that page): https://akizukidenshi.com/goodsaffix/V2806-KV400%20SpecificationV1%2020231023.pdf
- Manufacturer product page: http://en.rcsunnysky.com/v-multi-rotorefficiencytype/1077.html

## Catalog values (Akizuki product page)

| Item | Value |
|---|---|
| Model | V2806-KV400 (SunnySky Motors) |
| Speed constant Kv | 400 rpm/V |
| Rated voltage | 14.8 V |
| No-load current | 0.3 A |
| No-load speed | 5950 rpm |
| Phase resistance | 610 mΩ |
| Phase inductance | 296 µH |
| Outer size | Ø35 mm × 18 mm |
| Driver | external ESC required |

Not listed on the product page (check the datasheet): pole/slot configuration,
weight, shaft diameter, max current/power, recommended propellers.

## How the firmware parameters relate

| Parameter in `motors/sunnysky.h` | Value | Catalog | Note |
|---|---|---|---|
| `MOTOR_RS_OHM` | 0.6 Ω | 0.61 Ω | The catalog value looks line-to-line: in the open-loop run, 1.03 V at near standstill drove 2.5 A, i.e. ~0.4 Ω per phase including wiring and switch resistance (line-to-neutral would be ~0.3 Ω). Measure properly before tuning the current loop. |
| `MOTOR_LS_H` | 0.3 mH | 296 µH | Matches (same caveat on line-to-line vs phase). |
| `MOTOR_POLE_PAIRS` | 7 | not listed | 14 magnets (typical 12N14P for this size); confirm by counting magnets or with the speed reading. |
| `MOTOR_KE_VRMS_PER_KRPM` | 2.1 Vrms/krpm (ph-ph) | from Kv: 1000/400 = 2.5 V peak per krpm, i.e. about 1.77 Vrms/krpm line-to-line | Value in the firmware is ~18 % higher than the Kv estimate; the motor profiler / a back-EMF measurement should settle it. |
| `BUS_NOMINAL_V` | 15 V | 14.8 V rated | Matches (4S LiPo class). |

The Ke cross-check uses Ke[V peak line-line / (rad/s mech)] = 60 / (2π·Kv),
the usual hobby-motor definition of Kv; vendors are not always consistent, so
treat it as an estimate.
