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

Constants used by the firmware are in `motors/sunnysky_v2806.hpp` (physical
units). The MCSDK reference configuration is listed in
[reference/mcsdk-baseline](../reference/mcsdk-baseline/README.md).

| Constant | Value | Catalog | MCSDK config | Note |
|---|---|---|---|---|
| `kRphase` | 0.4 Ω | 0.61 Ω | 0.6 Ω | Catalog value looks line-to-line. 0.4 Ω per phase includes wiring and switches: 1.03 V near standstill drove 2.5 A, and Vd = 0.82 V at Id = 2 A. |
| `kLphase` | 148 µH | 296 µH | 0.3 mH | Catalog value taken as line-to-line. |
| `kPolePairs` | 7 | not listed | 7 | 14 magnets; the estimated speed matches the commanded one with 7. |
| `kLambda` | 1.97e-3 V s/rad | from Kv = 400 | Ke 2.1 Vrms/krpm | From Kv. The observer reads ~2.6 % higher at 600 rpm with Id = 2 A. |
| `kInertia` | 5.1e-6 kg m² | not listed | – | Identified from a speed step (0.215 A of Iq gave ~890 rad/s²). |

Kv to flux linkage: lambda = 60 / (2π · Kv · √3 · p), with Kv in rpm per volt
of line-to-line peak; vendors are not always consistent, so treat it as an
estimate.
