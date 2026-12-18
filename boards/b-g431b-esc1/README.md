# boards/b-g431b-esc1

Board support for the ST **B-G431B-ESC1** (STM32G431CB, 3-phase inverter,
on-board ST-LINK/V2-1). Bare-metal register access through CMSIS only; no
HAL/LL drivers.

| File | Contents |
|---|---|
| `board.hpp` | Clocks, pin map, analog front-end constants |
| `startup.cpp` | Vector table and reset handler (C++, no assembly) |
| `linker.ld` | Memory layout: 128 KB flash, 32 KB RAM |
| `system.*` | 170 MHz clock from the 8 MHz HSE, SysTick, GPIO helpers |
| `pwm.*` | TIM1 center-aligned complementary PWM, dead time, ADC trigger |
| `current_sense.*` | OPAMP1..3 as PGAs, ADC1/ADC2 injected phase-current sampling, aux channels |
| `uart.*` | USART2 on the ST-LINK virtual COM port |

## Pin map

| Function | Pin | Peripheral |
|---|---|---|
| U high / low | PA8 / PC13 | TIM1_CH1 / CH1N |
| V high / low | PA9 / PA12 | TIM1_CH2 / CH2N |
| W high / low | PA10 / PB15 | TIM1_CH3 / CH3N |
| U shunt → amp → ADC | PA1 → OPAMP1 (bias PA3) → PA2 | ADC1_IN3 |
| V shunt → amp → ADC | PA7 → OPAMP2 (bias PA5) → PA6 | ADC2_IN3 |
| W shunt → amp → ADC | PB0 → OPAMP3 (bias PB2) → PB1 | ADC1_IN12 |
| Bus voltage | PA0 | ADC1_IN1 (divider 0.0963) |
| Temperature (NTC) | PB14 | ADC1_IN5 |
| User button | PC10 | active low; on the ST-LINK daughterboard, like the potentiometer (UM2516) |
| Potentiometer | PB12 | on the daughterboard (not used yet) |
| Red user LED | PC6 | "STATUS" (not used yet) |
| UART TX / RX | PB3 / PB4 | USART2 (AF7) |

## Measured on this board

- Zero-current offset of the current amplifiers: ~2540 counts (≈2.04 V), not mid-scale.
- Current scale: 0.02938 A/count (3 mΩ shunt, total gain 9.14).
- Noise with the power stage off: about ±0.02 A averaged, ±0.12 A peak.
- Power stage on at a fixed 50 % duty (motor connected, 15 V): phase currents
  stay below 0.03 A, peak 0.18 A, bus voltage unchanged. The board
  temperature rose from 31.4 °C to 35.4 °C in 30 s (switching and gate-driver
  losses with no load current) and falls again once off.
- The zero-current offsets drift by about 1 count (~0.03 A) as the board warms
  up. Re-calibrating while stopped is worth adding in later stages.

## Notes learned the hard way

- The injected ADC trigger must come from `TIM1_TRGO` (TRGO = OC4REF), as in
  MCSDK. With `JEXTSEL = TIM1_CC4` no conversion ever started.
- The OC4REF pulse must be wider than an ADC clock period; it is set to 1 µs
  around the counter peak.
