// B-G431B-ESC1 board description: clocks, pin map and analog front-end constants.
//
// Values come from the working MCSDK baseline (reference/mcsdk-baseline) and
// the B-G431B-ESC1 schematic as captured in the MC Workbench project.
#pragma once

#include <cstdint>

namespace board {

// ---- Clocks -----------------------------------------------------------------
// 8 MHz HSE crystal -> PLL (M=2, N=85, R=2) -> 170 MHz SYSCLK, AHB, APB1, APB2.
inline constexpr std::uint32_t kHseHz = 8'000'000;
inline constexpr std::uint32_t kSysClkHz = 170'000'000;

// ---- PWM (TIM1, center-aligned) -------------------------------------------
inline constexpr std::uint32_t kPwmHz = 16'000;
// Center-aligned: one PWM period = 2 * ARR timer ticks.
inline constexpr std::uint16_t kPwmArr = kSysClkHz / (2 * kPwmHz);  // 5312
// Dead time in timer ticks (5.88 ns each). 63 ticks = 370 ns, same as the
// MCSDK baseline; the gate driver adds its own ~800 ns hardware dead time.
inline constexpr std::uint8_t kDeadTimeTicks = 63;

// Phase outputs (all active high, idle low):
//   UH PA8  TIM1_CH1  AF6    UL PC13 TIM1_CH1N AF4
//   VH PA9  TIM1_CH2  AF6    VL PA12 TIM1_CH2N AF6
//   WH PA10 TIM1_CH3  AF6    WL PB15 TIM1_CH3N AF4

// ---- Current sensing (3 low-side shunts, internal OPAMPs as PGA) ------------
//   U: shunt PA1 -> OPAMP1 (bias PA3) -> PA2 -> ADC1_IN3
//   V: shunt PA7 -> OPAMP2 (bias PA5) -> PA6 -> ADC2_IN3
//   W: shunt PB0 -> OPAMP3 (bias PB2) -> PB1 -> ADC1_IN12
inline constexpr float kShuntOhm = 0.003f;
// Total gain from shunt voltage to ADC pin (resistor network + PGA x16).
inline constexpr float kCurrentSenseGain = 9.14f;

// ---- Other analog inputs -----------------------------------------------------
//   Bus voltage: PA0  -> ADC1_IN1, divider ratio below
//   Temperature: PB14 -> ADC1_IN5, NTC front-end (V0 at T0, slope dV/dT)
inline constexpr float kBusDividerRatio = 0.09625565f;
inline constexpr float kTempV0 = 1.4f;        // volts at kTempT0
inline constexpr float kTempT0 = 25.0f;       // degC
inline constexpr float kTempSlope = 0.019f;   // volts per degC

inline constexpr float kAdcVref = 3.3f;
inline constexpr int kAdcFullScale = 4096;    // 12-bit

// ---- User interface ----------------------------------------------------------
//   Push button: PC10, active low (external pull-up)
//   UART: USART2, TX PB3 / RX PB4 (AF7), routed to the ST-LINK virtual COM port
inline constexpr std::uint32_t kUartBaud = 115'200;

}  // namespace board
