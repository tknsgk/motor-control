// Clock tree, millisecond tick and GPIO helpers.
#pragma once

#include <cstdint>

#include "stm32g4xx.h"

namespace board {

// Switch SYSCLK to 170 MHz from the 8 MHz HSE crystal (Range 1 boost mode).
void init_clock();

// 1 kHz SysTick; millis() counts from init_systick().
void init_systick();
std::uint32_t millis();
void delay_ms(std::uint32_t ms);
// Busy wait, roughly calibrated for 170 MHz. Only for short hardware delays.
void delay_us(std::uint32_t us);

namespace gpio {
void enable_clocks();
void set_analog(GPIO_TypeDef* port, unsigned pin);
void set_input(GPIO_TypeDef* port, unsigned pin);
void set_alternate(GPIO_TypeDef* port, unsigned pin, unsigned af);
inline bool read(GPIO_TypeDef* port, unsigned pin) { return (port->IDR >> pin) & 1u; }
}  // namespace gpio

}  // namespace board
