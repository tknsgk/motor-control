#include "system.hpp"

#include "board.hpp"

namespace {
volatile std::uint32_t g_millis = 0;
}

extern "C" void SysTick_Handler() { g_millis = g_millis + 1; }

namespace board {

void init_clock() {
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    (void)RCC->APB1ENR1;

    RCC->CR |= RCC_CR_HSEON;
    while (!(RCC->CR & RCC_CR_HSERDY)) {
    }

    // 4 wait states for 170 MHz in Range 1 boost, plus prefetch and caches.
    FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) | FLASH_ACR_LATENCY_4WS | FLASH_ACR_PRFTEN |
                 FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    while ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_4WS) {
    }

    // Range 1 boost mode is required above 150 MHz (R1MODE = 0 selects boost).
    PWR->CR5 &= ~PWR_CR5_R1MODE;

    // PLL: 8 MHz / M(2) * N(85) / R(2) = 170 MHz. PLLM field holds M-1, PLLR 0 means /2.
    RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_HSE | ((2u - 1u) << RCC_PLLCFGR_PLLM_Pos) |
                   (85u << RCC_PLLCFGR_PLLN_Pos) | (0u << RCC_PLLCFGR_PLLR_Pos) | RCC_PLLCFGR_PLLREN;
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)) {
    }

    // Reference manual: when jumping above 80 MHz, run AHB at SYSCLK/2 for at
    // least 1 us after the switch, then go to full speed.
    RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_HPRE | RCC_CFGR_SW)) | RCC_CFGR_HPRE_DIV2 | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
    }
    for (volatile int i = 0; i < 200; i = i + 1) {
    }
    RCC->CFGR &= ~RCC_CFGR_HPRE;  // AHB = SYSCLK; APB1/APB2 prescalers stay /1

    SystemCoreClock = kSysClkHz;
}

void init_systick() {
    SysTick->LOAD = kSysClkHz / 1000u - 1u;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
}

std::uint32_t millis() { return g_millis; }

void delay_ms(std::uint32_t ms) {
    const std::uint32_t start = g_millis;
    while (g_millis - start < ms) {
    }
}

void delay_us(std::uint32_t us) {
    // ~4 cycles per iteration at 170 MHz -> ~42 iterations per microsecond.
    for (volatile std::uint32_t i = 0; i < us * 42u; i = i + 1) {
    }
}

namespace gpio {

void enable_clocks() {
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN | RCC_AHB2ENR_GPIOCEN;
    (void)RCC->AHB2ENR;
}

void set_analog(GPIO_TypeDef* port, unsigned pin) {
    port->MODER |= (3u << (pin * 2));
    port->PUPDR &= ~(3u << (pin * 2));
}

void set_input(GPIO_TypeDef* port, unsigned pin) {
    port->MODER &= ~(3u << (pin * 2));
    port->PUPDR &= ~(3u << (pin * 2));
}

void set_alternate(GPIO_TypeDef* port, unsigned pin, unsigned af) {
    const unsigned shift = (pin % 8) * 4;
    port->AFR[pin / 8] = (port->AFR[pin / 8] & ~(0xFu << shift)) | (af << shift);
    port->OSPEEDR |= (3u << (pin * 2));  // very high speed
    port->OTYPER &= ~(1u << pin);        // push-pull
    port->MODER = (port->MODER & ~(3u << (pin * 2))) | (2u << (pin * 2));
}

}  // namespace gpio

}  // namespace board

// CMSIS declares this in system_stm32g4xx.h; we own the definition.
std::uint32_t SystemCoreClock = board::kHseHz;
