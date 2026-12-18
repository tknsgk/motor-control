// Reset handler and interrupt vector table for STM32G431.
//
// Written in C++ instead of the usual assembly startup file: copy .data,
// zero .bss, enable the FPU, run static constructors, then call main().

#include <cstdint>

#include "stm32g4xx.h"

extern "C" {
// Symbols provided by linker.ld
extern std::uint32_t _estack;
extern std::uint32_t _sidata, _sdata, _edata, _sbss, _ebss;
extern void (*__init_array_start[])();
extern void (*__init_array_end[])();

int main();

void Reset_Handler();
void Default_Handler();

// Handlers the application may override (weak: default to Default_Handler).
void NMI_Handler() __attribute__((weak, alias("Default_Handler")));
void HardFault_Handler() __attribute__((weak, alias("Default_Handler")));
void MemManage_Handler() __attribute__((weak, alias("Default_Handler")));
void BusFault_Handler() __attribute__((weak, alias("Default_Handler")));
void UsageFault_Handler() __attribute__((weak, alias("Default_Handler")));
void SVC_Handler() __attribute__((weak, alias("Default_Handler")));
void DebugMon_Handler() __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler() __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler() __attribute__((weak, alias("Default_Handler")));
void ADC1_2_IRQHandler() __attribute__((weak, alias("Default_Handler")));
void EXTI15_10_IRQHandler() __attribute__((weak, alias("Default_Handler")));
}

namespace {

using Handler = void (*)();

constexpr int kIrqCount = FMAC_IRQn + 1;  // 102 device interrupts on G431

struct VectorTable {
    std::uint32_t* initial_sp;
    Handler core[15];  // exceptions 1..15
    Handler irq[kIrqCount];
};

constexpr VectorTable make_vector_table() {
    VectorTable t{};
    t.initial_sp = &_estack;
    t.core[0] = Reset_Handler;
    t.core[1] = NMI_Handler;
    t.core[2] = HardFault_Handler;
    t.core[3] = MemManage_Handler;
    t.core[4] = BusFault_Handler;
    t.core[5] = UsageFault_Handler;
    // core[6..9] reserved
    t.core[10] = SVC_Handler;
    t.core[11] = DebugMon_Handler;
    // core[12] reserved
    t.core[13] = PendSV_Handler;
    t.core[14] = SysTick_Handler;
    for (auto& h : t.irq) h = Default_Handler;
    t.irq[ADC1_2_IRQn] = ADC1_2_IRQHandler;
    t.irq[EXTI15_10_IRQn] = EXTI15_10_IRQHandler;
    return t;
}

}  // namespace

__attribute__((section(".isr_vector"), used))
constexpr VectorTable g_vector_table = make_vector_table();

extern "C" void Reset_Handler() {
    // FPU must be on before any float instruction (including static init).
    SCB->CPACR |= (0xFu << 20);  // CP10 and CP11 full access
    __DSB();
    __ISB();

    // Copy initialized data from flash to RAM.
    const std::uint32_t* src = &_sidata;
    for (std::uint32_t* dst = &_sdata; dst < &_edata;) *dst++ = *src++;

    // Zero uninitialized data.
    for (std::uint32_t* dst = &_sbss; dst < &_ebss;) *dst++ = 0;

    // Static constructors.
    for (auto* fn = __init_array_start; fn < __init_array_end; ++fn) (*fn)();

    main();
    for (;;) {
    }
}

// Unexpected interrupt or fault: switch the power stage off first, then stop.
extern "C" void Default_Handler() {
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    __disable_irq();
    for (;;) {
    }
}
