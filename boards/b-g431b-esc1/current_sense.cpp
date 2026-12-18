#include "current_sense.hpp"

#include <initializer_list>

#include "system.hpp"

namespace board::current_sense {

namespace {

SampleCallback g_on_sample = nullptr;

// OPAMP: PGA mode, gain 16, VINM0 as bias, input VINP0.
constexpr std::uint32_t kOpampPgaVm = 0b10u << OPAMP_CSR_VMSEL_Pos;
constexpr std::uint32_t kOpampGain16Bias = 0b01011u << OPAMP_CSR_PGGAIN_Pos;

// ADC sampling times (SMPR codes).
constexpr std::uint32_t kSmp6_5 = 0b001;    // 6.5 cycles, phase currents
constexpr std::uint32_t kSmp47_5 = 0b100;   // 47.5 cycles, slow aux signals
constexpr std::uint32_t kSmp640_5 = 0b111;  // 640.5 cycles, internal reference
constexpr std::uintptr_t kVrefintCalAddr = 0x1FFF75AA;  // datasheet: VREFINT_CAL at 3.0 V

// Injected trigger: TIM1_TRGO (= OC4REF).
constexpr std::uint32_t kJextselTim1Trgo = 0;
constexpr std::uint32_t kJextenRising = 1;

void init_opamps() {
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;  // OPAMPs are clocked with SYSCFG
    (void)RCC->APB2ENR;

    // Shunt inputs, bias inputs and outputs are all analog pins.
    for (unsigned pin : {1u, 2u, 3u, 5u, 6u, 7u}) gpio::set_analog(GPIOA, pin);
    for (unsigned pin : {0u, 1u, 2u}) gpio::set_analog(GPIOB, pin);

    const std::uint32_t csr = kOpampPgaVm | kOpampGain16Bias | OPAMP_CSR_OPAMPxEN;
    OPAMP1->CSR = csr;  // U: in PA1, bias PA3, out PA2
    OPAMP2->CSR = csr;  // V: in PA7, bias PA5, out PA6
    OPAMP3->CSR = csr;  // W: in PB0, bias PB2, out PB1
    delay_us(10);       // startup time
}

void enable_adc(ADC_TypeDef* adc) {
    adc->CR &= ~ADC_CR_DEEPPWD;
    adc->CR |= ADC_CR_ADVREGEN;
    delay_us(25);  // voltage regulator startup (20 us max)

    adc->CR &= ~ADC_CR_ADCALDIF;  // single-ended calibration
    adc->CR |= ADC_CR_ADCAL;
    while (adc->CR & ADC_CR_ADCAL) {
    }
    delay_us(1);

    adc->ISR = ADC_ISR_ADRDY;  // write 1 to clear
    adc->CR |= ADC_CR_ADEN;
    while (!(adc->ISR & ADC_ISR_ADRDY)) {
    }
}

void init_adcs() {
    RCC->AHB2ENR |= RCC_AHB2ENR_ADC12EN;
    (void)RCC->AHB2ENR;
    // Synchronous clock HCLK / 4 = 42.5 MHz.
    ADC12_COMMON->CCR = (0b11u << ADC_CCR_CKMODE_Pos) | ADC_CCR_VREFEN;

    gpio::set_analog(GPIOA, 0);   // bus voltage
    gpio::set_analog(GPIOB, 14);  // temperature
    gpio::set_analog(GPIOB, 12);  // potentiometer

    enable_adc(ADC1);
    enable_adc(ADC2);

    ADC1->SMPR1 = (kSmp47_5 << ADC_SMPR1_SMP1_Pos) | (kSmp6_5 << ADC_SMPR1_SMP3_Pos) |
                  (kSmp47_5 << ADC_SMPR1_SMP5_Pos);
    ADC1->SMPR2 = (kSmp47_5 << ADC_SMPR2_SMP11_Pos) | (kSmp6_5 << ADC_SMPR2_SMP12_Pos) |
                  (kSmp640_5 << ADC_SMPR2_SMP18_Pos);  // VREFINT needs >= 4 us
    ADC2->SMPR1 = (kSmp6_5 << ADC_SMPR1_SMP3_Pos);

    // Injected sequences, started by the rising edge of TIM1 OC4REF (via TRGO).
    const std::uint32_t trigger = (kJextselTim1Trgo << ADC_JSQR_JEXTSEL_Pos) |
                                  (kJextenRising << ADC_JSQR_JEXTEN_Pos);
    ADC1->JSQR = trigger | (1u << ADC_JSQR_JL_Pos)  // 2 conversions
                 | (3u << ADC_JSQR_JSQ1_Pos) | (12u << ADC_JSQR_JSQ2_Pos);
    ADC2->JSQR = trigger | (0u << ADC_JSQR_JL_Pos)  // 1 conversion
                 | (3u << ADC_JSQR_JSQ1_Pos);

    // ADC1 finishes last (two conversions), so its end-of-sequence drives the ISR.
    ADC1->ISR = ADC_ISR_JEOS;
    ADC1->IER = ADC_IER_JEOSIE;
    NVIC_SetPriority(ADC1_2_IRQn, 0);
    NVIC_EnableIRQ(ADC1_2_IRQn);

    ADC1->CR |= ADC_CR_JADSTART;
    ADC2->CR |= ADC_CR_JADSTART;
}

}  // namespace

void init(SampleCallback on_sample) {
    g_on_sample = on_sample;
    init_opamps();
    init_adcs();
}

std::uint16_t read_aux(Aux channel) {
    ADC1->SQR1 = (static_cast<std::uint32_t>(channel) << ADC_SQR1_SQ1_Pos);  // L = 0: one conversion
    ADC1->ISR = ADC_ISR_EOC;
    ADC1->CR |= ADC_CR_ADSTART;
    while (!(ADC1->ISR & ADC_ISR_EOC)) {
    }
    return static_cast<std::uint16_t>(ADC1->DR);
}

float read_vdda() {
    // VREFINT_CAL: raw VREFINT reading at VDDA = 3.0 V, stored at production.
    const auto cal = *reinterpret_cast<const volatile std::uint16_t*>(kVrefintCalAddr);
    const std::uint16_t raw = read_aux(Aux::VrefInt);
    return raw > 0 ? 3.0f * static_cast<float>(cal) / static_cast<float>(raw) : 0.0f;
}

}  // namespace board::current_sense

extern "C" void ADC1_2_IRQHandler() {
    using namespace board::current_sense;
    if (ADC1->ISR & ADC_ISR_JEOS) {
        ADC1->ISR = ADC_ISR_JEOS;
        const PhaseRaw raw{
            static_cast<std::uint16_t>(ADC1->JDR1),
            static_cast<std::uint16_t>(ADC2->JDR1),
            static_cast<std::uint16_t>(ADC1->JDR2),
        };
        if (g_on_sample) g_on_sample(raw);
    }
}
