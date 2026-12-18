#include "pwm.hpp"

#include "board.hpp"
#include "system.hpp"

namespace board::pwm {

namespace {
constexpr std::uint32_t kOcModePwm1 = 6;  // active while CNT < CCR
constexpr std::uint32_t kOcModePwm2 = 7;  // active while CNT >= CCR

// ADC trigger lead before the counter peak: 85 ticks = 0.5 us.
// OC4REF is then high for 2 * 85 ticks = 1 us around the peak, comfortably
// wider than one ADC clock (42.5 MHz) so the trigger edge is never missed.
constexpr std::uint16_t kAdcTriggerLeadTicks = 85;
}  // namespace

void init() {
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    (void)RCC->APB2ENR;
    DBGMCU->APB2FZ |= DBGMCU_APB2FZ_DBG_TIM1_STOP;  // freeze PWM when halted in a debugger

    // Pins. Outputs are only driven once MOE is set; until then the timer
    // holds them at the idle level (low) because OSSI = 1.
    gpio::set_alternate(GPIOA, 8, 6);    // UH  TIM1_CH1
    gpio::set_alternate(GPIOC, 13, 4);   // UL  TIM1_CH1N
    gpio::set_alternate(GPIOA, 9, 6);    // VH  TIM1_CH2
    gpio::set_alternate(GPIOA, 12, 6);   // VL  TIM1_CH2N
    gpio::set_alternate(GPIOA, 10, 6);   // WH  TIM1_CH3
    gpio::set_alternate(GPIOB, 15, 4);   // WL  TIM1_CH3N

    TIM1->CR1 = TIM_CR1_CMS_0 | TIM_CR1_ARPE;  // center-aligned mode 1, buffered ARR
    TIM1->PSC = 0;
    TIM1->ARR = kPwmArr;
    TIM1->RCR = 1;  // update event once per PWM period

    // CH1..3: PWM mode 1, high side on while CNT < CCR.
    // CH4: PWM mode 2, rises just before the counter peak, where all low-side
    // switches are on and the shunt currents can be sampled.
    TIM1->CCMR1 = (kOcModePwm1 << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE |
                  (kOcModePwm1 << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    TIM1->CCMR2 = (kOcModePwm1 << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE |
                  (kOcModePwm2 << TIM_CCMR2_OC4M_Pos) | TIM_CCMR2_OC4PE;

    set_duty_ticks(kPwmArr / 2, kPwmArr / 2, kPwmArr / 2);
    TIM1->CCR4 = kPwmArr - kAdcTriggerLeadTicks;

    // Enable main and complementary outputs, active high.
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E | TIM_CCER_CC2NE |
                 TIM_CCER_CC3E | TIM_CCER_CC3NE | TIM_CCER_CC4E;

    // Dead time, and drive inactive levels when off (OSSR/OSSI). MOE stays 0.
    TIM1->BDTR = (static_cast<std::uint32_t>(kDeadTimeTicks) << TIM_BDTR_DTG_Pos) | TIM_BDTR_OSSR |
                 TIM_BDTR_OSSI;

    // Idle states low for all outputs (OISx = 0). TRGO = OC4REF: this is the
    // ADC trigger (TIM1_TRGO), the same routing MCSDK uses.
    constexpr std::uint32_t kMmsOc4Ref = 0b111;
    TIM1->CR2 = (kMmsOc4Ref << TIM_CR2_MMS_Pos);
    TIM1->EGR = TIM_EGR_UG;  // load preload registers
    TIM1->CR1 |= TIM_CR1_CEN;
}

void enable_outputs() { TIM1->BDTR |= TIM_BDTR_MOE; }
void disable_outputs() { TIM1->BDTR &= ~TIM_BDTR_MOE; }
bool outputs_enabled() { return TIM1->BDTR & TIM_BDTR_MOE; }

void set_duty_ticks(std::uint16_t u, std::uint16_t v, std::uint16_t w) {
    TIM1->CCR1 = u;
    TIM1->CCR2 = v;
    TIM1->CCR3 = w;
}

}  // namespace board::pwm
