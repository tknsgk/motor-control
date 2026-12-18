#include "uart.hpp"

#include "board.hpp"
#include "system.hpp"

namespace board::uart {

void init() {
    RCC->APB1ENR1 |= RCC_APB1ENR1_USART2EN;
    (void)RCC->APB1ENR1;
    gpio::set_alternate(GPIOB, 3, 7);  // TX
    gpio::set_alternate(GPIOB, 4, 7);  // RX

    USART2->CR1 = 0;
    USART2->BRR = (kSysClkHz + kUartBaud / 2) / kUartBaud;  // 16x oversampling, PCLK1 = SYSCLK
    USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

void write(const char* data, std::size_t len) {
    for (std::size_t i = 0; i < len; ++i) {
        while (!(USART2->ISR & USART_ISR_TXE_TXFNF)) {
        }
        USART2->TDR = static_cast<unsigned char>(data[i]);
    }
}

void write(const char* text) {
    std::size_t len = 0;
    while (text[len] != '\0') ++len;
    write(text, len);
}

}  // namespace board::uart
