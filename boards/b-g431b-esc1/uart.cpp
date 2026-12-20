#include "uart.hpp"

#include <cstdint>

#include "board.hpp"
#include "byte_queue.hpp"
#include "system.hpp"

namespace board::uart {
namespace {

// DMAMUX request lines (RM0440, DMAMUX table).
constexpr std::uint32_t kReqUsart2Rx = 26;
constexpr std::uint32_t kReqUsart2Tx = 27;

constexpr std::size_t kRxSize = 256;

mc::ByteQueue<4096> g_tx;
volatile std::size_t g_tx_busy = 0;  // bytes in the running DMA transfer, 0 = idle
std::uint8_t g_rx[kRxSize];
std::size_t g_rx_tail = 0;

// Starts a transfer of the next contiguous chunk. DMA interrupt context, or
// main loop with that interrupt masked.
void start_next() {
    std::size_t len;
    const std::uint8_t* p = g_tx.chunk(len);
    if (len == 0) return;
    DMA1_Channel1->CCR = 0;
    DMA1_Channel1->CMAR = reinterpret_cast<std::uint32_t>(p);
    DMA1_Channel1->CNDTR = len;
    DMA1_Channel1->CCR = DMA_CCR_MINC | DMA_CCR_DIR | DMA_CCR_TCIE | DMA_CCR_EN;
    g_tx_busy = len;
}

void kick() {
    NVIC_DisableIRQ(DMA1_Channel1_IRQn);
    if (g_tx_busy == 0) start_next();
    NVIC_EnableIRQ(DMA1_Channel1_IRQn);
}

}  // namespace

void init() {
    RCC->APB1ENR1 |= RCC_APB1ENR1_USART2EN;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN | RCC_AHB1ENR_DMAMUX1EN;
    (void)RCC->AHB1ENR;
    gpio::set_alternate(GPIOB, 3, 7);  // TX
    gpio::set_alternate(GPIOB, 4, 7);  // RX

    USART2->CR1 = 0;
    USART2->BRR = (kSysClkHz + kUartBaud / 2) / kUartBaud;  // 16x oversampling, PCLK1 = SYSCLK
    USART2->CR3 = USART_CR3_DMAT | USART_CR3_DMAR | USART_CR3_OVRDIS;

    // DMA1 channel n is fed by DMAMUX1 channel n-1.
    DMAMUX1_Channel0->CCR = kReqUsart2Tx;
    DMAMUX1_Channel1->CCR = kReqUsart2Rx;

    DMA1_Channel1->CCR = 0;
    DMA1_Channel1->CPAR = reinterpret_cast<std::uint32_t>(&USART2->TDR);

    DMA1_Channel2->CCR = 0;
    DMA1_Channel2->CPAR = reinterpret_cast<std::uint32_t>(&USART2->RDR);
    DMA1_Channel2->CMAR = reinterpret_cast<std::uint32_t>(g_rx);
    DMA1_Channel2->CNDTR = kRxSize;
    DMA1_Channel2->CCR = DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_EN;

    USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;

    // Below the current-sampling interrupt.
    NVIC_SetPriority(DMA1_Channel1_IRQn, 8);
    NVIC_EnableIRQ(DMA1_Channel1_IRQn);
}

void write(const char* data, std::size_t len) {
    while (len > 0) {
        const std::size_t n = g_tx.write(data, len);
        data += n;
        len -= n;
        kick();
    }
}

void write(const char* text) {
    std::size_t len = 0;
    while (text[len] != '\0') ++len;
    write(text, len);
}

bool try_write(const void* data, std::size_t len) {
    if (g_tx.space() < len) return false;
    g_tx.write(data, len);
    kick();
    return true;
}

void flush() {
    while (g_tx.size() != 0) {
    }
}

bool read(char& c) {
    const std::size_t head = (kRxSize - DMA1_Channel2->CNDTR) % kRxSize;
    if (g_rx_tail == head) return false;
    c = static_cast<char>(g_rx[g_rx_tail]);
    g_rx_tail = (g_rx_tail + 1) % kRxSize;
    return true;
}

}  // namespace board::uart

extern "C" void DMA1_Channel1_IRQHandler() {
    using namespace board::uart;
    if (DMA1->ISR & DMA_ISR_TCIF1) {
        DMA1->IFCR = DMA_IFCR_CGIF1;
        g_tx.consume(g_tx_busy);
        g_tx_busy = 0;
        start_next();
    }
}
