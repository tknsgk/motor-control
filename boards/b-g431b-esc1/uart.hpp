// USART2 on the ST-LINK virtual COM port.
// TX: software queue drained by DMA1 channel 1 (its interrupt chains the transfers).
// RX: DMA1 channel 2 into a circular buffer.
// write/try_write/read are for the main loop only.
#pragma once

#include <cstddef>

namespace board::uart {

void init();

// Queues the bytes, waiting for room if needed.
void write(const char* data, std::size_t len);
void write(const char* text);  // zero-terminated

// Queues all bytes or none.
bool try_write(const void* data, std::size_t len);

// Waits until everything queued has been handed to the DMA.
void flush();

// Next received byte, if any.
bool read(char& c);

}  // namespace board::uart
