// USART2 on the ST-LINK virtual COM port, blocking TX.
#pragma once

#include <cstddef>

namespace board::uart {

void init();
void write(const char* data, std::size_t len);
void write(const char* text);  // zero-terminated

}  // namespace board::uart
