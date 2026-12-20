# comm

Link to the PC over the UART:

| File | Purpose |
|---|---|
| `text_format.hpp` | printf-free number formatting for the text log |
| `wave_capture.hpp` | Phase-current waveform capture, printed as `WAVE` lines |
| `command_line.hpp` | Text commands: line assembly, word splitting, number parsing |
| `telemetry.hpp` | Binary telemetry frame (`A5 5A len payload crc8`), interleaved with the text |
| `byte_queue.hpp` | Byte FIFO handing out contiguous chunks for DMA transmission |
