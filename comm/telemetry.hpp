// Binary telemetry frame, interleaved with the text log on the same UART.
//
//   0xA5 0x5A  len  payload[len]  crc8(len, payload)
//   payload: u16 seq, u8 state, u8 fault, f32 x kTelemetryValues (little endian)
//
// Text lines never contain 0xA5, so a receiver resynchronises on the header.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace mc {

inline constexpr std::uint8_t kFrameSync0 = 0xA5;
inline constexpr std::uint8_t kFrameSync1 = 0x5A;

struct TelemetrySample {
    std::uint8_t state;
    std::uint8_t fault;
    // Order on the wire; keep in step with the PC tools.
    float cmd_rpm;  // speed command (potentiometer or PC)
    float ref_rpm;  // command after the slew-rate limit
    float rpm;
    float id_ref;
    float iq_ref;
    float id;
    float iq;
    float vd;
    float vq;
    float ipk;   // largest |phase current| in the averaging window
    float vbus;
    float temp;
};

inline constexpr std::size_t kTelemetryValues = 12;
inline constexpr std::size_t kTelemetryPayload = 4 + 4 * kTelemetryValues;
inline constexpr std::size_t kTelemetryFrame = 3 + kTelemetryPayload + 1;

// CRC-8, polynomial 0x07, initial value 0.
constexpr std::uint8_t crc8(const std::uint8_t* p, std::size_t n, std::uint8_t crc = 0) {
    for (std::size_t i = 0; i < n; ++i) {
        crc ^= p[i];
        for (int b = 0; b < 8; ++b) crc = static_cast<std::uint8_t>((crc & 0x80) ? (crc << 1) ^ 0x07 : crc << 1);
    }
    return crc;
}

inline std::array<std::uint8_t, kTelemetryFrame> encode_telemetry(const TelemetrySample& s, std::uint16_t seq) {
    std::array<std::uint8_t, kTelemetryFrame> f{};
    std::size_t i = 0;
    f[i++] = kFrameSync0;
    f[i++] = kFrameSync1;
    f[i++] = static_cast<std::uint8_t>(kTelemetryPayload);
    f[i++] = static_cast<std::uint8_t>(seq);
    f[i++] = static_cast<std::uint8_t>(seq >> 8);
    f[i++] = s.state;
    f[i++] = s.fault;
    const float values[kTelemetryValues]{s.cmd_rpm, s.ref_rpm, s.rpm, s.id_ref, s.iq_ref, s.id,
                                         s.iq,      s.vd,      s.vq,  s.ipk,    s.vbus,   s.temp};
    for (float v : values) {
        std::uint32_t bits;
        std::memcpy(&bits, &v, sizeof bits);
        for (int b = 0; b < 4; ++b) f[i++] = static_cast<std::uint8_t>(bits >> (8 * b));
    }
    f[i] = crc8(&f[2], 1 + kTelemetryPayload);
    return f;
}

}  // namespace mc
