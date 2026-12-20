#include <cstdint>
#include <cstring>

#include "byte_queue.hpp"
#include "check.hpp"
#include "command_line.hpp"
#include "spsc_ring.hpp"
#include "telemetry.hpp"

TEST_CASE(spsc_ring_fifo_and_full) {
    mc::SpscRing<int, 4> r;
    int out = 0;
    CHECK(!r.pop(out));
    for (int i = 0; i < 4; ++i) CHECK(r.push(i));
    CHECK(!r.push(99));
    CHECK(r.size() == 4);
    for (int i = 0; i < 4; ++i) {
        CHECK(r.pop(out));
        CHECK(out == i);
    }
    // Wraps around the storage.
    for (int k = 0; k < 10; ++k) {
        CHECK(r.push(k));
        CHECK(r.pop(out));
        CHECK(out == k);
    }
}

TEST_CASE(byte_queue_chunks_wrap) {
    mc::ByteQueue<8> q;
    CHECK(q.write("abcdef", 6) == 6);
    std::size_t len = 0;
    const std::uint8_t* p = q.chunk(len);
    CHECK(len == 6);
    CHECK(std::memcmp(p, "abcdef", 6) == 0);
    q.consume(6);

    // 5 bytes from index 6: chunk stops at the end of the storage.
    CHECK(q.write("ghijkXYZ", 8) == 8);
    CHECK(q.space() == 0);
    CHECK(q.write("!", 1) == 0);
    p = q.chunk(len);
    CHECK(len == 2);
    CHECK(std::memcmp(p, "gh", 2) == 0);
    q.consume(2);
    p = q.chunk(len);
    CHECK(len == 6);
    CHECK(std::memcmp(p, "ijkXYZ", 6) == 0);
    q.consume(6);
    q.chunk(len);
    CHECK(len == 0);
}

TEST_CASE(crc8_check_value) {
    // CRC-8 (poly 0x07, init 0) of "123456789" is 0xF4.
    const auto* s = reinterpret_cast<const std::uint8_t*>("123456789");
    CHECK(mc::crc8(s, 9) == 0xF4);
}

TEST_CASE(telemetry_frame_layout) {
    const mc::TelemetrySample s{
        .state = 3,
        .fault = 0,
        .cmd_rpm = 2000.0f,
        .ref_rpm = 1500.0f,
        .rpm = 1498.5f,
        .id_ref = 0.0f,
        .iq_ref = 0.12f,
        .id = -0.01f,
        .iq = 0.11f,
        .vd = -0.05f,
        .vq = 2.4f,
        .ipk = 0.3f,
        .vbus = 15.1f,
        .temp = 31.0f,
    };
    const auto f = mc::encode_telemetry(s, 0x1234);
    CHECK(f.size() == mc::kTelemetryFrame);
    CHECK(f[0] == 0xA5);
    CHECK(f[1] == 0x5A);
    CHECK(f[2] == mc::kTelemetryPayload);
    CHECK(f[3] == 0x34);
    CHECK(f[4] == 0x12);
    CHECK(f[5] == 3);
    CHECK(f[6] == 0);
    // First value (cmd_rpm), little endian.
    std::uint32_t bits = 0;
    for (int b = 0; b < 4; ++b) bits |= static_cast<std::uint32_t>(f[7 + b]) << (8 * b);
    float v;
    std::memcpy(&v, &bits, sizeof v);
    CHECK(v == 2000.0f);
    // Last value (temp).
    bits = 0;
    for (int b = 0; b < 4; ++b) bits |= static_cast<std::uint32_t>(f[7 + 44 + b]) << (8 * b);
    std::memcpy(&v, &bits, sizeof v);
    CHECK(v == 31.0f);
    CHECK(f.back() == mc::crc8(&f[2], 1 + mc::kTelemetryPayload));
}

TEST_CASE(line_reader_lines_and_overflow) {
    mc::LineReader<8> r;
    const char* in = "rpm 1\r\n";
    bool done = false;
    for (const char* p = in; *p; ++p) done = r.feed(*p);
    CHECK(done);
    CHECK_STR(r.line(), "rpm 1");

    // Too long: dropped, and the next line is clean.
    done = false;
    for (const char* p = "0123456789\n"; *p; ++p) done = r.feed(*p);
    CHECK(!done);
    for (const char* p = "stop\n"; *p; ++p) done = r.feed(*p);
    CHECK(done);
    CHECK_STR(r.line(), "stop");
}

TEST_CASE(split_words_in_place) {
    char s[] = "  set  cur_kp\t0.5 ";
    const char* w[4];
    CHECK(mc::split_words(s, w, 4) == 3);
    CHECK_STR(w[0], "set");
    CHECK_STR(w[1], "cur_kp");
    CHECK_STR(w[2], "0.5");

    char t[] = "a b c d e";
    CHECK(mc::split_words(t, w, 2) == 2);
    char e[] = "   ";
    CHECK(mc::split_words(e, w, 4) == 0);
}

TEST_CASE(parse_float_forms) {
    float v = 0.0f;
    CHECK(mc::parse_float("1500", v));
    CHECK(v == 1500.0f);
    CHECK(mc::parse_float("-1.5", v));
    CHECK(v == -1.5f);
    CHECK(mc::parse_float(".25", v));
    CHECK(v == 0.25f);
    CHECK(mc::parse_float("+3.", v));
    CHECK(v == 3.0f);
    CHECK(mc::parse_float("2.18e-3", v));
    CHECK_NEAR(v, 2.18e-3f, 1e-9f);
    CHECK(mc::parse_float("1E3", v));
    CHECK(v == 1000.0f);

    v = 7.0f;
    CHECK(!mc::parse_float("", v));
    CHECK(!mc::parse_float("-", v));
    CHECK(!mc::parse_float("1.5x", v));
    CHECK(!mc::parse_float("1e", v));
    CHECK(!mc::parse_float("abc", v));
    CHECK(v == 7.0f);
}
