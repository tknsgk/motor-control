#include "wave_capture.hpp"

#include <string>

#include "check.hpp"

TEST_CASE(wave_capture_fills_once_after_arm) {
    mc::WaveCapture<3> w;
    w.add(1.0f, 2.0f, 3.0f);  // not armed: ignored
    CHECK(!w.full());
    w.arm("t", 600.0f);
    w.add(0.0011f, -0.0016f, 1.5f);
    w.add(0.0f, 0.0f, 0.0f);
    CHECK(w.armed());
    w.add(-40.0f, 0.0f, 0.0f);  // saturates
    CHECK(w.full());
    CHECK(!w.armed());
    w.add(9.0f, 9.0f, 9.0f);  // full: ignored

    std::string out;
    w.print(16000, [&](const char* d, std::size_t n) { out.append(d, n); });
    CHECK_STR(out.c_str(),
              "WAVE t begin 600 16000\r\n"
              "WAVE t 0 1 -2 1500\r\n"
              "WAVE t 1 0 0 0\r\n"
              "WAVE t 2 -32768 0 0\r\n"
              "WAVE t end\r\n");
    CHECK(!w.full());
}
