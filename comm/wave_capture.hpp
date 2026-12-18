// Phase-current capture: filled sample by sample in the ISR, printed from the main loop.
// Output: "WAVE <tag> begin <rpm> <fs>", "WAVE <tag> <n> <ia> <ib> <ic>" [mA], "WAVE <tag> end".
#pragma once

#include <array>
#include <cstdint>

#include "text_format.hpp"

namespace mc {

template <int N>
class WaveCapture {
public:
    // Start capturing from the next sample.
    void arm(const char* tag, float rpm) {
        tag_ = tag;
        rpm_ = rpm;
        len_ = 0;
        armed_ = true;
    }

    // ISR side.
    void add(float ia, float ib, float ic) {
        if (!armed_) return;
        const int n = len_;
        buf_[n] = {to_ma(ia), to_ma(ib), to_ma(ic)};
        len_ = n + 1;
        if (n + 1 == N) armed_ = false;
    }

    bool armed() const { return armed_; }
    bool full() const { return len_ == N; }

    // Main-loop side: write(const char*, size) sends one line.
    template <class Write>
    void print(int fs_hz, Write write) {
        char buf[64];
        TextBuffer t{buf, sizeof buf};
        t.str("WAVE ").str(tag_).str(" begin ").fixed(rpm_, 0).str(" ").integer(fs_hz).str("\r\n");
        write(t.c_str(), t.size());
        for (int n = 0; n < N; ++n) {
            t.clear();
            t.str("WAVE ").str(tag_).str(" ").integer(n);
            t.str(" ").integer(buf_[n].a).str(" ").integer(buf_[n].b).str(" ").integer(buf_[n].c).str("\r\n");
            write(t.c_str(), t.size());
        }
        t.clear();
        t.str("WAVE ").str(tag_).str(" end\r\n");
        write(t.c_str(), t.size());
        len_ = 0;
    }

private:
    struct Sample {
        std::int16_t a, b, c;
    };

    static std::int16_t to_ma(float amps) {
        const float ma = amps * 1000.0f;
        const float clamped = ma > 32767.0f ? 32767.0f : (ma < -32768.0f ? -32768.0f : ma);
        return static_cast<std::int16_t>(clamped < 0.0f ? clamped - 0.5f : clamped + 0.5f);
    }

    std::array<Sample, N> buf_{};
    const char* tag_ = nullptr;  // zero-initialized: the object lives in .bss
    float rpm_ = 0.0f;
    volatile int len_ = 0;
    volatile bool armed_ = false;
};

}  // namespace mc
