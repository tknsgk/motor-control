// Minimal number formatting for log output, without printf.
//
// Writes into a caller-provided buffer; hardware independent and unit-tested.
#pragma once

#include <cstddef>
#include <cstdint>

namespace mc {

class TextBuffer {
public:
    TextBuffer(char* buf, std::size_t capacity) : buf_(buf), cap_(capacity) { terminate(); }

    TextBuffer& str(const char* s) {
        while (*s) put(*s++);
        return terminate();
    }

    TextBuffer& integer(std::int32_t v) {
        if (v < 0) {
            put('-');
            // Negate via unsigned so INT32_MIN works.
            return unsigned_int(0u - static_cast<std::uint32_t>(v));
        }
        return unsigned_int(static_cast<std::uint32_t>(v));
    }

    TextBuffer& unsigned_int(std::uint32_t v) {
        char digits[10];
        int n = 0;
        do {
            digits[n++] = static_cast<char>('0' + v % 10);
            v /= 10;
        } while (v != 0);
        while (n > 0) put(digits[--n]);
        return terminate();
    }

    // Fixed-point output with `decimals` digits (0..6), rounded half away from zero.
    TextBuffer& fixed(float v, int decimals) {
        std::uint32_t scale = 1;
        for (int i = 0; i < decimals; ++i) scale *= 10;
        const bool negative = v < 0.0f;
        const float mag = negative ? -v : v;
        const auto scaled = static_cast<std::uint32_t>(mag * static_cast<float>(scale) + 0.5f);
        const std::uint32_t whole = scaled / scale;
        const std::uint32_t frac = scaled % scale;
        if (negative && scaled != 0) put('-');
        unsigned_int(whole);
        if (decimals > 0) {
            put('.');
            for (std::uint32_t div = scale / 10; div > 0; div /= 10) put(static_cast<char>('0' + (frac / div) % 10));
        }
        return terminate();
    }

    const char* c_str() const { return buf_; }
    std::size_t size() const { return len_; }
    void clear() {
        len_ = 0;
        terminate();
    }

private:
    void put(char c) {
        if (len_ + 1 < cap_) buf_[len_++] = c;
    }
    TextBuffer& terminate() {
        if (cap_ > 0) buf_[len_] = '\0';
        return *this;
    }

    char* buf_;
    std::size_t cap_;
    std::size_t len_ = 0;
};

}  // namespace mc
