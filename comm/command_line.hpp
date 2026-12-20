// Text commands from the PC: line assembly, splitting into words, number parsing.
#pragma once

#include <cstddef>
#include <cstring>

namespace mc {

// Collects characters into lines ending in '\n' ('\r' is ignored).
// An over-long line is dropped whole.
template <std::size_t N>
class LineReader {
public:
    // True when c completed a line; read it with line().
    bool feed(char c) {
        if (c == '\r') return false;
        if (c == '\n') {
            const bool ok = !overflow_;
            buf_[len_] = '\0';
            len_ = 0;
            overflow_ = false;
            return ok;
        }
        if (len_ + 1 < N) {
            buf_[len_++] = c;
        } else {
            overflow_ = true;
        }
        return false;
    }

    // Valid until the next feed(); may be modified (split_words).
    char* line() { return buf_; }

private:
    char buf_[N]{};
    std::size_t len_ = 0;
    bool overflow_ = false;
};

// Splits s in place at spaces/tabs. Returns the number of words stored (at most max).
inline std::size_t split_words(char* s, const char** words, std::size_t max) {
    std::size_t n = 0;
    while (*s) {
        while (*s == ' ' || *s == '\t') *s++ = '\0';
        if (!*s) break;
        if (n == max) return n;
        words[n++] = s;
        while (*s && *s != ' ' && *s != '\t') ++s;
    }
    return n;
}

// Decimal number: [-+]digits[.digits][e[-+]digits]. The whole string must match.
inline bool parse_float(const char* s, float& out) {
    bool negative = false;
    if (*s == '-' || *s == '+') negative = *s++ == '-';
    double v = 0.0;
    int digits = 0;
    while (*s >= '0' && *s <= '9') {
        v = v * 10.0 + (*s++ - '0');
        ++digits;
    }
    if (*s == '.') {
        ++s;
        double scale = 0.1;
        while (*s >= '0' && *s <= '9') {
            v += (*s++ - '0') * scale;
            scale *= 0.1;
            ++digits;
        }
    }
    if (digits == 0) return false;
    if (*s == 'e' || *s == 'E') {
        ++s;
        bool exp_negative = false;
        if (*s == '-' || *s == '+') exp_negative = *s++ == '-';
        if (!(*s >= '0' && *s <= '9')) return false;
        int e = 0;
        while (*s >= '0' && *s <= '9' && e < 100) e = e * 10 + (*s++ - '0');
        for (int i = 0; i < e; ++i) v = exp_negative ? v / 10.0 : v * 10.0;
    }
    if (*s != '\0') return false;
    out = static_cast<float>(negative ? -v : v);
    return true;
}

inline bool equals(const char* a, const char* b) { return std::strcmp(a, b) == 0; }

}  // namespace mc
