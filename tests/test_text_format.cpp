#include "text_format.hpp"

#include <cstdint>

#include "check.hpp"

TEST_CASE(text_integers) {
    char buf[32];
    mc::TextBuffer t{buf, sizeof buf};
    t.integer(0);
    CHECK_STR(t.c_str(), "0");
    t.clear();
    t.integer(-42).str(" ").integer(2543);
    CHECK_STR(t.c_str(), "-42 2543");
    t.clear();
    t.integer(INT32_MIN);
    CHECK_STR(t.c_str(), "-2147483648");
    t.clear();
    t.unsigned_int(4294967295u);
    CHECK_STR(t.c_str(), "4294967295");
}

TEST_CASE(text_fixed_point) {
    char buf[32];
    mc::TextBuffer t{buf, sizeof buf};
    t.fixed(15.137f, 2);
    CHECK_STR(t.c_str(), "15.14");
    t.clear();
    t.fixed(-0.014f, 3);
    CHECK_STR(t.c_str(), "-0.014");
    t.clear();
    t.fixed(0.0294f, 5);
    CHECK_STR(t.c_str(), "0.02940");
    t.clear();
    t.fixed(30.45f, 0);
    CHECK_STR(t.c_str(), "30");
}

TEST_CASE(text_fixed_no_negative_zero) {
    char buf[16];
    mc::TextBuffer t{buf, sizeof buf};
    t.fixed(-0.0004f, 3);  // rounds to zero: no minus sign
    CHECK_STR(t.c_str(), "0.000");
}

TEST_CASE(text_truncates_at_capacity) {
    char buf[6];
    mc::TextBuffer t{buf, sizeof buf};
    t.str("abcdefgh");
    CHECK_STR(t.c_str(), "abcde");  // 5 chars + terminator
    CHECK(t.size() == 5);
}
