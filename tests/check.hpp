// Tiny self-contained test harness (no external dependencies).
//
//   TEST_CASE(name) { CHECK(cond); CHECK_NEAR(a, b, tol); CHECK_STR(a, b); }
//
// Each test file is linked with tests/main.cpp, which runs every registered
// case and returns non-zero if any check failed.
#pragma once

#include <cmath>
#include <cstdio>
#include <cstring>

namespace test {

struct Case {
    const char* name;
    void (*fn)();
    Case* next;
};

inline Case*& registry() {
    static Case* head = nullptr;
    return head;
}

inline int& failures() {
    static int n = 0;
    return n;
}

struct Registrar {
    Registrar(Case* c) {
        c->next = registry();
        registry() = c;
    }
};

inline void fail(const char* file, int line, const char* what) {
    std::printf("  FAIL %s:%d: %s\n", file, line, what);
    ++failures();
}

}  // namespace test

#define TEST_CASE(name)                                                   \
    static void name();                                                   \
    static test::Case name##_case{#name, name, nullptr};                  \
    static test::Registrar name##_registrar{&name##_case};               \
    static void name()

#define CHECK(cond)                                                      \
    do {                                                                 \
        if (!(cond)) test::fail(__FILE__, __LINE__, #cond);              \
    } while (0)

#define CHECK_NEAR(actual, expected, tol)                                                     \
    do {                                                                                      \
        const double a_ = (actual), e_ = (expected);                                          \
        if (std::fabs(a_ - e_) > (tol)) {                                                     \
            char msg_[160];                                                                   \
            std::snprintf(msg_, sizeof msg_, "%s = %.6g, expected %.6g", #actual, a_, e_);    \
            test::fail(__FILE__, __LINE__, msg_);                                             \
        }                                                                                     \
    } while (0)

#define CHECK_STR(actual, expected)                                                           \
    do {                                                                                      \
        const char *a_ = (actual), *e_ = (expected);                                          \
        if (std::strcmp(a_, e_) != 0) {                                                       \
            char msg_[200];                                                                   \
            std::snprintf(msg_, sizeof msg_, "%s = \"%s\", expected \"%s\"", #actual, a_, e_); \
            test::fail(__FILE__, __LINE__, msg_);                                             \
        }                                                                                     \
    } while (0)
