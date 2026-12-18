#include "check.hpp"

int main() {
    int cases = 0;
    for (test::Case* c = test::registry(); c; c = c->next) {
        const int before = test::failures();
        c->fn();
        std::printf("%s %s\n", test::failures() == before ? "ok  " : "FAIL", c->name);
        ++cases;
    }
    std::printf("%d cases, %d failed checks\n", cases, test::failures());
    return test::failures() == 0 ? 0 : 1;
}
