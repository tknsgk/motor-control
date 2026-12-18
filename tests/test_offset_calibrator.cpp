#include "offset_calibrator.hpp"

#include "check.hpp"

TEST_CASE(calibrator_averages_constant_input) {
    mc::OffsetCalibrator<3> cal{16};
    for (int i = 0; i < 15; ++i) CHECK(!cal.add({2543, 2521, 2539}));
    CHECK(cal.add({2543, 2521, 2539}));
    const auto off = cal.offsets();
    CHECK(off[0] == 2543);
    CHECK(off[1] == 2521);
    CHECK(off[2] == 2539);
}

TEST_CASE(calibrator_rounds_mean) {
    mc::OffsetCalibrator<1> cal{4};
    cal.add({10});
    cal.add({10});
    cal.add({11});
    cal.add({11});  // mean 10.5 -> rounds to 11
    CHECK(cal.done());
    CHECK(cal.offsets()[0] == 11);
}

TEST_CASE(calibrator_ignores_samples_after_done) {
    mc::OffsetCalibrator<1> cal{2};
    cal.add({100});
    cal.add({100});
    CHECK(cal.add({4000}));  // already done, ignored
    CHECK(cal.offsets()[0] == 100);
}

TEST_CASE(calibrator_reset_starts_over) {
    mc::OffsetCalibrator<1> cal{2};
    cal.add({100});
    cal.add({100});
    cal.reset();
    CHECK(!cal.done());
    cal.add({200});
    cal.add({200});
    CHECK(cal.offsets()[0] == 200);
}

TEST_CASE(calibrator_no_overflow_with_full_scale_input) {
    // 2048 samples of 4095 = 8.4e6, far below uint32 range; check the result.
    mc::OffsetCalibrator<1> cal{2048};
    for (int i = 0; i < 2048; ++i) cal.add({4095});
    CHECK(cal.offsets()[0] == 4095);
}
