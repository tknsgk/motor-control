// Averages N samples per channel to find the zero-current ADC offset.
//
// Run it while no current flows (power stage off, PWM timer still triggering
// the ADC). Reference: MCSDK R3_2_HFCurrentsCalibration*, which averages
// samples the same way during the "offset calibration" state.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace mc {

template <std::size_t Channels>
class OffsetCalibrator {
public:
    explicit constexpr OffsetCalibrator(std::uint32_t samples) : samples_(samples) {}

    void reset() {
        sums_.fill(0);
        count_ = 0;
    }

    // Returns true once enough samples have been collected; extra samples are ignored.
    bool add(const std::array<std::uint16_t, Channels>& raw) {
        if (done()) return true;
        for (std::size_t i = 0; i < Channels; ++i) sums_[i] += raw[i];
        ++count_;
        return done();
    }

    bool done() const { return count_ >= samples_; }

    // Rounded mean per channel. Valid once done().
    std::array<std::int32_t, Channels> offsets() const {
        std::array<std::int32_t, Channels> out{};
        for (std::size_t i = 0; i < Channels; ++i)
            out[i] = static_cast<std::int32_t>((sums_[i] + samples_ / 2) / samples_);
        return out;
    }

private:
    std::uint32_t samples_;
    std::uint32_t count_ = 0;
    std::array<std::uint32_t, Channels> sums_{};
};

}  // namespace mc
