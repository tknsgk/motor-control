// Math helpers.
#pragma once

namespace mc {

inline constexpr float kPi = 3.14159265358979f;
inline constexpr float kTwoPi = 2.0f * kPi;
inline constexpr float kSqrt3 = 1.73205081f;
inline constexpr float kInvSqrt3 = 0.57735027f;
inline constexpr float kSqrt3Over2 = 0.86602540f;

constexpr float clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

constexpr float max3(float a, float b, float c) {
    const float m = a > b ? a : b;
    return m > c ? m : c;
}

constexpr float min3(float a, float b, float c) {
    const float m = a < b ? a : b;
    return m < c ? m : c;
}

// Wrap into [0, 2*pi). Meant for small steps, not arbitrary angles.
constexpr float wrap_angle(float a) {
    while (a >= kTwoPi) a -= kTwoPi;
    while (a < 0.0f) a += kTwoPi;
    return a;
}

// Wrap into [-pi, pi). Meant for small steps, not arbitrary angles.
constexpr float wrap_angle_signed(float a) {
    while (a >= kPi) a -= kTwoPi;
    while (a < -kPi) a += kTwoPi;
    return a;
}

// Mechanical rpm <-> electrical rad/s.
constexpr float rpm_to_erad_s(float rpm, int pole_pairs) {
    return rpm * kTwoPi / 60.0f * static_cast<float>(pole_pairs);
}
constexpr float erad_s_to_rpm(float w, int pole_pairs) {
    return w * 60.0f / kTwoPi / static_cast<float>(pole_pairs);
}

}  // namespace mc
