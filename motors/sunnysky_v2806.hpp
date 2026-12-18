// SunnySky V2806-KV400 in physical units (see docs/motor-sunnysky-v2806-kv400.md).
#pragma once

#include "math.hpp"

namespace motor {

inline constexpr int kPolePairs = 7;
inline constexpr float kRphase = 0.4f;     // ohm, phase incl. wiring and switches
inline constexpr float kLphase = 148e-6f;  // henry, catalog 296 uH taken as line-to-line
// Flux linkage [V s/rad] from Kv = 400 rpm/V (line-to-line peak).
inline constexpr float kLambda = 60.0f / (mc::kTwoPi * 400.0f * mc::kSqrt3 * kPolePairs);

}  // namespace motor
