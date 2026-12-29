#pragma once

namespace BeltMotion {
// 规划器以四带合成路径计算速度和加速度，不等于笔尖实测速度。
constexpr float debugRate = 20.f * 60.f;
constexpr float debugAcceleration = 45.f * 3600.f;
inline void limitDebugBlock(float& rapid, float& programmed, float& acceleration) {
    if (rapid > debugRate) rapid = debugRate;
    if (programmed > rapid) programmed = rapid;
    if (acceleration > debugAcceleration) acceleration = debugAcceleration;
}
}  // namespace BeltMotion
