#pragma once

#include <cstdint>

namespace MaslowEncoder {

// 沿用 main 的异常跳变阈值，累计前拦截。
constexpr int32_t maximumSampleDelta = 1536;

// 将 12 位角度差转换为最短有符号位移，要求相邻样本小于半圈。
inline int32_t unwrapDelta(uint16_t previous, uint16_t current) {
    int32_t delta = static_cast<int32_t>(current) - static_cast<int32_t>(previous);

    constexpr int32_t countsPerRevolution = 4096;
    constexpr int32_t halfRevolution      = countsPerRevolution / 2;

    if (delta > halfRevolution) {
        delta -= countsPerRevolution;
    } else if (delta < -halfRevolution) {
        delta += countsPerRevolution;
    }

    return delta;
}

}  // MaslowEncoder 命名空间
