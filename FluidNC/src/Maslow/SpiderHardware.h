#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

// Spider 样机，单位为 mm、s、V、A。铭牌与设计值不得直接当作保护门槛。
namespace Spider {
constexpr float outletRadius = 140.25f;
// 总装 v33 四角传动一致，输出轴距中心 89 mm，收线盘轴距中心 95 mm。
constexpr float reportedShaftRadius = 89.0f;
constexpr float cadDrumRadiusFromCenter = 95.0f;
constexpr float coreDiameter = 50.0f;
constexpr float fullDiameter = 77.0f;
constexpr float layerThickness = 1.0f;  // 用户估计带厚，仅用于估算卷径
constexpr float beltStock = 10000.0f;
constexpr float knotsTotal = 44.0f;
constexpr unsigned beltCount = 4;
constexpr float netLength = (beltStock - knotsTotal) / beltCount;
constexpr float initialExtension = 661.356445f;  // 当前水平调试配置，可由 YAML 覆盖
constexpr float pi = 3.14159265358979323846f;

// 37R-520-2460 的转速按减速箱输出解释，箱后另有 24/36 内齿传动。
constexpr float gearboxRatio = 60.0f;
constexpr float drumRatio = 36.0f / 24.0f;
constexpr float ratedRPM = 75.0f;
constexpr float freeRPM = 100.0f;
constexpr float supplyV = 24.0f;
constexpr float startingV = 2.2f;
constexpr float noLoadA = 0.05f;
constexpr float ratedA = 0.32f;
constexpr float stallA = 0.70f;
constexpr float ratedTorqueKgfCm = 3.5f;
constexpr float stallTorqueKgfCm = 10.0f;

// DRV8876 第 6、12、13 页，IPROPI 对地 1.5 kΩ，另经 10 kΩ/1 µF 送 ADC。
// 只用于标定对照。原始 ADC 码、瞬时电流和张力不可互换。
constexpr float senseVoltsPerAmp = 0.001f * 1500.0f;
constexpr float choppingReferenceV = 3.3f;
constexpr float choppingA = choppingReferenceV / senseVoltsPerAmp;
constexpr int sdaPin = 5;
constexpr int sclPin = 4;
constexpr uint32_t busHz = 200000;
constexpr uint8_t muxAddress = 0x70;
constexpr unsigned pwmHz = 16000;
constexpr unsigned pwmBits = 10;

// 外接 AS5600 独立测长。用户确认 22 齿，有效节距暂用 M4，不能用卷盘转速反推带长。
constexpr float effectivePitch = 1.9988f;
constexpr float encoderTeeth = 22.0f;
constexpr unsigned countsPerTurn = 4096;
constexpr float encoderTravel = effectivePitch * encoderTeeth;
constexpr float endExtension = 10.0f;  // 实测固定端长度，假定与回收零位相符，可由 YAML 覆盖
constexpr int32_t savedBeltFormat = 3;
static_assert(netLength == 2489 && initialExtension < netLength, "Check Spider belt stock");

// 物料长度只是绝对上界。盘内固定段、留圈及内部带路会继续缩小行程。
inline bool insideStock(double length) {
    return std::isfinite(length) && length > 0.0 && length < netLength;
}

// 行程是编码轮外露读数的开区间。默认只按物料上界排除必不可达的命令。
struct Travel {
    float minimum = 0;
    float maximum = netLength;
    bool valid() const { return minimum >= 0 && minimum < maximum && maximum <= netLength; }
    bool allows(double length) const { return valid() && length > minimum && length < maximum; }
};

inline bool allAllow(const Travel (&limits)[beltCount], double length) {
    for (const auto& range : limits)
        if (!range.allows(length)) return false;
    return true;
}

inline float layerRadius(float extended) {
    const float core = coreDiameter * 0.5f;
    const float wound = std::max(0.0f, std::min(netLength, netLength - extended));
    return std::sqrt(core * core + layerThickness * wound / pi);
}

inline float drumRadius(float extended) {
    // 有效叠层厚度待测，卷径估算仍受满盘外径限制。
    return std::min(0.5f * fullDiameter, layerRadius(extended));
}

inline float gearboxRPM(float beltSpeed, float extended) {
    return beltSpeed * (60.0f * drumRatio) / (2.0f * pi * drumRadius(extended));
}

inline float speedAtRPM(float rpm, float extended) {
    return rpm * (2.0f * pi * drumRadius(extended)) / (60.0f * drumRatio);
}
}  // namespace Spider
