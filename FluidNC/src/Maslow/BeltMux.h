#pragma once

#include "SpiderHardware.h"

namespace Spider {
// TCA9546A 仅 B3..B0 有效。四个 AS5600 共用 0x36，切换时只写一个通道位。
// 使用与 TwoWire 相同的接口，以便在主机模拟总线故障，不修改通用八路库。
template <class Bus> class BeltMux {
public:
    bool begin(Bus& wire) {
        bus = &wire;
        ready = false;
        // 探测单通道和全断开两种状态。任何一次读写失败都不允许进入电机自检。
        const bool selected = writeMask(1) && readMatches(1);
        const bool cleared = writeMask(0) && readMatches(0);
        ready = selected && cleared;
        return ready;
    }

    bool setPort(uint8_t port) {
        if (!ready) return false;
        if (port >= beltCount) {
            writeMask(0);
            return false;
        }
        return writeMask(static_cast<uint8_t>(1u << port));
    }

private:
    Bus* bus = nullptr;
    bool ready = false;
    bool writeMask(uint8_t mask) {
        bus->beginTransmission(muxAddress);
        const bool queued = bus->write(mask) == 1;
        return bus->endTransmission() == 0 && queued;
    }
    bool readMatches(uint8_t expected) {
        if (bus->requestFrom(muxAddress, static_cast<uint8_t>(1)) != 1 || !bus->available()) return false;
        const int value = bus->read();
        return value >= 0 && (value & 0x0F) == expected;
    }
};
}  // namespace Spider
