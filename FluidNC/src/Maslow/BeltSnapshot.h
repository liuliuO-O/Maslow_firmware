#pragma once

#include "SpiderHardware.h"
#include "EncoderPosition.h"

namespace Spider {
// 格式 3 使用一个固定布局的数据块，避免四角分别更新时拼出跨次快照。
struct BeltGeometryRecord {
    int32_t directions;
    int32_t fixedZ;
    float outlet, end, scaleX, scaleY, spoilboard, work;
    float anchor[beltCount][3];
    float mmPerTurn[beltCount];

    bool matches(const BeltGeometryRecord& other) const {
        if (directions != other.directions || fixedZ != other.fixedZ ||
            !same(outlet, other.outlet) || !same(end, other.end) ||
            !same(scaleX, other.scaleX) || !same(scaleY, other.scaleY) ||
            !same(spoilboard, other.spoilboard) || !same(work, other.work)) return false;
        for (unsigned i = 0; i < beltCount; ++i) {
            if (mmPerTurn[i] <= 0 || !same(mmPerTurn[i], other.mmPerTurn[i])) return false;
            for (int j = 0; j < 3; ++j)
                if (!same(anchor[i][j], other.anchor[i][j])) return false;
        }
        return outlet > 0 && end >= 0 && scaleX > 0 && scaleY > 0;
    }
private:
    // 方向、标定或几何改变时宁可重建参考，不将旧位置用于新坐标系。
    static bool same(float left, float right) { return std::isfinite(left) && left == right; }
};

struct BeltSnapshot {
    BeltGeometryRecord geometry;
    float position[beltCount];
    uint16_t angle[beltCount];

    bool validPositions(const Travel* limits = nullptr) const {
        bool nearZero = true, extended = true;
        for (unsigned i = 0; i < beltCount; ++i) {
            if (!std::isfinite(position[i]) || angle[i] >= countsPerTurn) return false;
            nearZero &= std::fabs(position[i]) < 0.5f;
            extended &= limits ? limits[i].allows(position[i]) : insideStock(position[i]);
        }
        return nearZero || extended;
    }

    bool adjust(unsigned i, uint16_t now) {
        if (i >= beltCount || now >= countsPerTurn || angle[i] >= countsPerTurn) return false;
        const int32_t diff = MaslowEncoder::unwrapDelta(angle[i], now);
        if (diff <= -1024 || diff >= 1024) return false;
        position[i] -= float(diff) * geometry.mmPerTurn[i] / countsPerTurn;
        return std::isfinite(position[i]);
    }
};
static_assert(sizeof(BeltSnapshot) == 120, "Update saved belt format when changing the layout");
}  // namespace Spider
