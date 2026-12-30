#pragma once

#include "SpiderHardware.h"

namespace Spider {
struct Point {
    float x, y;
};

// TL、TR、BL、BR 顺序。沿用原标定坐标约定和边长范围，错误坐标不替换成可运动的假框架。
inline bool frameCenter(Point tl, Point tr, Point bl, Point br, Point& center) {
    if (!(tl.x < tr.x && br.x > bl.x && tl.y > bl.y && tr.y > br.y &&
          std::fabs(bl.x) <= 0.1f && std::fabs(bl.y) <= 0.1f && std::fabs(br.y) <= 0.1f)) return false;
    const Point corners[] = {tl, tr, br, bl};
    for (unsigned i = 0; i < 4; ++i) {
        const Point p = corners[i], q = corners[(i + 1) % 4];
        const float dx = q.x - p.x, dy = q.y - p.y;
        const float d2 = dx * dx + dy * dy;
        if (!(d2 >= 500.f * 500.f && d2 <= 5500.f * 5500.f)) return false;
    }
    // BL + t(TR−BL) = TL + u(BR−TL)，要求对角线在两个开线段内相交。
    const double x = tr.x - bl.x, y = tr.y - bl.y, a = br.x - tl.x, b = br.y - tl.y;
    const double dx = tl.x - bl.x, dy = tl.y - bl.y;
    const double det = x * b - y * a;
    if (!std::isfinite(det) || det == 0) return false;
    const double t = (dx * b - dy * a) / det, u = (dx * y - dy * x) / det;
    if (!(t > 0 && t < 1 && u > 0 && u < 1)) return false;
    center = {float(bl.x + x * t), float(bl.y + y * t)};
    return std::isfinite(center.x) && std::isfinite(center.y);
}

// A 模型沿锚点方向扣除出口和端头。零是无效几何的返回值，禁止送给执行器。
inline float radialLength(float dx, float dy, float height, float offset) {
    const float run = std::sqrt(dx * dx + dy * dy) - offset;
    if (!(run > 0) || !(offset >= 0) || !std::isfinite(run) || !std::isfinite(height)) return 0;
    return std::sqrt(run * run + height * height);
}

inline float toPlane(float length, float height, float offset) {
    if (!std::isfinite(length) || !std::isfinite(height) || !(length > std::fabs(height)) ||
        !std::isfinite(offset) || offset < 0) return 0;
    return std::sqrt((length - std::fabs(height)) * (length + std::fabs(height))) + offset;
}

// 内圈判最近点。外圈在有效半径域内是凸约束，检验两端即可，包含纯 Z 运动。
inline bool segmentInRange(Point from, Point to, Point anchor, float h0, float h1, float offset,
                           const Travel& limit = Travel{}) {
    const float x = from.x - anchor.x, y = from.y - anchor.y;
    const float dx = to.x - from.x, dy = to.y - from.y;
    const float norm2 = dx * dx + dy * dy;
    if (!std::isfinite(norm2) || !std::isfinite(offset) || offset < 0) return false;
    const float t = norm2 > 0 ? std::max(0.f, std::min(1.f, -(x * dx + y * dy) / norm2)) : 0.f;
    const float u = x + t * dx, v = y + t * dy;
    if (!(u * u + v * v > offset * offset)) return false;
    // 固定高度取精确最小值。动态高度以最小绝对高差给保守下界，避免漏检中段。
    const float minHeight = (h0 < 0) != (h1 < 0) ? 0.f : std::min(std::fabs(h0), std::fabs(h1));
    return limit.allows(radialLength(u, v, minHeight, offset)) &&
           limit.allows(radialLength(x, y, h0, offset)) &&
           limit.allows(radialLength(to.x - anchor.x, to.y - anchor.y, h1, offset));
}

// 两圆仅取上边线朝向框内的交点。相切、重合、非法量均不得作为定位成功。
inline bool intersectTop(Point left, Point right, double l, double r, Point center, float& x, float& y) {
    const double dx = double(right.x) - left.x, dy = double(right.y) - left.y;
    const double d2 = dx * dx + dy * dy;
    if (!(l > 0 && r > 0 && d2 > 0) || !std::isfinite(l + r + d2)) return false;
    const double d = std::sqrt(d2);
    if (d >= l + r || d <= std::fabs(l - r)) return false;
    const double along = ((l - r) * (l + r) + d2) / (2 * d);
    const double h2 = (l - along) * (l + along);
    if (!(h2 > 0)) return false;
    const double h = std::sqrt(h2);
    const float resultX = left.x - center.x + (along * dx + h * dy) / d;
    const float resultY = left.y - center.y + (along * dy - h * dx) / d;
    if (!std::isfinite(resultX) || !std::isfinite(resultY)) return false;
    x = resultX;
    y = resultY;
    return true;
}

// B 模型只用于离线对照。出口在机身坐标系中固定，偏航由外部测量给出。
inline float fixedExitLength(Point center, Point anchor, Point outlet, float yaw, float height, float end) {
    const float c = std::cos(yaw), s = std::sin(yaw);
    const float dx = anchor.x - center.x - (c * outlet.x - s * outlet.y);
    const float dy = anchor.y - center.y - (s * outlet.x + c * outlet.y);
    return radialLength(dx, dy, height, end);
}
}  // namespace Spider
