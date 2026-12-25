#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace lane {

struct Pose {
    double x, y, yaw;
};

struct Point {
    double x, y;
};

// 在 base_link 下计算净空，x 向前、y 向左。雷达位置来自实际 TF。
struct Cloud {
    std::vector<Point> points;
    int front = 0, left = 0, right = 0;

    bool project(const std::vector<float>& ranges, double start, double step,
                 double min_range, double max_range, const Pose& laser) {
        points.clear();
        front = left = right = 0;
        if (!std::isfinite(laser.x) || !std::isfinite(laser.y) || !std::isfinite(laser.yaw) ||
            !std::isfinite(start) || !std::isfinite(step) || step == 0 ||
            !(min_range >= 0 && max_range > min_range)) return false;
        points.reserve(ranges.size());
        for (size_t i = 0; i < ranges.size(); ++i) {
            const double r = ranges[i];
            if (!std::isfinite(r) || r <= 0 || r < min_range || r > max_range) continue;
            const double a = start + i * step + laser.yaw;
            const double dx = std::cos(a), dy = std::sin(a);
            if (dx > 0.94) ++front;
            if (dy > 0.80) ++left;
            if (dy < -0.80) ++right;
            points.push_back({laser.x + r * dx, laser.y + r * dy});
        }
        // YDLIDAR 用 0 和 +Inf 填充无回波的角度，不能据此判定道路畅通。
        return front >= 3;
    }

    bool sees(int side) const { return (side > 0 ? left : right) >= 3; }

    bool clear(double back, double ahead, double lo, double hi) const {
        for (const auto& p : points)
            if (p.x >= back && p.x <= ahead && p.y >= lo && p.y <= hi) return false;
        return true;
    }
};

struct Motion {
    double forward, lateral;
    const char* status;
};

class Avoidance {
public:
    // 长宽由 ucar_nav 的底盘 footprint 向上取整。下述距离单位均为米。
    double nose = 0.20, rear = 0.16, half_width = 0.14, margin = 0.05;
    double trigger = 0.38, hard_stop = 0.10, max_offset = 0.52;
    double pass_limit = 1.35, speed = 0.14, timeout = 18.0;
    int preferred = 1;

    bool valid() const {
        return std::isfinite(nose + rear + half_width + margin + trigger + hard_stop + max_offset +
                             pass_limit + speed + timeout) && nose > 0 && rear > 0 && half_width > 0 && margin > 0 &&
               trigger > hard_stop && hard_stop > margin && max_offset > half_width + margin &&
               pass_limit > nose + trigger + rear + margin && speed > 0 && timeout > 0;
    }

    void reset() {
        phase = Phase::Follow;
        hits = clear_count = 0;
        progress = 0;
    }
    bool failed() const { return phase == Phase::Fault; }
    bool tracking() const { return phase == Phase::Follow; }
    bool maneuvering() const { return phase == Phase::Shift || phase == Phase::Pass || phase == Phase::Return; }
    double passedDistance() const { return progress; }

    // 每次仅消费一帧雷达，防止把多帧图像当成多次障碍确认。
    Motion update(const Cloud& cloud, const Pose& pose, double now, bool straight) {
        if (phase == Phase::Fault || !std::isfinite(pose.x) || !std::isfinite(pose.y) ||
            !std::isfinite(pose.yaw)) return halt();
        const double w = half_width + margin;
        double nearest = std::numeric_limits<double>::infinity();
        for (const auto& p : cloud.points)
            if (p.x >= 0 && std::abs(p.y) <= w) nearest = std::min(nearest, p.x);

        if (!maneuvering()) {
            if (nearest > nose + trigger) {
                hits = 0;
                if (!tracking() && ++clear_count < 2) return {0, 0, "checking_clear"};
                phase = Phase::Follow;
                return {0, 0, "tracking"};
            }
            phase = Phase::Wait;
            clear_count = 0;
            hits = std::min(3, hits + 1);
            if (nearest <= nose + hard_stop) return {0, 0, "too_close"};
            if (!straight || hits < 3) return {0, 0, "obstacle_wait"};

            // 先检查横移扫过的车身，再检查候选通道。优先较小的横移量。
            double offset = 0;
            for (double d = std::min(0.28, max_offset); ; d = std::min(d + 0.04, max_offset)) {
                for (int side : {preferred, -preferred}) {
                    const double y = side * d;
                    if (!sideClear(cloud, y)) continue;
                    // 预留横移到位容差，避免刚切换到前进时仍擦到通道边缘。
                    const double passage = w + 0.025;
                    if (cloud.clear(-rear - margin, nearest + 0.40, y - passage, y + passage)) {
                        offset = y;
                        break;
                    }
                }
                if (offset != 0 || d >= max_offset) break;
            }
            if (offset == 0) return {0, 0, "blocked"};
            origin = pose;
            start = now;
            target = offset;
            pass_min = nearest + rear + margin + 0.10;
            progress = 0;
            phase = Phase::Shift;
        }

        const double dx = pose.x - origin.x, dy = pose.y - origin.y;
        const double c = std::cos(origin.yaw), s = std::sin(origin.yaw);
        progress = dx * c + dy * s;
        const double lateral = -dx * s + dy * c;
        const double yaw = pose.yaw - origin.yaw;
        // 超时、非预期旋转或位移异常时锁停，不能在偏离原路后直接恢复巡线。
        if (now - start > timeout || std::cos(yaw) < 0.985 ||
            std::abs(lateral) > max_offset + 0.06 || progress < -0.06 || progress > pass_limit)
            return halt();

        const int side = target > 0 ? 1 : -1;
        if (phase == Phase::Shift) {
            const double remain = target - lateral;
            if (std::abs(remain) > 0.018) {
                if (nearest <= nose + hard_stop || !sideClear(cloud, remain))
                    return {0, 0, "shift_blocked"};
                return {0, std::copysign(speed, remain), "avoiding_shift"};
            }
            phase = Phase::Pass;
        }
        if (phase == Phase::Pass) {
            if (std::abs(lateral - target) > 0.06) return halt();
            // 车尾越过障碍且回程走廊连续两帧可用，才能向原车道横移。
            if (progress >= pass_min && sideClear(cloud, -lateral)) {
                if (++clear_count < 2) return {0, 0, "checking_return"};
                phase = Phase::Return;
            } else {
                clear_count = 0;
                if (nearest <= nose + trigger || !cloud.sees(-side) ||
                    !cloud.clear(-rear - margin, nose + margin, -w, w))
                    return {0, 0, "pass_blocked"};
                return {speed, 0, "avoiding_pass"};
            }
        }
        if (std::abs(lateral) <= 0.018) {
            phase = Phase::Wait;
            hits = clear_count = 0;
            return {0, 0, "reacquiring"};
        }
        if (nearest <= nose + hard_stop || !sideClear(cloud, -lateral)) return {0, 0, "return_blocked"};
        return {0, -std::copysign(speed, lateral), "avoiding_return"};
    }

private:
    enum class Phase { Follow, Wait, Shift, Pass, Return, Fault };
    Phase phase = Phase::Follow;
    Pose origin{};
    double start = 0, target = 0, pass_min = 0, progress = 0;
    int hits = 0, clear_count = 0;

    bool sideClear(const Cloud& cloud, double delta) const {
        const double w = half_width + margin;
        return cloud.sees(delta > 0 ? 1 : -1) &&
               cloud.clear(-rear - margin, nose + margin, std::min(0.0, delta) - w,
                           std::max(0.0, delta) + w);
    }

    Motion halt() {
        phase = Phase::Fault;
        return {0, 0, "avoidance_fault"};
    }
};
}  // namespace lane
