#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace lane {
inline double clamp(double x, double lo, double hi) {
    return std::max(lo, std::min(x, hi));
}

struct Estimate {
    bool valid = false, fork = false, stop_bar = false;
    int paired = 0, inferred = 0;
    double error = 0, heading = 0;
};

// 坐标以图像宽度归一化，图像左侧为正转向。每层单独学习透视下的车道宽度。
class Tracker {
    static constexpr int rows = 12;
    double widths[rows], centers[rows];
    bool initialized = false;

    // 在相邻三行中做多数表决，提取白色线段中心，排除文字碎点和横线。
    static std::vector<double> stripes(const uint8_t* p, int w, int stride) {
        std::vector<double> xs;
        int start = -1;
        for (int x = 0; x <= w; ++x) {
            bool white = x < w && ((p[x - stride] != 0) + (p[x] != 0) + (p[x + stride] != 0) >= 2);
            if (white && start < 0) start = x;
            if (!white && start >= 0) {
                if (x - start >= std::max(2, w / 200) && x - start <= w * 0.14)
                    xs.push_back((x + start) * 0.5 / w);
                start = -1;
            }
        }
        return xs;
    }

public:
    double near_width = 0.58, far_width = 0.23, top = 0.40, bottom = 0.90;

    void reset() { initialized = false; }

    // branch: -1 取左支，+1 取右支，0 维持连续。只在出现多个可信线对时选支。
    Estimate track(const uint8_t* mask, int w, int h, int stride, int branch) {
        Estimate out;
        if (w < 64 || h < 48 || stride < w) return out;
        double next[rows], learned[rows];
        double prediction = initialized ? centers[0] : 0.5;
        double slope = 0, near_sum = 0, far_sum = 0, near_weight = 0, far_weight = 0;
        int forks = 0;
        for (int i = 0; i < rows; ++i) {
            const double t = double(i) / (rows - 1);
            const int y = int((bottom + (top - bottom) * t) * (h - 1));
            if (y < 1 || y >= h - 1) return Estimate();
            const auto xs = stripes(mask + y * stride, w, stride);
            const double width = initialized ? widths[i] : near_width * (1 - t) + far_width * t;
            const double expected = initialized ? 0.8 * prediction + 0.2 * centers[i] : prediction;
            double best = std::numeric_limits<double>::infinity();
            double center = expected, observed = width, weight = 0;
            int pairs = 0;
            for (size_t j = 1; j < xs.size(); ++j) {
                double gap = xs[j] - xs[j - 1];
                double mid = (xs[j] + xs[j - 1]) * 0.5;
                if (gap < 0.53 * width || gap > 1.55 * width || std::abs(mid - expected) > 0.42)
                    continue;
                ++pairs;
                double cost = std::abs(mid - expected) + 0.48 * std::abs(gap - width)
                            - 0.38 * branch * (mid - expected);
                if (cost < best) {
                    best = cost;
                    center = mid;
                    observed = gap;
                }
            }
            if (pairs) {
                weight = 1;
                ++out.paired;
                if (pairs >= 2) ++forks;
            } else if (initialized || out.paired >= 2) {
                // 一侧短暂缺失时延用已测宽度，绝不把单条白线当成车道中心。
                for (double x : xs) {
                    for (int side : {-1, 1}) {
                        const double mid = x + side * width * 0.5;
                        const double cost = std::abs(mid - expected);
                        if (cost < best && cost < width * 0.38) {
                            best = cost;
                            center = mid;
                            weight = 0.35;
                        }
                    }
                }
                if (weight) ++out.inferred;
            }
            learned[i] = pairs == 1 ? width * 0.85 + observed * 0.15 : width;
            next[i] = center;
            if (i && weight) slope = 0.6 * slope + 0.4 * clamp(center - next[i - 1], -0.07, 0.07);
            prediction = clamp(center + slope, 0.05, 0.95);
            if (i < rows / 2) {
                near_sum += center * weight;
                near_weight += weight;
            } else {
                far_sum += center * weight;
                far_weight += weight;
            }
        }
        out.fork = forks >= 2;
        out.valid = near_weight >= 1.0 && (out.paired >= 3 || (initialized && out.paired + out.inferred >= 6));
        if (out.valid) {
            double near = near_sum / near_weight;
            double far = far_weight >= 1.0 ? far_sum / far_weight : near;
            out.heading = 2 * (near - far);
            out.error = clamp(2 * (0.5 - near) + 0.65 * out.heading, -1.0, 1.0);
            std::copy(next, next + rows, centers);
            std::copy(learned, learned + rows, widths);
            initialized = true;
        }
        // 终点必须在车道内部形成连续多行横带，侧边线和零散白字不计入。
        int consecutive = 0, band_height = 0;
        const int cx = int(clamp(initialized ? centers[0] : 0.5, 0.26, 0.74) * w);
        const int half = int((initialized ? widths[0] : near_width) * w * 0.32);
        if (half < 2 || cx - half < 0 || cx + half >= w) return out;
        for (int y = h * 3 / 4; y < h * 95 / 100; ++y) {
            int white = 0;
            for (int x = cx - half; x <= cx + half; ++x) white += mask[y * stride + x] != 0;
            consecutive = white > (2 * half + 1) * 0.82 ? consecutive + 1 : 0;
            band_height = std::max(band_height, consecutive);
        }
        // 过曝整片变白或没有边界证据时，不判为终点。
        out.stop_bar = initialized && out.paired >= 2 &&
                       band_height >= std::max(3, h / 100) && band_height < h * 0.16;
        return out;
    }
};

enum class Stage { Approach, Circle, Exit, Finished, Fault };

class Route {
    int fork_frames = 0, straight_frames = 0, finish_frames = 0;
    double last_yaw = 0, approach_turn = 0, exit_distance = 0;
    bool have_yaw = false;

public:
    Stage stage = Stage::Approach;
    bool national = false;
    int entry = 1;  // 右入口 +1，左入口 -1
    double distance = 0, turn = 0;
    double ring_start = 0.6, exit_min = 300, exit_target = 360, finish_min = 1.0;

    void reset() {
        stage = Stage::Approach;
        fork_frames = straight_frames = finish_frames = 0;
        distance = turn = approach_turn = exit_distance = 0;
        have_yaw = false;
    }

    void odometry(double ds, double yaw) {
        distance += ds;
        // 对跨 ±π 的航向变化解包，反向修正应抵扣累计量。
        double delta = have_yaw ? std::atan2(std::sin(yaw - last_yaw), std::cos(yaw - last_yaw)) : 0;
        last_yaw = yaw;
        have_yaw = true;
        const double deg = entry * delta * 180.0 / 3.141592653589793;
        if (stage == Stage::Circle) turn += deg;
        if (stage == Stage::Approach && distance >= ring_start)
            approach_turn = std::max(0.0, approach_turn + deg);
    }

    bool checkingFinish() const { return finish_frames > 0; }

    int branch() const {
        if (!national) return entry;
        if (stage == Stage::Approach && distance < ring_start) return entry;
        // 右入口逆时针，左入口顺时针，出环时优先外侧。
        return stage == Stage::Exit || turn >= exit_min ? entry : -entry;
    }

    void observe(const Estimate& e) {
        if (stage == Stage::Finished || stage == Stage::Fault) return;
        fork_frames = e.valid && e.fork ? fork_frames + 1 : 0;
        if (national && stage == Stage::Approach && distance >= ring_start &&
            e.valid && (fork_frames >= 3 || approach_turn >= 35)) {
            stage = Stage::Circle;
            turn = approach_turn;
            fork_frames = 0;
        }
        if (stage == Stage::Circle) {
            if (turn < exit_min) fork_frames = 0;
            if (turn > exit_target + 60 || turn < -50) {
                stage = Stage::Fault;
                return;
            }
            straight_frames = e.valid && e.paired >= 5 && !e.fork && std::abs(e.heading) < 0.10 &&
                              turn >= exit_target - 10 ? straight_frames + 1 : 0;
            if (turn >= exit_min && (fork_frames >= 3 || straight_frames >= 5)) {
                stage = Stage::Exit;
                exit_distance = distance;
            }
        }
        const bool allow_finish = (!national || stage == Stage::Exit) && distance - exit_distance >= finish_min;
        finish_frames = allow_finish && e.stop_bar ? finish_frames + 1 : 0;
        if (finish_frames >= 3) stage = Stage::Finished;
    }
};
}  // namespace lane
