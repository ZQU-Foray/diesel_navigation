// Copyright 2026 Foray
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "diesel/nav/pursuit_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace diesel {
namespace nav {
namespace {

double clamp(double v, double lo, double hi) {
    return std::max(lo, std::min(hi, v));
}

double distance(const Vec2& a, const Vec2& b) {
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    return std::sqrt(dx * dx + dy * dy);
}

/// 把角度折回 (-pi, pi]。
double normalize_angle(double a) {
    constexpr double kPi = 3.14159265358979323846;
    while (a > kPi) {
        a -= 2.0 * kPi;
    }
    while (a <= -kPi) {
        a += 2.0 * kPi;
    }
    return a;
}

/// 把 `p` 投到线段 [a,b] 上的参数 t（夹在 0..1）。
double project_param(const Vec2& a, const Vec2& b, const Vec2& p) {
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double len2 = dx * dx + dy * dy;
    if (len2 < 1e-18) {
        return 0.0;
    }
    return clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / len2, 0.0, 1.0);
}

/// 从 `from` 沿路径向前走 `lookahead` 米，返回那个点（路径不够长就给终点）。
/// @note 必须先找"车在路径上的位置"再往前走；从 path[0] 起算会让车过了目标点就倒车
///       （2026-11-03 审计 PC-1，实测只走到 1.365 m）。
Vec2 lookahead_point(const Path& path, const Vec2& from, double lookahead, double s_hint = -1.0,
                     double* out_s = nullptr, double* out_cross = nullptr) {
    // 1) 各段累计弧长
    const size_t n = path.size();
    std::vector<double> cum(n, 0.0);
    for (size_t i = 0; i + 1 < n; ++i) {
        cum[i + 1] = cum[i] + distance({path[i].x, path[i].y}, {path[i + 1].x, path[i + 1].y});
    }

    // 2) 找车投影到路径上的弧长 s0
    //
    //    有 `s_hint` 时只在上次进度附近找（只许往前看、不许往回跳）：
    //    全局投影在弯道旁会跳段，前视点来回翻，车就原地甩（2026-12-04 实测卡死）。
    double s0 = 0.0;
    double best = std::numeric_limits<double>::max();
    const double kWindowBack = 0.60;
    const double kWindowAhead = 1.50;
    for (size_t i = 0; i + 1 < n; ++i) {
        if (s_hint >= 0.0 &&
            (cum[i + 1] < s_hint - kWindowBack || cum[i] > s_hint + kWindowAhead)) {
            continue;
        }
        const Vec2 a{path[i].x, path[i].y};
        const Vec2 b{path[i + 1].x, path[i + 1].y};
        const double t = project_param(a, b, from);
        const Vec2 q{a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t};
        const double d2 = (q.x - from.x) * (q.x - from.x) + (q.y - from.y) * (q.y - from.y);
        if (d2 < best) {
            best = d2;
            s0 = cum[i] + t * distance(a, b);
        }
    }

    if (s_hint >= 0.0 && best == std::numeric_limits<double>::max()) {
        // 窗口里一格都没扫到（换路径了 / hint 太旧）：退回全局投影。
        for (size_t i = 0; i + 1 < n; ++i) {
            const Vec2 a{path[i].x, path[i].y};
            const Vec2 b{path[i + 1].x, path[i + 1].y};
            const Vec2 ab{b.x - a.x, b.y - a.y};
            const double len2 = ab.x * ab.x + ab.y * ab.y;
            if (len2 < 1e-12) {
                continue;
            }
            const double t =
                clamp(((from.x - a.x) * ab.x + (from.y - a.y) * ab.y) / len2, 0.0, 1.0);
            const Vec2 p{a.x + ab.x * t, a.y + ab.y * t};
            const double d = distance(from, p);
            if (d < best) {
                best = d;
                s0 = cum[i] + t * (cum[i + 1] - cum[i]);
            }
        }
    }
    if (out_s != nullptr) {
        *out_s = s0;
    }
    if (out_cross != nullptr) {
        *out_cross = best; // 车到路径的横向距离（best 就是投影距离）
    }

    // 3) 沿弧长 s0 + lookahead 取点
    const double target_s = s0 + lookahead;
    for (size_t i = 0; i + 1 < n; ++i) {
        if (cum[i + 1] >= target_s) {
            const double seg = cum[i + 1] - cum[i];
            const double t = seg > 1e-12 ? (target_s - cum[i]) / seg : 0.0;
            const Vec2 a{path[i].x, path[i].y};
            const Vec2 b{path[i + 1].x, path[i + 1].y};
            return Vec2{a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t};
        }
    }
    return Vec2{path.back().x, path.back().y};
}

/// 用"前视点方向"和"更远一点的方向"夹出的夹角估计曲率（1/m）。
double estimate_curvature(const Path& path, const Vec2& from, double forward_dist) {
    const Vec2 near_point = lookahead_point(path, from, forward_dist);
    const Vec2 far_point = lookahead_point(path, from, forward_dist * 2.0);
    const double dx1 = near_point.x - from.x;
    const double dy1 = near_point.y - from.y;
    const double dx2 = far_point.x - near_point.x;
    const double dy2 = far_point.y - near_point.y;
    const double len1 = std::sqrt(dx1 * dx1 + dy1 * dy1);
    const double len2 = std::sqrt(dx2 * dx2 + dy2 * dy2);
    if (len1 < 1e-6 || len2 < 1e-6) {
        return 0.0;
    }
    const double cross = dx1 * dy2 - dy1 * dx2;
    const double dot = dx1 * dx2 + dy1 * dy2;
    const double angle = std::fabs(std::atan2(cross, dot));
    return angle / std::max(1e-6, (len1 + len2) * 0.5);
}

} // namespace

void PursuitController::set_clearance(double clearance_m) {
    clearance_ = (std::isfinite(clearance_m) && clearance_m >= 0.0) ? clearance_m : 1.0e9;
}

void PursuitController::set_lookahead_scale(double scale) {
    lookahead_scale_ = clamp(scale, 0.2, 1.0);
}

void PursuitController::reset() {
    last_command_ = VelocityCommand{};
    last_scale_ = 1.0;
    has_last_ = false;
    // 新路径 = 重新起步：先允许一次原地转向，净空按未知处理（等引擎告知）。
    rotate_pending_ = true;
    progress_s_ = -1.0;
    clearance_ = 1.0e9;
}

NavError PursuitController::compute_stanley(const Pose2& pose, const Path& path, double dt,
                                            VelocityCommand* out) {
    // 1) 找路径上离车最近的线段，投影出「最近点 + 切线方向」
    //
    //    带进度窗口：只在上一帧进度的前后一小段里找，避免弯道旁在"弯前/弯后"之间跳
    //    （纯追踪那条已经踩过这个坑，2026-12-04 实测卡死）。
    std::vector<double> cum(path.size(), 0.0);
    for (size_t i = 1; i < path.size(); ++i) {
        cum[i] = cum[i - 1] + std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
    }
    double best_dist = 1e9;
    Vec2 closest{};
    double tangent = pose.yaw;
    double s0 = -1.0;
    const double kWindowBack = 0.60;
    const double kWindowAhead = 1.50;
    auto scan = [&](bool use_window) -> bool {
        best_dist = 1e9;
        for (size_t i = 1; i < path.size(); ++i) {
            if (use_window &&
                (cum[i] < progress_s_ - kWindowBack || cum[i - 1] > progress_s_ + kWindowAhead)) {
                continue;
            }
            const Vec2 a{path[i - 1].x, path[i - 1].y};
            const Vec2 b{path[i].x, path[i].y};
            const double dx = b.x - a.x;
            const double dy = b.y - a.y;
            const double len2 = dx * dx + dy * dy;
            if (len2 < 1e-12) {
                continue;
            }
            double tt = ((pose.x - a.x) * dx + (pose.y - a.y) * dy) / len2;
            tt = clamp(tt, 0.0, 1.0);
            const Vec2 p{a.x + dx * tt, a.y + dy * tt};
            const double d = std::hypot(pose.x - p.x, pose.y - p.y);
            if (d < best_dist) {
                best_dist = d;
                closest = p;
                tangent = std::atan2(dy, dx);
                s0 = cum[i - 1] + tt * (cum[i] - cum[i - 1]);
            }
        }
        return best_dist < 1e9;
    };
    if (!(progress_s_ >= 0.0 && scan(true))) {
        scan(false); // 窗口里没有（刚换路径）：退回全局
    }
    if (s0 >= 0.0) {
        progress_s_ = s0;
    }

    // 2) 横向偏差（带符号：车在路径左侧为正）
    const double nx = -std::sin(tangent);
    const double ny = std::cos(tangent);
    const double cross_track = (pose.x - closest.x) * nx + (pose.y - closest.y) * ny;

    // 3) 航向误差
    const double heading_error = normalize_angle(tangent - pose.yaw);

    // 4) 期望速度：到点减速 + 曲率降速 + 变化率限幅
    const Vec2 goal{path.back().x, path.back().y};
    const double goal_distance = std::hypot(goal.x - pose.x, goal.y - pose.y);
    double speed = params_.max_linear;
    if (params_.approach_scaling_dist > 1e-6 && goal_distance < params_.approach_scaling_dist) {
        const double ratio = goal_distance / params_.approach_scaling_dist;
        speed =
            params_.min_approach_speed + (params_.max_linear - params_.min_approach_speed) * ratio;
    }
    const double curvature =
        estimate_curvature(path, Vec2{pose.x, pose.y}, params_.curvature_forward_dist);
    if (curvature > params_.curvature_min) {
        const double span = std::max(1e-6, params_.curvature_max - params_.curvature_min);
        const double ratio = clamp((curvature - params_.curvature_min) / span, 0.0, 1.0);
        speed *= 1.0 - ratio * (1.0 - params_.reduction_ratio_at_high_curvature);
    }
    const double last_speed = std::hypot(last_command_.vx, last_command_.vy);
    const double max_delta = params_.max_accel * dt;
    if (speed > last_speed + max_delta) {
        speed = last_speed + max_delta;
    } else if (speed < last_speed - max_delta) {
        speed = last_speed - max_delta;
    }

    // 5) Stanley 转向律（低速分母加下限，防发散）
    const double v_floor = std::max(params_.stanley_speed_floor, 1e-3);
    // 注意符号：`cross_track` 是「车在路径左侧为正」，而车在左侧时该往右修（omega 负），
    // 所以这里取负。原来漏了这个负号，横向项等于把车往线的外侧推
    // （2026-12-04 实测：车在线右下方、航向差 42°，却算出 omega≈0，车越走越偏）。
    const double cross_term = std::atan2(-params_.stanley_gain * cross_track, v_floor);
    const double omega = clamp(params_.heading_gain * heading_error + cross_term,
                               -params_.max_omega, params_.max_omega);

    VelocityCommand command{};
    command.vx = speed;
    command.vy = 0.0;
    command.omega = omega;

    // 航向差太大时先只转不走：Stanley 的横向项是给"基本对齐"用的，
    // 差 90° 还往前顶就变成一边画弧一边冲（12-02 掉头那次就是这么偏出 0.67 m）。
    if (params_.rotate_to_heading) {
        const double rotate_in = params_.rotate_to_heading_min_angle;
        const double rotate_out = params_.rotate_to_heading_min_angle * 0.8;
        if (!rotate_pending_ && std::fabs(heading_error) > rotate_in) {
            rotate_pending_ = true;
        }
        if (rotate_pending_ && std::fabs(heading_error) > rotate_out) {
            command.vx = 0.0;
            command.omega = clamp(std::copysign(params_.rotate_to_heading_omega, heading_error),
                                  -params_.max_omega, params_.max_omega);
            last_command_ = command;
            last_scale_ = 0.0;
            has_last_ = true;
            *out = command;
            return NavError::kNone;
        }
        rotate_pending_ = false;
    }
    last_command_ = command;
    last_scale_ = 1.0;
    has_last_ = true;
    *out = command;
    return NavError::kNone;
}

NavError PursuitController::compute(const Pose2& pose, const Path& path, double dt,
                                    VelocityCommand* out) {
    if (out == nullptr) {
        return NavError::kInvalidInput;
    }
    if (path.size() < 2 || !(dt > 0.0) || !std::isfinite(pose.x) || !std::isfinite(pose.y) ||
        !std::isfinite(pose.yaw)) {
        return NavError::kInvalidInput;
    }

    const Vec2 current{pose.x, pose.y};
    const Vec2 goal{path.back().x, path.back().y};
    const double goal_distance = distance(current, goal);

    // 到点：目标速度为零，但仍要过变化率限幅——不许一帧从巡航速度直接跌到 0。
    // （2026-11-03 审计 PC-3：实测 2.500 m/s 单帧阶跃，契约上限 max_accel*dt = 0.300。）
    if (goal_distance <= params_.stop_tolerance) {
        // 到位后要对朝向：只转不走（审计 PC-4——`omega` 原来恒为 0）。
        if (params_.align_heading_at_goal) {
            const double heading_error = normalize_angle(path.back().yaw - pose.yaw);
            if (std::fabs(heading_error) > params_.heading_tolerance) {
                const double max_delta = params_.max_accel * dt;
                const double linear = std::hypot(last_command_.vx, last_command_.vy);
                VelocityCommand turn{};
                if (linear > max_delta && linear > 1e-12) {
                    const double k = max_delta / linear;
                    turn.vx = last_command_.vx * (1.0 - k);
                    turn.vy = last_command_.vy * (1.0 - k);
                }
                turn.omega = clamp(heading_error * params_.heading_gain, -params_.max_omega,
                                   params_.max_omega);
                last_command_ = turn;
                last_scale_ = 0.0;
                has_last_ = true;
                *out = turn;
                return NavError::kNone;
            }
        }
        const double max_delta = params_.max_accel * dt;
        const double delta = std::hypot(last_command_.vx, last_command_.vy);
        VelocityCommand stop{};
        if (delta > max_delta && delta > 1e-12) {
            const double k = max_delta / delta;
            stop.vx = last_command_.vx * (1.0 - k);
            stop.vy = last_command_.vy * (1.0 - k);
        }
        last_command_ = stop;
        last_scale_ = 0.0;
        has_last_ = true;
        *out = stop;
        return NavError::kNone;
    }

    // Stanley 模式：显式修正航向 + 横向偏差（2026-12-02）。
    if (params_.stanley) {
        return compute_stanley(pose, path, dt, out);
    }

    // 先算曲率：它同时决定「前视缩多少」和「速度降多少」。
    const double curvature = estimate_curvature(path, current, params_.curvature_forward_dist);
    double curvature_ratio = 0.0;
    if (curvature > params_.curvature_min) {
        const double span = std::max(1e-6, params_.curvature_max - params_.curvature_min);
        curvature_ratio = clamp((curvature - params_.curvature_min) / span, 0.0, 1.0);
    }

    // 1) 前视距离：速度自适应（用上次的速度估），再夹到 [min, max]。
    //    然后按曲率缩：直道上长前视走得稳，拐角上还那么长就必然切内圈
    //    （2026-11-10 实测，半径按 0.25 的旧口径：跟踪误差最大 0.241 m，切进安全边界 0.166 m）。
    const double speed_now = std::hypot(last_command_.vx, last_command_.vy);
    double lookahead =
        clamp(speed_now * params_.lookahead_time, params_.lookahead_min, params_.lookahead_max);
    lookahead *= lookahead_scale_;
    lookahead *= 1.0 - curvature_ratio * (1.0 - params_.lookahead_corner_ratio);
    // 前视再短就变成「原地打转」了：留一个下限。
    const double kMinLookahead = 0.10;
    if (lookahead < kMinLookahead) {
        lookahead = kMinLookahead;
    }
    if (!has_last_) {
        lookahead = params_.lookahead_min * lookahead_scale_;
    }
    // 先按当前前视取一次，顺便拿到横向偏差。
    double s0 = -1.0;
    double cross = 0.0;
    Vec2 target = lookahead_point(path, current, lookahead, progress_s_, &s0, &cross);

    // 前视不许短于横向偏差的 1.6 倍（`lookahead_lateral_gain`）：否则前视点会跑到车的正侧方
    // （航向差≈90°），vx = v·cos(90°) ≈ 0，车原地打转出不来（2026-12-04 实测卡死）。
    const double lateral_floor =
        std::min(params_.lookahead_max, params_.lookahead_lateral_gain * cross);
    if (lateral_floor > lookahead) {
        lookahead = lateral_floor;
        target = lookahead_point(path, current, lookahead, progress_s_, &s0, &cross);
    }
    if (s0 >= 0.0) {
        progress_s_ = s0; // 记住走到哪儿了，下一帧只在这附近找（不许往回跳）
    }

    // 2) 期望方向
    const double dx = target.x - current.x;
    const double dy = target.y - current.y;
    const double norm = std::sqrt(dx * dx + dy * dy);
    if (norm < 1e-9) {
        return NavError::kInvalidInput;
    }

    // 3) 速度缩放：曲率降速 + 到点减速，取更保守的那个
    double scale = 1.0;
    if (curvature_ratio > 0.0) {
        scale = std::min(scale,
                         1.0 - curvature_ratio * (1.0 - params_.reduction_ratio_at_high_curvature));
    }
    // 3.5) 贴墙降速：净空越小越慢（nav2 RPP 的 cost regulated scaling）。
    //      只看曲率不够——直道但贴着墙走，同样一点误差就蹭。
    if (params_.cost_scaling_dist > 1e-6 && clearance_ < params_.cost_scaling_dist) {
        const double near_ratio =
            clamp(clearance_ / params_.cost_scaling_dist, params_.cost_scaling_min_ratio, 1.0);
        scale = std::min(scale, near_ratio);
    }
    if (goal_distance < params_.approach_scaling_dist) {
        const double ratio =
            clamp(goal_distance / std::max(1e-6, params_.approach_scaling_dist), 0.0, 1.0);
        const double approach_speed =
            std::max(params_.min_approach_speed, params_.max_linear * ratio);
        scale = std::min(scale, approach_speed / std::max(1e-6, params_.max_linear));
    }
    last_scale_ = clamp(scale, 0.0, 1.0);

    // 4) 期望速度（全向：方向即前视点方向，不转车头）
    VelocityCommand desired{};
    desired.vx = dx / norm * params_.max_linear * last_scale_;
    desired.vy = dy / norm * params_.max_linear * last_scale_;

    // 4.5) 世界系 → 车体系。`cmd_vel` 的线速度是车体系量，上面算出的是世界系方向；
    //      不转这一下，车头一歪指令就整条歪（2026-12-02 实测：隧道后 -13°~-45° 的
    //      斜段一路画圈、切内圈 0.5~1.0 m，隧道口还会蹭墙）。
    //      旋转不改变模长，所以下面第 5、6 步的限速仍然成立。
    {
        const double c = std::cos(pose.yaw);
        const double s = std::sin(pose.yaw);
        const double bx = c * desired.vx + s * desired.vy;
        const double by = -s * desired.vx + c * desired.vy;
        desired.vx = bx;
        desired.vy = by;
    }

    // 5) 变化率限幅：按**矢量差**限，不是按轴——按轴限会让斜向的加速度放大到 sqrt(2) 倍。
    {
        // 第一帧也限：从零速开始，不能一上来就给满速（物理上叫冲出去）。
        const double max_delta = params_.max_accel * dt;
        const double dvx = desired.vx - last_command_.vx;
        const double dvy = desired.vy - last_command_.vy;
        const double delta = std::hypot(dvx, dvy);
        if (delta > max_delta && delta > 1e-12) {
            const double k = max_delta / delta;
            desired.vx = last_command_.vx + dvx * k;
            desired.vy = last_command_.vy + dvy * k;
        }
    }

    // 6) 幅值限幅（变化率限幅后仍要卡一次）
    const double magnitude = std::hypot(desired.vx, desired.vy);
    if (magnitude > params_.max_linear) {
        const double k = params_.max_linear / magnitude;
        desired.vx *= k;
        desired.vy *= k;
    }

    // 6.5) 差速底盘：把横向分量折成转向。
    //
    // 差速车只有前向 + 自转两个自由度，`vy` 发出去没人接（仿真里 DiffDrive、
    // 实车上差速底盘都是这么丢的）。这里把「想横着挪」翻成「先把车头摆过去」：
    //   - 前向速度按 cos(航向差) 打折，越横越慢，正侧向时直接停住只转；
    //   - 航向差超过 90° 时 cos 为负，取 0，不许倒着冲。
    // 于是路径还是一样跟，只是靠转向而不是平移去纠偏。
    if (params_.differential_drive) {
        const double speed = std::hypot(desired.vx, desired.vy);
        // 4.5 已经转成车体系，所以这里 atan2 出来的就是"车头 → 前视点"的夹角。
        const double heading_error = std::atan2(desired.vy, desired.vx);
        // 起步先原地转向：车头离路径方向太远时只转不走（nav2 RPP 的 rotate_to_heading）。
        // 差速车一边转一边往前蹭会蹭出大弧——2026-12-02 掉头那次偏出 0.67 m。
        // 回滞：超过 45° 进"原地转"模式，转进 36° 才算转完——不然在阈值上会抖。
        const double rotate_in = params_.rotate_to_heading_min_angle;
        const double rotate_out = params_.rotate_to_heading_min_angle * 0.8;
        if (params_.rotate_to_heading && !rotate_pending_ && std::fabs(heading_error) > rotate_in) {
            rotate_pending_ = true; // 走到一半航向又歪了：重新进原地转，别硬蹭
        }
        if (params_.rotate_to_heading && rotate_pending_) {
            if (std::fabs(heading_error) > rotate_out) {
                desired.vx = 0.0;
                desired.vy = 0.0;
                desired.omega = clamp(std::copysign(params_.rotate_to_heading_omega, heading_error),
                                      -params_.max_omega, params_.max_omega);
                last_command_ = desired;
                last_scale_ = 0.0;
                has_last_ = true;
                *out = desired;
                return NavError::kNone;
            }
            rotate_pending_ = false; // 已经转进阈值，这一刻起正常跟线
        }
        const double forward = speed * std::max(0.0, std::cos(heading_error));
        desired.vx = forward;
        desired.vy = 0.0;
        desired.omega =
            clamp(heading_error * params_.heading_gain, -params_.max_omega, params_.max_omega);
    }

    last_command_ = desired;
    has_last_ = true;
    *out = desired;
    return NavError::kNone;
}

} // namespace nav
} // namespace diesel
