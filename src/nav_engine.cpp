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

#include "diesel/nav/nav_engine.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

namespace diesel {
namespace nav {

namespace {

double distance(const Vec2& a, const Vec2& b) {
    return std::hypot(a.x - b.x, a.y - b.y);
}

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

/// 世界系速度 → 车体系。`cmd_vel` 的线速度是车体系量，控制器与预演都按车体系走。
VelocityCommand to_body(const Pose2& pose, const VelocityCommand& world) {
    const double c = std::cos(pose.yaw);
    const double s = std::sin(pose.yaw);
    return VelocityCommand{c * world.vx + s * world.vy, -s * world.vx + c * world.vy, world.omega};
}

/// 一条路径是否「从一侧竖边进、再从另一侧竖边出」某条通道。
///
/// 两处共用：`find_gate`（判断要不要接管）与 `plan_once`（判断选出来的路有没有绕开洞）。
/// 判据必须要求**两侧边界都越过**，否则同侧折返、贴着洞口绕圈都会被当成穿洞
/// （2026-12-11 review P1/P2）。
struct GateCrossing {
    bool found{false};
    double entry{0.0};
    double exit{0.0};
    double dir{1.0};
};

GateCrossing find_crossing(const Path& path, const RectRegion& region) {
    GateCrossing result;
    const double x_lo = std::min(region.x0, region.x1);
    const double x_hi = std::max(region.x0, region.x1);
    const double y_lo = std::min(region.y0, region.y1);
    const double y_hi = std::max(region.y0, region.y1);
    bool inside = false;
    double direction = 0.0;
    double entry = 0.0;
    double exit = 0.0;
    for (size_t i = 0; i + 1 < path.size(); ++i) {
        const Pose2& a = path[i];
        const Pose2& b = path[i + 1];
        // 这一段必须整个落在通道 y 范围内（留 5 cm 容差），否则算「从旁边走了」。
        if (std::min(a.y, b.y) < y_lo - 0.05 || std::max(a.y, b.y) > y_hi + 0.05) {
            inside = false;
            continue;
        }
        if (!inside) {
            if (a.x < x_lo && b.x >= x_lo) {
                inside = true;
                direction = 1.0;
                entry = x_lo;
                exit = x_hi;
            } else if (a.x > x_hi && b.x <= x_hi) {
                inside = true;
                direction = -1.0;
                entry = x_hi;
                exit = x_lo;
            } else {
                continue;
            }
            // 不 continue：视线捷径后一段可能直接横跨整个区域（入边和出边落在同一段）。
        }
        const bool left_far =
            (direction > 0.0) ? (a.x <= x_hi && b.x > x_hi) : (a.x >= x_lo && b.x < x_lo);
        if (!left_far) {
            continue;
        }
        result.found = true;
        result.entry = entry;
        result.exit = exit;
        result.dir = direction;
        return result;
    }
    return result;
}

/// 起点与终点分处通道两侧（= 这个任务本来就该穿洞，绕过去就是绕远）。
bool gate_would_be_needed(const Pose2& from, const Pose2& goal, const RectRegion& region) {
    if (!region.force_open) {
        return false;
    }
    const double x_lo = std::min(region.x0, region.x1);
    const double x_hi = std::max(region.x0, region.x1);
    const double y_lo = std::min(region.y0, region.y1) - 0.05;
    const double y_hi = std::max(region.y0, region.y1) + 0.05;
    const bool from_side_ok = from.y >= y_lo && from.y <= y_hi;
    const bool goal_side_ok = goal.y >= y_lo && goal.y <= y_hi;
    if (!from_side_ok || !goal_side_ok) {
        return false;
    }
    return (from.x < x_lo && goal.x > x_hi) || (from.x > x_hi && goal.x < x_lo);
}

} // namespace

bool NavEngine::find_gate(const Pose2& pose, double* entry_x, double* exit_x, double* axis_y,
                          double* dir) const {
    if (path_.size() < 2) {
        return false;
    }
    for (const RectRegion& region : preferred_regions_) {
        if (!region.force_open) {
            continue;
        }
        // 判据：从一侧竖边进、再从另一侧竖边出（统一实现在 `find_crossing`）。
        // 原来只要「端点落在区域内」就算横穿，于是从洞口同侧进出也会触发接管
        // ——车被带过另一端（35 s 内接管 10 次，2026-12-11 review P1）。
        const GateCrossing crossing = find_crossing(path_, region);
        if (!crossing.found) {
            continue;
        }
        // 已经走过这个口（入口在车身后）就不算「前方」。
        if ((crossing.entry - pose.x) * crossing.dir < -0.10) {
            continue;
        }
        *entry_x = crossing.entry;
        *exit_x = crossing.exit;
        *axis_y = 0.5 * (std::min(region.y0, region.y1) + std::max(region.y0, region.y1));
        *dir = crossing.dir;
        return true;
    }
    return false;
}

bool NavEngine::gate_control(const CostmapView& map, const Pose2& pose, double dt,
                             VelocityCommand* out) {
    (void)map; // 净空与预演都读 safe_（区域表已放开的那张图）。
    if (!options_.gate_align || gate_abandoned_) {
        gate_active_ = false;
        return false;
    }
    const Vec2 here{pose.x, pose.y};

    if (gate_active_) {
        gate_timer_s_ += dt;
        const double along = (pose.x - gate_entry_x_) * gate_dir_;
        const double span = (gate_exit_x_ - gate_entry_x_) * gate_dir_;
        // 交回普通控制的条件：车已经过出口 `gate_exit_dist` 米（不是刚过线 5 cm）。
        // 2026-12-10 实测：刚过线就交回，车会在出口侧墙角把方壳蹭上去（8 个任务卡 8 s）——
        // 出口外 0.6 m 才是真正能转弯的地方。留 5 cm 余量，避免在目标点上「永远差一点」。
        const bool timed_out = gate_timer_s_ > options_.gate_timeout_s;
        if (along > span + options_.gate_exit_dist - 0.05 || timed_out) {
            // 整车过线（或超时）：交回普通控制，并把停滞基准重设到当前位置。
            if (timed_out) {
                ++gate_timeouts_;
                // 同一个洞反复重试没有意义：本任务放弃接管，让普通控制换路或失败。
                gate_abandoned_ = true;
            }
            gate_active_ = false;
            controller_.reset(); // 接管期间控制器没跑，进度与限幅都要重新起步
            best_goal_distance_ = distance(here, Vec2{goal_.pose.x, goal_.pose.y});
            stall_timer_s_ = 0.0;
            has_baseline_ = true;
            return false;
        }
        // GateAlign 输出世界系；转车体系后再做三轴方壳预演。
        VelocityCommand cmd = to_body(pose, gate_.Update(pose, local_clearance(safe_, here)));
        double factor = arc_free_factor_full(safe_, pose, cmd);
        VelocityCommand chosen = cmd;
        if (factor <= 0.0) {
            // 退一步：先只横移（不前进）离开墙角，再不行只转向。
            // 2026-12-10：只算前向时，接管想先横移 26 cm 对轴线会被预演否定，
            // 车卡在洞口前 0.88 m 反复超时（127 个任务）。
            VelocityCommand lateral = cmd;
            lateral.vx = 0.0;
            const double lateral_factor = arc_free_factor_full(safe_, pose, lateral);
            if (lateral_factor > 0.0) {
                chosen = lateral;
                factor = lateral_factor;
            } else {
                VelocityCommand turn = cmd;
                turn.vx = 0.0;
                turn.vy = 0.0;
                const double turn_factor = arc_free_factor_full(safe_, pose, turn);
                if (turn_factor > 0.0) {
                    chosen = turn;
                    factor = turn_factor;
                }
            }
        }
        last_arc_factor_ = factor;
        if (factor <= 0.0) {
            *out = VelocityCommand{};
            last_error_ = NavError::kNone;
            return true;
        }
        chosen.vx *= factor;
        chosen.vy *= factor;
        *out = chosen;
        last_error_ = NavError::kNone;
        return true;
    }

    // 已经在洞里：交给普通控制，别在洞里转身。
    for (const RectRegion& region : preferred_regions_) {
        if (region.force_open && region.contains(here)) {
            return false;
        }
    }

    double entry_x = 0.0;
    double exit_x = 0.0;
    double axis_y = 0.0;
    double dir = 0.0;
    if (!find_gate(pose, &entry_x, &exit_x, &axis_y, &dir)) {
        return false;
    }
    gate_detected_ = true;
    // 必须还在洞口外侧、且至少留 10 cm 给对准段；已经压到线上就交给普通控制。
    if ((entry_x - pose.x) * dir < 0.10) {
        return false;
    }
    const double line_x = entry_x - dir * options_.gate_approach_dist;
    if (std::fabs(line_x - pose.x) > options_.gate_trigger_dist) {
        return false;
    }
    if (std::fabs(pose.y - axis_y) > options_.gate_max_lateral) {
        return false;
    }

    gate_params_ = GateAlignParams{};
    gate_params_.line_x = line_x;
    gate_params_.axis_y = axis_y;
    gate_params_.goal_x = exit_x + dir * options_.gate_exit_dist;
    // 车壳是正方形：朝 0 和朝 π 的占用完全一样，不需要为了「反向」原地转 180°。
    // 取离当前航向更近的那个，少一次窄道里的原地转身（2026-12-10：反向任务在洞口
    // 转 180° 时方壳角扫到墙，一个任务磨了 8 s）。
    const double yaw_to_zero = std::fabs(normalize_angle(pose.yaw));
    gate_params_.axis_yaw =
        (yaw_to_zero <= 0.5 * 3.14159265358979323846) ? 0.0 : 3.14159265358979323846;
    gate_.set_params(gate_params_);
    gate_.Reset();
    gate_active_ = true;
    ++gate_starts_;
    gate_timer_s_ = 0.0;
    gate_entry_x_ = entry_x;
    gate_exit_x_ = exit_x;
    gate_axis_y_ = axis_y;
    gate_dir_ = dir;

    VelocityCommand cmd = to_body(pose, gate_.Update(pose, local_clearance(safe_, here)));
    const double factor = arc_free_factor_full(safe_, pose, cmd);
    last_arc_factor_ = factor;
    if (factor <= 0.0) {
        *out = VelocityCommand{};
        last_error_ = NavError::kNone;
        return true;
    }
    cmd.vx *= factor;
    cmd.vy *= factor;
    *out = cmd;
    last_error_ = NavError::kNone;
    return true;
}

bool NavEngine::align_before_narrow(const Pose2& pose, VelocityCommand* out) {
    // 只对差速底盘做：全向车不需要这个动作。
    if (!controller_.params().differential_drive || preferred_regions_.empty() ||
        path_.size() < 2) {
        return false;
    }
    const Vec2 here{pose.x, pose.y};
    // 车已经在隧道里了：交给控制器，别再让它转身（否则会在洞里打转）。
    for (const RectRegion& region : preferred_regions_) {
        if (region.contains(here)) {
            return false;
        }
    }
    // 路径上第一个落在隧道区域里的点 = 入口
    const Pose2* entry = nullptr;
    for (const Pose2& point : path_) {
        for (const RectRegion& region : preferred_regions_) {
            if (region.contains(Vec2{point.x, point.y})) {
                entry = &point;
                break;
            }
        }
        if (entry != nullptr) {
            break;
        }
    }
    if (entry == nullptr) {
        return false; // 这条路径不进隧道
    }
    const double distance = std::hypot(entry->x - here.x, entry->y - here.y);
    if (distance > 3.5 || distance < 0.5) {
        return false; // 还远；或太近、没有转身的余地
    }
    // 通道走向：入口后面那个路径点的方向（比拿车的位置猜符号稳）
    const Pose2* next = nullptr;
    for (size_t i = 0; i + 1 < path_.size(); ++i) {
        if (&path_[i] == entry) {
            next = &path_[i + 1];
            break;
        }
    }
    if (next == nullptr) {
        return false;
    }
    double axis_x = next->x - entry->x;
    double axis_y = next->y - entry->y;
    const double axis_len = std::hypot(axis_x, axis_y);
    if (axis_len < 1e-6) {
        return false;
    }
    axis_x /= axis_len;
    axis_y /= axis_len;
    const double target_yaw = std::atan2(axis_y, axis_x);
    const double error = normalize_angle(target_yaw - pose.yaw);
    constexpr double kEnterRad = 12.0 * 3.14159265358979323846 / 180.0;
    constexpr double kExitRad = 5.0 * 3.14159265358979323846 / 180.0;
    if (std::fabs(error) < kEnterRad) {
        return false; // 误差不大（含已对正的情况），正常跟就行，别抖
    }
    const double gain = controller_.params().heading_gain;
    const double limit = controller_.params().max_omega;
    *out = VelocityCommand{0.0, 0.0, std::max(-limit, std::min(limit, error * gain))};
    last_error_ = NavError::kNone;
    (void)kExitRad;
    return true;
}

void NavEngine::build_safe_map(const CostmapView& map, double inflate_radius) {
    std::string error;
    // 每次都从原图重建：动态障碍会变，缓存一份旧的比不做更危险。
    // 原点也要比：宽高和分辨率不变、原点挪了 0.5 m 时，派生图若不重建，
    // world→grid 的换算就整体错位（2026-12-13 review P0 实测重叠 26 帧）。
    const Vec2 safe_origin = safe_.origin();
    const Vec2 map_origin = map.origin();
    if (safe_.width() != map.width() || safe_.height() != map.height() ||
        safe_.resolution() != map.resolution() || std::fabs(safe_origin.x - map_origin.x) > 1e-9 ||
        std::fabs(safe_origin.y - map_origin.y) > 1e-9) {
        if (!safe_.init(map.width(), map.height(), map.resolution(), map_origin, &error)) {
            return;
        }
    }
    // 清成未知，再用静态层把非未知格刷进来（set_static_layer 内部会 reset）。
    safe_.set_static_layer(map, &error);
    const double radius = std::max(0.0, inflate_radius);
    if (radius > 0.0) {
        // 内切半径 = 车体半径：这个距离内一律致死，规划自然走中间。
        // 外半径 = radius * span：越大，规划器越愿意离墙远一点（见 Options::inflation_span）。
        const double span = std::max(1.0, options_.inflation_span);
        safe_.inflate(radius, radius * span, 3.0);
    }
    // 隧道这类「窄但确实能过」的通道：膨胀会把口子糊死，所以膨胀之后要刷回来。
    apply_preferred_regions(safe_, map, preferred_regions_);
}

void NavEngine::clear_disc(Costmap& map, const CostmapView& source, const Vec2& center,
                           double radius) {
    int cx = 0;
    int cy = 0;
    if (!map.world_to_grid(center, &cx, &cy)) {
        return;
    }
    const int span = static_cast<int>(std::ceil(radius / map.resolution()));
    for (int dy = -span; dy <= span; ++dy) {
        for (int dx = -span; dx <= span; ++dx) {
            // 原图上就是墙/未知，一律不动：清圈只负责"撤销膨胀"，不负责拆墙。
            const uint8_t original = source.cost_at(cx + dx, cy + dy);
            if (original == kCostLethal || original == kCostUnknown) {
                continue;
            }
            map.force_cost(cx + dx, cy + dy, kCostFree);
        }
    }
}

Vec2 NavEngine::escape_direction(const CostmapView& map, const Vec2& point) const {
    int cx = 0;
    int cy = 0;
    if (!map.world_to_grid(point, &cx, &cy)) {
        return Vec2{0.0, 0.0};
    }
    const int span = static_cast<int>(std::ceil(options_.robot_radius * 2.0 / map.resolution()));
    double best = std::numeric_limits<double>::max();
    Vec2 away{0.0, 0.0};
    for (int dy = -span; dy <= span; ++dy) {
        for (int dx = -span; dx <= span; ++dx) {
            if (map.cost_at(cx + dx, cy + dy) != kCostLethal) {
                continue;
            }
            Vec2 lethal{};
            if (!map.grid_to_world(cx + dx, cy + dy, &lethal)) {
                continue;
            }
            const double d = std::hypot(point.x - lethal.x, point.y - lethal.y);
            if (d < best) {
                best = d;
                const double inv = d > 1e-6 ? 1.0 / d : 0.0;
                away = Vec2{(point.x - lethal.x) * inv, (point.y - lethal.y) * inv};
            }
        }
    }
    return away;
}

double NavEngine::local_clearance(const CostmapView& map, const Vec2& point) const {
    int cx = 0;
    int cy = 0;
    if (!map.world_to_grid(point, &cx, &cy)) {
        return 0.0;
    }
    const int span = static_cast<int>(std::ceil(options_.robot_radius * 2.0 / map.resolution()));
    double best = std::numeric_limits<double>::max();
    for (int dy = -span; dy <= span; ++dy) {
        for (int dx = -span; dx <= span; ++dx) {
            const uint8_t cost = map.cost_at(cx + dx, cy + dy);
            // 致死/未知/保留值都算障碍：未知区不能走，净空也不该把它当空气。
            if (cost != kCostLethal && cost != kCostUnknown && cost != kCostReserved) {
                continue;
            }
            Vec2 lethal{};
            if (!map.grid_to_world(cx + dx, cy + dy, &lethal)) {
                continue;
            }
            best = std::min(best, std::hypot(point.x - lethal.x, point.y - lethal.y));
        }
    }
    return best == std::numeric_limits<double>::max() ? options_.robot_radius * 2.0 : best;
}

bool NavEngine::footprint_blocked(const CostmapView& map, const Pose2& pose) const {
    return footprint_blocked(map, pose, active_footprint_margin_);
}

bool NavEngine::footprint_blocked(const CostmapView& map, const Pose2& pose, double margin) const {
    // 精确判定：把方壳看成一个旋转矩形，扫它 AABB 里的每个格子，做"格心是否在矩形内"。
    //
    // 为什么不用几点采样：墙的**角**可以从采样点之间捅进方壳内部而一个点都不碰
    // （四角 + 四边中点之间有 0.32 m 的空档，最多能捅进 0.16 m）。2026-12-02 反方向
    // 实跑就是这样——引擎说能走、驱动说被挡，车一路挤进死角。
    const double half = std::max(0.0, options_.footprint_half_width + margin);
    const double c = std::cos(pose.yaw);
    const double s = std::sin(pose.yaw);
    const double reach = half * (std::fabs(c) + std::fabs(s)); // AABB 半边长

    int ix0 = 0;
    int iy0 = 0;
    int ix1 = 0;
    int iy1 = 0;
    if (!map.world_to_grid(Vec2{pose.x - reach, pose.y - reach}, &ix0, &iy0) ||
        !map.world_to_grid(Vec2{pose.x + reach, pose.y + reach}, &ix1, &iy1)) {
        return true; // 车身压到图外，当墙
    }
    ix0 = std::max(0, ix0);
    iy0 = std::max(0, iy0);
    ix1 = std::min(map.width() - 1, ix1);
    iy1 = std::min(map.height() - 1, iy1);

    for (int iy = iy0; iy <= iy1; ++iy) {
        for (int ix = ix0; ix <= ix1; ++ix) {
            const uint8_t cost = map.cost_at(ix, iy);
            // 致死、**未知**、保留值都算挡住车壳。原来只判致死：
            // 外部路径穿过未知区时车体会直接压进去（2026-12-13 review P1 实测重叠 7 帧）。
            if (cost != kCostLethal && cost != kCostUnknown && cost != kCostReserved) {
                continue;
            }
            // 格心（含半格容差）到车体系，再看在不在方壳里。
            Vec2 center{};
            if (!map.grid_to_world(ix, iy, &center)) {
                continue;
            }
            const double dx = center.x - pose.x;
            const double dy = center.y - pose.y;
            const double lx = c * dx + s * dy;
            const double ly = -s * dx + c * dy;
            // 只判格心（和 nav2 的 footprint costmap 同口径）。
            // 原来这里额外加了 res*0.5：等于把方壳每边放大 1.25 cm、对角多 1.8 cm，
            // 在净空 0.438 m 的地方（方壳对角 0.419）就误判成压墙，车被冻住。
            if (std::fabs(lx) <= half && std::fabs(ly) <= half) {
                return true;
            }
        }
    }
    return false;
}

double NavEngine::arc_free_factor(const CostmapView& map, const Pose2& pose,
                                  const VelocityCommand& cmd) const {
    const double horizon = options_.collision_horizon_s;
    if (!(horizon > 0.0)) {
        return 1.0;
    }
    const double step = std::max(0.02, options_.collision_step_s);
    const int steps = std::max(1, static_cast<int>(std::ceil(horizon / step)));
    Pose2 p = pose;
    for (int i = 1; i <= steps; ++i) {
        // 只按前向推演：这是开环预测，横向分量在弯道上会把「本来会拐过去的角」误判成撞墙。
        // 2026-12-10 实测：把 vy 也算进来后，300 组到达率 77% → 68.7%、撞墙帧 898 → 8——
        // 车提前停死，不是变安全。等预演能沿路径走之后再考虑横向分量。
        p.yaw = normalize_angle(p.yaw + cmd.omega * step);
        p.x += cmd.vx * std::cos(p.yaw) * step;
        p.y += cmd.vx * std::sin(p.yaw) * step;
        if (footprint_blocked(map, p)) {
            const double free_ratio = static_cast<double>(i - 1) / static_cast<double>(steps);
            // 只判"第一步就撞"：那种情况这一帧就该停，交给恢复行为。
            // （原来还乘了 |vx|，速度一低就恒判死——车只要慢下来就再也走不动。）
            if (free_ratio <= 0.0) {
                return 0.0;
            }
            return free_ratio;
        }
    }
    return 1.0;
}

double NavEngine::arc_free_factor_full(const CostmapView& map, const Pose2& pose,
                                       const VelocityCommand& cmd) const {
    const double horizon = options_.collision_horizon_s;
    if (!(horizon > 0.0)) {
        return 1.0;
    }
    const double step = std::max(0.02, options_.collision_step_s);
    const int steps = std::max(1, static_cast<int>(std::ceil(horizon / step)));
    Pose2 p = pose;
    for (int i = 1; i <= steps; ++i) {
        p.yaw = normalize_angle(p.yaw + cmd.omega * step);
        const double c = std::cos(p.yaw);
        const double s = std::sin(p.yaw);
        p.x += (cmd.vx * c - cmd.vy * s) * step;
        p.y += (cmd.vx * s + cmd.vy * c) * step;
        if (footprint_blocked(map, p)) {
            const double free_ratio = static_cast<double>(i - 1) / static_cast<double>(steps);
            return free_ratio > 0.0 ? free_ratio : 0.0;
        }
    }
    return 1.0;
}

double NavEngine::swept_free_fraction(const CostmapView& map, const Pose2& pose, double dt,
                                      const VelocityCommand& cmd, double margin) const {
    if (!(options_.footprint_half_width > 0.0) || !(dt > 0.0)) {
        return 1.0;
    }
    const double speed = std::hypot(cmd.vx, cmd.vy);
    // 旋转也得算：方壳转 1°，角点扫过 0.42 × sin(1°) ≈ 7 mm，在 7 mm 的余量里够蹭上。
    const double swing = std::fabs(cmd.omega) * dt * options_.footprint_half_width * 1.41421356237;
    const double travel = std::max(speed * dt, swing);
    if (!(travel > 0.0)) {
        return 1.0;
    }
    // 1 cm 一步：蹭墙窗口只有 2–3 cm 宽（1 帧），步长再大就会从两次采样之间穿过去——
    // 这正是 `arc_free_factor`（0.1 s ≈ 15 cm 一步）漏掉的那一类。
    const int samples = std::max(2, static_cast<int>(std::ceil(travel / 0.01)));
    const double h = dt / static_cast<double>(samples);
    Pose2 p = pose;
    for (int i = 1; i <= samples; ++i) {
        p.yaw = normalize_angle(p.yaw + cmd.omega * h);
        const double c = std::cos(p.yaw);
        const double s = std::sin(p.yaw);
        p.x += (cmd.vx * c - cmd.vy * s) * h;
        p.y += (cmd.vx * s + cmd.vy * c) * h;
        // 余量由调用方给：安全阀按 `safety_margin`（"别蹭"），脱困判断按 0（"别撞"）。
        if (footprint_blocked(map, p, margin)) {
            return static_cast<double>(i - 1) / static_cast<double>(samples);
        }
    }
    return 1.0;
}

void NavEngine::safety_clamp(const CostmapView& map, const Pose2& pose, double dt,
                             VelocityCommand* cmd) {
    if (!options_.safety_filter || cmd == nullptr) {
        return;
    }
    if (cmd->vx == 0.0 && cmd->vy == 0.0 && cmd->omega == 0.0) {
        return;
    }
    // 本帧要求的余量：取 `safety_margin`，但**不高于当前位姿已经保持不住的那一档**。
    // 车被跟踪误差带进 3 cm 里之后，如果还按 3 cm 判，任何动作都算"更近"，车会原地罚站
    // （2026-12-10 单测 `gap: reaches through the gap` 就是这么挂的）；按它现在能保持的余量
    // 判，就只剩"别再靠近"这一条，沿墙平动照样放行。
    double margin = options_.safety_margin;
    while (margin > 0.0 && footprint_blocked(map, pose, margin)) {
        margin = std::max(0.0, margin - 0.01);
    }
    // 扫的窗口 = 本拍 dt + 调用方给的余量（看门狗保证指令最迟活到那个时刻，见 Options 注释）。
    const double sweep_dt = dt + std::max(0.0, options_.safety_window_extra_s);
    const double f = swept_free_fraction(map, pose, sweep_dt, *cmd, margin);
    if (f >= 1.0) {
        return;
    }
    // 已经压上了（当前位姿本身就不合法）：这一帧怎么削都还在墙里，削成零只会把车锁死，
    // 交给后面的脱困/重规划处理。
    if (footprint_blocked(map, pose, 0.0)) {
        return;
    }
    ++safety_clamps_;
    if (f > 0.0) {
        cmd->vx *= f;
        cmd->vy *= f;
        cmd->omega *= f;
        return;
    }
    // 一动就压上：原方向已经贴死了。**不要直接置零**——置零会让车在角上罚站到停滞重规划，
    // 反复冻结（2026-12-10 单测 `gap: reaches through the gap` 就是这么挂的）。
    // 正确做法是**拆分量**：沿墙那个分量本来就是能走的，只砍会压墙的那个。
    // 例：车贴着竖墙要「右+下」，`vy` 砍掉后沿墙右行，过了墙角再往下，全程不碰墙。
    const VelocityCommand candidates[] = {
        VelocityCommand{cmd->vx, 0.0, cmd->omega},
        VelocityCommand{0.0, cmd->vy, cmd->omega},
        VelocityCommand{cmd->vx, cmd->vy, 0.0},
        VelocityCommand{cmd->vx * 0.5, 0.0, cmd->omega},
        VelocityCommand{0.0, cmd->vy * 0.5, cmd->omega},
        VelocityCommand{cmd->vx * 0.5, cmd->vy * 0.5, cmd->omega},
        VelocityCommand{0.0, 0.0, cmd->omega},
    };
    double best_f = 0.0;
    VelocityCommand best{};
    for (const VelocityCommand& candidate : candidates) {
        if (candidate.vx == 0.0 && candidate.vy == 0.0 && candidate.omega == 0.0) {
            continue;
        }
        const double cf = swept_free_fraction(map, pose, sweep_dt, candidate, margin);
        if (cf > best_f) {
            best_f = cf;
            best = candidate;
        }
        if (best_f >= 1.0) {
            break;
        }
    }
    if (best_f > 0.0) {
        best.vx *= best_f;
        best.vy *= best_f;
        best.omega *= best_f;
        *cmd = best;
        return;
    }
    *cmd = VelocityCommand{};
}

bool NavEngine::segment_clear(const CostmapView& map, const Vec2& a, const Vec2& b) const {
    const double length = std::hypot(b.x - a.x, b.y - a.y);
    const double step = std::max(0.01, map.resolution() * 0.5);
    const int samples = std::max(1, static_cast<int>(std::ceil(length / step)));
    for (int i = 0; i <= samples; ++i) {
        const double t = static_cast<double>(i) / samples;
        const double x = a.x + (b.x - a.x) * t;
        const double y = a.y + (b.y - a.y) * t;
        int ix = 0;
        int iy = 0;
        if (!map.world_to_grid(Vec2{x, y}, &ix, &iy)) {
            return false;
        }
        const uint8_t cost = map.cost_at(ix, iy);
        if (cost == kCostLethal || cost == kCostUnknown || cost == kCostReserved) {
            return false;
        }
    }
    return true;
}

NavEngine::NavEngine(const AstarParams& planner_params, const PursuitParams& controller_params)
    : planner_(planner_params), controller_(controller_params), planner_params_(planner_params),
      controller_params_(controller_params) {
}

void NavEngine::reset() {
    // 用构造时给的那份参数重建，不能退回编译期默认值（否则 reset 会悄悄改行为）。
    planner_ = AstarPlanner{planner_params_};
    controller_ = PursuitController{controller_params_};
    controller_.reset();
    goal_ = NavGoal{};
    path_.clear();
    status_ = NavStatus::kIdle;
    last_error_ = NavError::kNone;
    last_out_ = VelocityCommand{};
    replans_ = 0;
    best_goal_distance_ = 0.0;
    stall_timer_s_ = 0.0;
    has_baseline_ = false;
    gate_active_ = false;
    gate_timer_s_ = 0.0;
    gate_.Reset();
    gate_params_ = GateAlignParams{};
    gate_detected_ = false;
    gate_starts_ = 0;
    gate_timeouts_ = 0;
    gate_abandoned_ = false;
    active_footprint_margin_ = options_.footprint_margin;
    safety_clamps_ = 0;
    margin_downgrades_ = 0;
    gate_oblique_retries_ = 0;
    safe_version_ = 0;
    safe_invalid_ = true;
}

void NavEngine::set_external_path(const Path& path) {
    if (path.size() < 2) {
        last_error_ = NavError::kNoPath;
        status_ = NavStatus::kFailed;
        return;
    }
    path_ = path;
    external_mode_ = true;
    // 外部路径换了，旧隧道的接管状态也跟着作废。
    gate_active_ = false;
    gate_timer_s_ = 0.0;
    gate_.Reset();
    gate_detected_ = false;
    gate_starts_ = 0;
    gate_timeouts_ = 0;
    gate_abandoned_ = false;
    goal_.pose = path.back();
    goal_.require_heading = false;
    goal_.xy_tolerance = 0.20;
    controller_.reset();
    status_ = NavStatus::kFollowing;
    last_error_ = NavError::kNone;
    last_out_ = VelocityCommand{};
    replans_ = 0;
    stall_timer_s_ = 0.0;
    const Pose2 start = path.front();
    best_goal_distance_ = std::hypot(goal_.pose.x - start.x, goal_.pose.y - start.y);
    has_baseline_ = true;
}

NavError NavEngine::set_goal(const CostmapView& map, const NavGoal& goal, const Pose2& pose) {
    goal_ = goal;
    external_mode_ = false; // 走回自己规划的模式
    gate_active_ = false;   // 换目标时旧隧道的接管必须作废
    gate_timer_s_ = 0.0;
    gate_.Reset();
    gate_detected_ = false;
    gate_starts_ = 0;
    gate_timeouts_ = 0;
    gate_abandoned_ = false;
    replans_ = 0;
    stall_timer_s_ = 0.0;
    has_baseline_ = false;
    status_ = NavStatus::kPlanning;

    // 控制器的停车容差必须比目标容差小：控制器在 stop_tolerance 处就收油，
    // 若它 ≥ goal.xy_tolerance，车会停在"几乎到"的位置，引擎永远判不到达，
    // 于是停滞→重规划→耗尽（2026-11-07 用 0.08 m 目标容差实测复现）。
    PursuitParams pursuit = controller_params_;
    if (pursuit.stop_tolerance >= goal.xy_tolerance) {
        pursuit.stop_tolerance = goal.xy_tolerance * 0.8;
        controller_ = PursuitController{pursuit};
    }

    path_.clear();
    const NavError error = plan_once(map, pose, goal.pose, &path_);
    last_error_ = error;
    if (error != NavError::kNone) {
        path_.clear();
        status_ = NavStatus::kFailed;
        return error;
    }
    // 让控制器从零速重新起步：换目标时保留上一段的速度没有意义。
    controller_.reset();
    last_out_ = VelocityCommand{};
    status_ = NavStatus::kFollowing;
    best_goal_distance_ = distance(Vec2{pose.x, pose.y}, Vec2{goal.pose.x, goal.pose.y});
    has_baseline_ = true;
    return NavError::kNone;
}

NavError NavEngine::plan_once(const CostmapView& map, const Pose2& pose, const Pose2& goal,
                              Path* out) {
    // 目标本身落在墙里/未知区里，是**非法目标**，必须拒；只有在原图上本来就自由、
    // 只是被自己的膨胀层盖住的，才清一圈放行。
    int gx = 0;
    int gy = 0;
    if (!map.world_to_grid(Vec2{goal.x, goal.y}, &gx, &gy)) {
        return NavError::kStartOutsideMap;
    }
    const uint8_t goal_cost = map.cost_at(gx, gy);
    if (goal_cost == kCostLethal || goal_cost == kCostUnknown) {
        return NavError::kGoalInLethal;
    }

    // 方壳校验开着时，规划图**不再按圆盘预膨胀**：方壳就是碰撞判据，
    // 再叠一层 0.32 等于把 0.82 m 的隧道算成要 0.62 m 净空，直接被判死
    // （2026-12-07 实测：左上→右下从 12.6 m 绕成 19.0 m）。
    const bool use_footprint = options_.footprint_half_width > 0.0;
    const double plan_inflate = use_footprint ? 0.0 : options_.robot_radius;

    build_safe_map(map, plan_inflate);
    safe_version_ = map.content_version();
    safe_invalid_ = false;
    clear_disc(safe_, map, Vec2{goal.x, goal.y}, options_.robot_radius * 1.2);
    // 规划与执行用同一把尺子：方壳半宽 + 当前生效的余量。
    // 两段式：先按较大的 `footprint_margin_strict` 找路（离凸角远一点），
    // 找不到再退回 `footprint_margin`（窄路才过得去）；执行/预演跟着用同一档。
    const double base_margin = std::max(0.0, options_.footprint_margin);
    const double strict_margin = options_.footprint_margin_strict;
    PlanningOptions options;
    // `astar.max_expansions`（配置/参数）要真的生效：`PlanningOptions` 自带默认 120000，
    // 不灌进去的话配置无论写多少都走默认值（2026-12-18 独立审计：200000 的配置一直是死的）。
    options.max_expansions = planner_params_.max_expansions;
    planner_.set_footprint_yaw(pose.yaw);
    auto attempt = [&](double margin, Path* path) {
        planner_.set_footprint_half_width(use_footprint ? options_.footprint_half_width + margin
                                                        : 0.0);
        path->clear();
        return planner_.plan(safe_, pose, goal, options, path);
    };
    auto path_length = [](const Path& path) {
        double total = 0.0;
        for (size_t i = 1; i < path.size(); ++i) {
            total += std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
        }
        return total;
    };
    // 斜航向兜底：整条路径按「起始航向」判方壳时，斜着起步会把 1 m 长、0.74 m 宽的洞直接排除，
    // 于是绕行（2026-12-11 review P1：45° 起步 0/3 穿洞，同一起终点 0° 起步可直穿）。
    // 修法：**本来就该穿洞、但选出来的路没穿**（或者压根没规划出路径）时，再按「边方向」规划一次；
    // 那条路的方壳按行进方向判，窄区接管会在洞口前把车摆正，所以能执行。
    auto finish = [&](NavError err, Path* path) {
        // 只在「隧道是这条任务的必经之路」时才多算一次。
        if (!options_.gate_align || !use_footprint) {
            return err;
        }
        bool needed = false;
        for (const RectRegion& region : preferred_regions_) {
            needed = needed || gate_would_be_needed(pose, goal, region);
        }
        if (!needed) {
            return err;
        }
        if (err == NavError::kNone) {
            for (const RectRegion& region : preferred_regions_) {
                if (find_crossing(*path, region).found) {
                    return err; // 已经穿洞了，不用重算
                }
            }
        }
        planner_.set_footprint_auto_yaw(true);
        Path rotated;
        const NavError rotated_err = attempt(active_footprint_margin_, &rotated);
        planner_.set_footprint_yaw(pose.yaw);
        if (rotated_err == NavError::kNone && rotated.size() >= 2) {
            bool crosses = false;
            for (const RectRegion& region : preferred_regions_) {
                crosses = crosses || find_crossing(rotated, region).found;
            }
            // 原来有路时，只有**不比绕行更长**才换：否则会把一条短的绕行换成更长的洞内路线
            // （1000 组实测平均耗时 4.74 → 4.92 s）。原来没路（kNoPath）时没得比，直接用。
            const bool shorter =
                err != NavError::kNone || path_length(rotated) <= path_length(*path);
            if (crosses && shorter) {
                ++gate_oblique_retries_;
                *path = rotated;
                return NavError::kNone;
            }
        }
        return err;
    };
    if (use_footprint && strict_margin > base_margin) {
        Path wide;
        if (attempt(strict_margin, &wide) == NavError::kNone) {
            // 宽档能找到路，**不代表它就是该走的那条**：兜底条件原来写的是「规划失败」，
            // 于是宽档只要绕得出去（哪怕是绕全场）就永不退让。2026-12-10 仿真实测：
            // 同一条 0.74 m 的洞，起点差 2 cm，宽档就从「10 点直穿」变成「85 点绕行」，
            // 绕行途中沿墙磨 14 s、err=5 失败。
            // 现在两档都算，窄档**明显更短**就选窄档；差得不多仍选宽档（多留 2 cm 给跟踪误差）。
            //
            // 只在这条宽档**绕出天际**时才多算一次：A* 带方壳边校验在这张图上一次 0.3–0.8 s
            // （2026-12-10 实测），无条件算两遍等于把这笔开销翻倍（1000 组压测墙钟
            // 0.45 → 0.67 s/任务，而这一批任务里降档一次都没触发）。
            // 门槛取「比直线还长 50% 且至少多 0.5 m」：普通绕墙 1.1–1.3 倍不进来，真绕远才进来。
            const double straight = std::hypot(goal.x - pose.x, goal.y - pose.y);
            const double wide_len = path_length(wide);
            if (wide_len > straight * 1.5 + options_.margin_prefer_gain) {
                Path narrow;
                if (attempt(base_margin, &narrow) == NavError::kNone &&
                    path_length(narrow) + options_.margin_prefer_gain < wide_len) {
                    ++margin_downgrades_;
                    active_footprint_margin_ = base_margin;
                    *out = narrow;
                    return finish(NavError::kNone, out);
                }
            }
            active_footprint_margin_ = strict_margin;
            *out = wide;
            return finish(NavError::kNone, out);
        }
    }
    active_footprint_margin_ = base_margin;
    NavError error = attempt(base_margin, out);
    if (error == NavError::kNone) {
        return finish(error, out);
    }
    // 兜底：车贴着墙时，它自己那一格也被算成障碍，规划器于是"原地无法出发"。
    // 清掉车周围一圈再试一次——车真的在那儿，它必须能开出来。
    build_safe_map(map, plan_inflate);
    safe_version_ = map.content_version();
    safe_invalid_ = false;
    clear_disc(safe_, map, Vec2{pose.x, pose.y}, options_.robot_radius * 1.3);
    clear_disc(safe_, map, Vec2{goal.x, goal.y}, options_.robot_radius * 1.2);
    error = attempt(base_margin, out);
    return finish(error, out);
}

NavError NavEngine::replan(const CostmapView& map, const Pose2& pose) {
    if (replans_ >= options_.max_replans) {
        status_ = NavStatus::kFailed;
        last_error_ = NavError::kRecoveryExhausted;
        return last_error_;
    }
    ++replans_;
    status_ = NavStatus::kRecovering;

    Path fresh;
    const NavError error = plan_once(map, pose, goal_.pose, &fresh);
    last_error_ = error;
    if (error != NavError::kNone) {
        status_ = NavStatus::kFailed;
        return error;
    }
    path_ = fresh;
    // 换路径时控制器要重新起步：旧指令是针对旧路径的。
    controller_.reset();
    status_ = NavStatus::kFollowing;
    stall_timer_s_ = 0.0;
    best_goal_distance_ = distance(Vec2{pose.x, pose.y}, Vec2{goal_.pose.x, goal_.pose.y});
    has_baseline_ = true;
    return NavError::kNone;
}

double NavEngine::distance_to_path(const Pose2& pose) const {
    if (path_.size() < 2) {
        return 0.0;
    }
    double best = std::numeric_limits<double>::max();
    for (size_t i = 0; i + 1 < path_.size(); ++i) {
        const double ax = path_[i].x;
        const double ay = path_[i].y;
        const double bx = path_[i + 1].x;
        const double by = path_[i + 1].y;
        const double dx = bx - ax;
        const double dy = by - ay;
        const double len2 = dx * dx + dy * dy;
        double t = 0.0;
        if (len2 > 1e-18) {
            t = ((pose.x - ax) * dx + (pose.y - ay) * dy) / len2;
            t = std::max(0.0, std::min(1.0, t));
        }
        const double qx = ax + dx * t;
        const double qy = ay + dy * t;
        best = std::min(best, std::hypot(pose.x - qx, pose.y - qy));
    }
    return best;
}

bool NavEngine::reached(const Pose2& pose) const {
    const double d = distance(Vec2{pose.x, pose.y}, Vec2{goal_.pose.x, goal_.pose.y});
    if (d > goal_.xy_tolerance) {
        return false;
    }
    if (!goal_.require_heading) {
        return true;
    }
    const double heading_error = std::fabs(normalize_angle(goal_.pose.yaw - pose.yaw));
    return heading_error <= options_.heading_tolerance;
}

NavError NavEngine::step(const CostmapView& map, const Pose2& pose, double dt,
                         VelocityCommand* out) {
    if (out == nullptr) {
        return NavError::kInvalidInput;
    }
    *out = VelocityCommand{};
    const NavError err = step_impl(map, pose, dt, out);
    last_out_ = *out; // 下一拍到点收速判定用
    return err;
}

NavError NavEngine::step_impl(const CostmapView& map, const Pose2& pose, double dt,
                              VelocityCommand* out) {
    if (out == nullptr) {
        return NavError::kInvalidInput;
    }
    *out = VelocityCommand{};

    // 非法输入必须挡住：dt<=0 会让控制器算不出方向，NaN 位姿会让所有比较都为假——
    // 不挡的话，NaN 位姿会被 reached() 判成"到了"（2026-11-07 实测：status 变成 kReached）。
    if (!(dt > 0.0) || !std::isfinite(dt) || !std::isfinite(pose.x) || !std::isfinite(pose.y) ||
        !std::isfinite(pose.yaw)) {
        return NavError::kInvalidInput;
    }

    if (status_ == NavStatus::kReached || status_ == NavStatus::kFailed) {
        return last_error_;
    }
    if (status_ == NavStatus::kIdle) {
        last_error_ = NavError::kInvalidInput;
        *out = VelocityCommand{};
        return last_error_;
    }

    // 0) 路径没了（上一个周期重规划失败但没有被检查到）就先判失败，别拿空路径去算。
    if (path_.size() < 2) {
        status_ = NavStatus::kFailed;
        last_error_ = NavError::kNoPath;
        *out = VelocityCommand{};
        return last_error_;
    }

    // 1.2) 预演/净空要读 safe_：外部路径模式下 set_goal/replan 没跑过，这里补一次。
    //      保证「方壳预演 / 净空」用的永远是「区域表已放开」的那张图，而不是原始 PGM。
    //
    //      重建条件必须看**内容版本号**，不能只看宽高、也不能只看时间戳：
    //      规划之后往同尺寸地图里加障碍（动态障碍、就地 set_cost）宽高不变、时间戳也可能不变，
    //      沿用旧 `safe_` 等于对障碍视而不见——2026-12-11 / 12-12 两次 review 实测分别重叠 7 / 17
    //      帧。
    const uint64_t map_version = map.content_version();
    // 0 = "实现不提供版本信息"（接口约定），不能拿来判"没变"：内容随时可能改过，
    // 每次 step 都得重建。只比版本号（0 == 0）会把旧安全图一直用下去——内容在
    // 原地改了（比如加一堵墙）车会直接开过去（同类 2026-12-12 / 12-13 review P0）。
    const bool version_unknown = map_version == 0;
    if (safe_invalid_ || version_unknown || safe_.width() != map.width() ||
        safe_.height() != map.height() || safe_version_ != map_version) {
        const bool use_footprint = options_.footprint_half_width > 0.0;
        build_safe_map(map, use_footprint ? 0.0 : options_.robot_radius);
        safe_version_ = map_version;
        safe_invalid_ = false;
    }

    // 1) 到点判定：到了就不该再踩油门。
    //    但上一拍还在以高于 `max_accel*dt` 的速度跑时不能直接清零——那是单帧阶跃，
    //    违反 `max_accel` 契约（审计 PC-3 只修了控制器内部，引擎这一层原来绕过了它）。
    //    这时按一步限幅把上一拍指令收下来（方向不动、角速度归零；过安全阀），
    //    下一拍速度降到一步之内再判到达。
    if (reached(pose)) {
        const double speed = std::hypot(last_out_.vx, last_out_.vy);
        const double max_delta = controller_params_.max_accel * dt;
        if (speed <= max_delta) {
            status_ = NavStatus::kReached;
            last_error_ = NavError::kNone;
            controller_.reset();
            *out = VelocityCommand{};
            return NavError::kNone;
        }
        VelocityCommand slow = last_out_;
        const double k = max_delta / speed; // (0, 1)
        slow.vx *= (1.0 - k);
        slow.vy *= (1.0 - k);
        slow.omega = 0.0;
        safety_clamp(safe_, pose, dt, &slow);
        *out = slow;
        last_error_ = NavError::kNone;
        return NavError::kNone;
    }

    // 1.3) 窄区接管：路径要穿隧道时，在洞口前对准、直进。
    //      接管期间跳过偏离/停滞判定——对准时本来就不推进离目标，否则会被判「卡住」。
    if (gate_control(map, pose, dt, out)) {
        safety_clamp(safe_, pose, dt, out);
        return NavError::kNone;
    }

    // 1.5) 进窄区前先摆正车头（差速车专用；接管了就直接返回）。
    if (align_before_narrow(pose, out)) {
        safety_clamp(safe_, pose, dt, out);
        return NavError::kNone;
    }

    // 2) 偏离路径太远 → 重规划（贴着旧路径硬走只会越走越偏）。
    if (!external_mode_ && path_.size() >= 2 &&
        distance_to_path(pose) > options_.deviation_replan_dist) {
        const NavError error = replan(map, pose);
        if (error != NavError::kNone) {
            return error;
        }
    }

    // 3) 停滞判定：窗口内离目标没有推进，就当成卡住。
    const double goal_distance = distance(Vec2{pose.x, pose.y}, Vec2{goal_.pose.x, goal_.pose.y});
    if (!has_baseline_ || goal_distance < best_goal_distance_ - options_.stall_progress_m) {
        best_goal_distance_ = goal_distance;
        stall_timer_s_ = 0.0;
        has_baseline_ = true;
    } else {
        stall_timer_s_ += dt;
        if (stall_timer_s_ >= options_.stall_window_s && !external_mode_) {
            last_error_ = NavError::kProgressStalled;
            const NavError error = replan(map, pose);
            if (error != NavError::kNone) {
                return error;
            }
        }
    }

    // 4) 交给控制器，但前视要"遇阻缩短"：对着远处的点硬走会切角撞墙。
    //    依次试 1.0 / 0.65 / 0.4 / 0.2 倍前视，取第一个前方安全的结果。
    // 护栏半径自适应：车已经贴得比护栏还近时，护栏按实际净空退一步——
    // 否则"我脚下就是禁区"，任何动作都判死，车原地罚站（2026-11-07 实测起点 0.12 m）。
    // 上下限都可由参数给：下限压得太低会把车放进"实车会蹭墙"的缝里
    // （2026-11-10 实测：半径按 0.25 假设时最小净空 0.11 m；按实测车体 593 mm 重算后，
    //  0.6 × 0.32 = 0.192 m 才够），所以这个值是要拿来权衡的，不该写死。
    const double here_clear = local_clearance(safe_, Vec2{pose.x, pose.y});
    controller_.set_clearance(here_clear); // 贴墙降速用：净空越小越慢
    const double scales[4] = {1.0, 0.65, 0.4, 0.2};
    VelocityCommand chosen{};
    bool safe_found = false;
    for (double scale : scales) {
        controller_.set_lookahead_scale(scale);
        VelocityCommand candidate{};
        const NavError err = controller_.compute(pose, path_, dt, &candidate);
        if (err != NavError::kNone) {
            continue;
        }
        // 沿指令弧 + 车身方块预演：按"能安全走多远"给速度（nav2 RPP 的时间-碰撞比例）。
        // 方壳预演用
        // safe_：区域表只作用在派生图上，原始图里隧道仍是黑墙，拿它判会卡死洞口（2026-12-08
        // 实测）。
        const double factor = arc_free_factor(safe_, pose, candidate);
        last_arc_factor_ = factor;
        if (factor > 0.0) {
            chosen = candidate;
            chosen.vx *= factor;
            chosen.vy *= factor;
            safe_found = true;
            break;
        }
    }
    controller_.set_lookahead_scale(1.0);

    // 5 cm 执行在柱角可能把车冻住：连续 1 s 没有向目标推进，就退回 3 cm 再试。
    // （task 699 这种「贴角切内圈」的一直在挪、不会触发；西侧那批来回蹭的会触发。）
    if (options_.footprint_margin_strict > options_.footprint_margin &&
        active_footprint_margin_ > options_.footprint_margin && stall_timer_s_ >= 1.0) {
        active_footprint_margin_ = options_.footprint_margin;
        stall_timer_s_ = 0.0;
        controller_.reset();
    }

    if (!safe_found) {
        // 先退再跟：车贴墙、路径也贴墙时，直接跟只会撞。
        // 做法：八个方向各探 0.3 m，挑"净空最大且确实变大"的那个走一小步。
        // 只认"远离最近障碍"不够——最近那面墙可能在地图边缘，退无可退（2026-11-07 边缘角落 case）。
        {
            const Vec2 here{pose.x, pose.y};
            const double here_clear = local_clearance(safe_, here);
            const double probe = std::max(0.3, options_.robot_radius * 1.2);
            double best_clear = here_clear;
            Vec2 best_dir{0.0, 0.0};
            for (int k = 0; k < 8; ++k) {
                const double angle = 2.0 * 3.14159265358979323846 * static_cast<double>(k) / 8.0;
                const Vec2 dir{std::cos(angle), std::sin(angle)};
                const Vec2 ahead{here.x + dir.x * probe, here.y + dir.y * probe};
                // 用 safe_：隧道（force_open）里原始图上那一带还是墙，拿 map 判会 8 个方向全死
                // （2026-12-18 独立审计：隧道内脱困直接卡死，不是撞）。
                if (!segment_clear(safe_, here, ahead)) {
                    continue;
                }
                const double clear = local_clearance(safe_, ahead);
                if (clear > best_clear + 0.01) {
                    best_clear = clear;
                    best_dir = dir;
                }
            }
            if (best_dir.x != 0.0 || best_dir.y != 0.0) {
                const double speed = controller_.params().max_linear * 0.3;
                if (controller_.params().differential_drive) {
                    // 差速底盘没有横向自由度：把「退」投影到车头方向，投影为负就倒车。
                    // 原实现直接发 vx/vy，差速车会把 vy 丢掉——侧向那次等于没动。
                    const double along =
                        best_dir.x * std::cos(pose.yaw) + best_dir.y * std::sin(pose.yaw);
                    const double vx = (std::fabs(along) > 0.2) ? speed * along : -speed * 0.6;
                    *out = VelocityCommand{vx, 0.0, 0.0};
                } else {
                    // `best_dir` 是**世界系**（用世界角度算的），而 `cmd_vel` 是车体系。
                    // 原来直接写进 `out`：yaw 不是 0 时整条脱困方向被多转了一个 yaw。
                    // 2026-12-13 review 实测就是这条：−69° 起步时「远离墙」转成「顶墙」，
                    // 0/3 到达、侧墙接触 35 帧，而车体横滚/俯仰都 < 0.013°（不是翻倒）。
                    *out =
                        to_body(pose, VelocityCommand{best_dir.x * speed, best_dir.y * speed, 0.0});
                }
                // 脱困这一步也得过安全阀：它是"沿当前位姿挑方向"，没有弧预演。
                safety_clamp(safe_, pose, dt, out);
                last_error_ = NavError::kNone;
                return NavError::kNone;
            }
        }
        // 缩到最小前视也撞：这一帧停住，重规划交给停滞判定（别在这里把次数烧光）。
        controller_.reset();
        last_error_ = NavError::kProgressStalled;
        *out = VelocityCommand{};
        return NavError::kNone;
    }

    last_error_ = NavError::kNone;
    // 最后一道：本周期真会压上墙就削掉。轨迹预演（0.6 s）管"别撞"，这里管"别蹭"。
    safety_clamp(safe_, pose, dt, &chosen);
    *out = chosen;
    return NavError::kNone;
}

} // namespace nav
} // namespace diesel
