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

#include "diesel/nav/astar_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

#include "diesel/nav/costmap_view.hpp"

namespace diesel {
namespace nav {
namespace {

struct Node {
    double f{0.0};
    int index{0};
};

struct NodeGreater {
    bool operator()(const Node& a, const Node& b) const {
        return a.f > b.f;
    }
};

/// 膨胀层可能写到的最大代价（与 costmap.cpp 的 kMaxInflatedCost 对齐）。
constexpr uint8_t kMaxInflatedCostRef = 252;

/// 捷径化时允许"直连比沿格链略贵"的余量（2%）。
/// 来历：格子化会把直线走成锯齿，格链代价总是略高于真直线；不留余量就永远捷径化不了。
/// 2% 是 2026-10-28 在 240x160 全自由图上试出来的上限——再大就会为了省两格而绕远。
constexpr double kSmoothingCostSlack = 1.02;

/// 起步放宽距离（米）：从起点出发的头这么长不判方壳。
///
/// 车贴墙停着时（实车与仿真都会），起点那一圈按方壳全是死的，A\* 会"原地无法出发"。
/// 0.15 m ≈ 6 格，够把 593 方壳从墙边挪出来；再长就等于把"压墙起步"合法化了。
/// 来源：2026-12-02 实测里贴墙起步的重叠量最大约 0.10 m，这里留 50% 余量。
constexpr double kStartRelaxDist = 0.15;

/// 8 邻接的行走代价权重：膨胀格更"贵"，但不禁止（禁止靠致死格）。
double step_weight(uint8_t cost, double cost_weight, double prefer_weight) {
    if (cost == kCostLethal) {
        return std::numeric_limits<double>::infinity();
    }
    if (cost == kCostUnknown || cost == kCostReserved) {
        return std::numeric_limits<double>::infinity();
    }
    if (cost == kCostPreferred) {
        return std::max(0.05, prefer_weight); // >1 表示"比自由格更贵"，不再被钳成 1（审计 AS-4）
    }
    if (cost == kCostFree) {
        return 1.0;
    }
    // 2..252：膨胀衰减带，线性折算成"更贵"
    const double normalized = static_cast<double>(cost - kCostFree) /
                              static_cast<double>(kMaxInflatedCostRef - kCostFree);
    return 1.0 + cost_weight * std::min(1.0, normalized);
}

/// 八方向距离（octile）启发式，单位米。
double heuristic(int dx, int dy, double resolution) {
    const int ax = std::abs(dx);
    const int ay = std::abs(dy);
    const int diagonal = std::min(ax, ay);
    const int straight = std::max(ax, ay) - diagonal;
    return (static_cast<double>(diagonal) * std::sqrt(2.0) + static_cast<double>(straight)) *
           resolution;
}

/// 车身方块（按 `yaw` 旋转）是否自由：AABB 内逐格判「格心是否落在方壳里」。
///
/// 口径与 `NavEngine::footprint_blocked` 完全一致——规划与执行必须是**同一把尺子**，
/// 否则就会出现「规划说能走、碰撞预演说第一步就撞」（2026-12-02 实跑症状）。
/// 为什么不用几点采样：墙的角能从采样点之间捅进方壳内部而不碰到任何一个点。
/// @param half 方壳半宽（米）；调用方保证 > 0
bool footprint_free(const CostmapView& map, const Vec2& center, double yaw, double half) {
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    // 旋转 45° 时角点最远：half × (|cos| + |sin|) 是 AABB 半边长（45° 取到 half × √2）。
    const double reach = half * (std::fabs(c) + std::fabs(s));
    int ix0 = 0;
    int iy0 = 0;
    int ix1 = 0;
    int iy1 = 0;
    if (!map.world_to_grid(Vec2{center.x - reach, center.y - reach}, &ix0, &iy0) ||
        !map.world_to_grid(Vec2{center.x + reach, center.y + reach}, &ix1, &iy1)) {
        return false; // 车身压到图外，当墙
    }
    ix0 = std::max(0, ix0);
    iy0 = std::max(0, iy0);
    ix1 = std::min(map.width() - 1, ix1);
    iy1 = std::min(map.height() - 1, iy1);

    // 半格容差：格心在方壳外、但格子边缘已经探进来时也判压墙（保守，宁可绕远）。
    const double tol = map.resolution() * 0.5;
    for (int iy = iy0; iy <= iy1; ++iy) {
        for (int ix = ix0; ix <= ix1; ++ix) {
            const uint8_t cost = map.cost_at(ix, iy);
            if (cost != kCostLethal && cost != kCostUnknown && cost != kCostReserved) {
                continue;
            }
            Vec2 cell{};
            if (!map.grid_to_world(ix, iy, &cell)) {
                continue;
            }
            const double dx = cell.x - center.x;
            const double dy = cell.y - center.y;
            const double local_x = c * dx + s * dy;
            const double local_y = -s * dx + c * dy;
            if (std::fabs(local_x) <= half + tol && std::fabs(local_y) <= half + tol) {
                return false;
            }
        }
    }
    return true;
}

/// 保守的视线检测：沿线取足够密的采样点，任何一点不可通行就当挡。
///
/// @param half 方壳半宽；> 0 时每个采样点还按**该段方向**做一次旋转方壳校验——
///             长捷径的朝向可能与原折线不同，只按格心判会把「斜穿窄口」放过去。
bool line_of_sight(const CostmapView& map, const Vec2& from, const Vec2& to, double half,
                   bool auto_yaw = true, double fixed_yaw = 0.0) {
    const double dx = to.x - from.x;
    const double dy = to.y - from.y;
    const double length = std::sqrt(dx * dx + dy * dy);
    const double step = map.resolution() * 0.5;
    const double yaw = auto_yaw ? ((length > 1e-9) ? std::atan2(dy, dx) : 0.0) : fixed_yaw;
    const int samples = std::max(2, static_cast<int>(std::ceil(length / std::max(1e-6, step))));
    for (int i = 0; i <= samples; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(samples);
        const Vec2 point{from.x + dx * t, from.y + dy * t};
        int ix = 0;
        int iy = 0;
        if (!map.world_to_grid(point, &ix, &iy)) {
            return false;
        }
        if (!map.passable(ix, iy)) {
            return false;
        }
        if (half > 0.0 && !footprint_free(map, point, yaw, half)) {
            return false;
        }
    }
    return true;
}

/// 把折线的尖角磨成二次贝塞尔小圆角。
///
/// 为什么：纯追踪在尖角处会切内圈——593 方壳实测在柱角切进去 12 cm，而方壳对角 0.419 m，
/// 一压就压上柱角（2026-12-08：300 组随机任务的压墙点全在两块高地柱的凸角上）。
/// 路径圆滑之后没有内圈可切，压墙就没了。
///
/// 只磨"磨完仍然方壳可通行"的角：任何一段过不了就保留原尖角（宁可直角，不可压墙）。
void round_corners(const CostmapView& map, std::vector<Vec2>* pts, double radius, double half) {
    if (pts->size() < 3 || !(radius > 0.0)) {
        return;
    }
    constexpr int kSamples = 6;
    std::vector<Vec2> out;
    out.reserve(pts->size() * (kSamples + 1));
    out.push_back((*pts)[0]);
    for (size_t i = 1; i + 1 < pts->size(); ++i) {
        const Vec2& a = (*pts)[i - 1];
        const Vec2& p = (*pts)[i];
        const Vec2& b = (*pts)[i + 1];
        const double la = std::hypot(p.x - a.x, p.y - a.y);
        const double lb = std::hypot(b.x - p.x, b.y - p.y);
        if (la < 1e-9 || lb < 1e-9) {
            out.push_back(p);
            continue;
        }
        const double r = std::min(radius, std::min(la, lb) * 0.45);
        const Vec2 t1{p.x + (a.x - p.x) / la * r, p.y + (a.y - p.y) / la * r};
        const Vec2 t2{p.x + (b.x - p.x) / lb * r, p.y + (b.y - p.y) / lb * r};
        std::vector<Vec2> arc;
        arc.reserve(kSamples + 1);
        arc.push_back(t1);
        for (int k = 1; k <= kSamples; ++k) {
            const double s = static_cast<double>(k) / static_cast<double>(kSamples);
            const double u = 1.0 - s;
            arc.push_back(Vec2{u * u * t1.x + 2.0 * u * s * p.x + s * s * t2.x,
                               u * u * t1.y + 2.0 * u * s * p.y + s * s * t2.y});
        }
        bool ok = half <= 0.0 || line_of_sight(map, out.back(), arc.front(), half);
        for (size_t k = 0; ok && k + 1 < arc.size(); ++k) {
            if (!line_of_sight(map, arc[k], arc[k + 1], half)) {
                ok = false;
            }
        }
        if (!ok || (half > 0.0 && !line_of_sight(map, arc.back(), b, half))) {
            out.push_back(p); // 磨不了就保留尖角
            continue;
        }
        out.insert(out.end(), arc.begin(), arc.end());
    }
    out.push_back(pts->back());
    *pts = out;
}
/// 一段直线的行走代价（保守采样）。捷径化必须看代价，否则会把"隧道偏好"抄成直穿。
double segment_cost(const CostmapView& map, const Vec2& from, const Vec2& to, double cost_weight,
                    double prefer_weight) {
    const double dx = to.x - from.x;
    const double dy = to.y - from.y;
    const double length = std::sqrt(dx * dx + dy * dy);
    const double step = map.resolution() * 0.5;
    const int samples = std::max(1, static_cast<int>(std::ceil(length / std::max(1e-6, step))));
    double total = 0.0;
    const double seg = length / static_cast<double>(samples);
    for (int i = 1; i <= samples; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(samples);
        const Vec2 point{from.x + dx * t, from.y + dy * t};
        int ix = 0;
        int iy = 0;
        if (!map.world_to_grid(point, &ix, &iy)) {
            return std::numeric_limits<double>::infinity();
        }
        const double weight = step_weight(map.cost_at(ix, iy), cost_weight, prefer_weight);
        if (!std::isfinite(weight)) {
            return std::numeric_limits<double>::infinity();
        }
        total += seg * weight;
    }
    return total;
}

} // namespace

NavError AstarPlanner::plan(const CostmapView& map, const Pose2& start, const Pose2& goal,
                            const PlanningOptions& options, Path* out) {
    if (out == nullptr) {
        return NavError::kInvalidInput;
    }
    out->clear();

    int start_x = 0;
    int start_y = 0;
    if (!map.world_to_grid(Vec2{start.x, start.y}, &start_x, &start_y)) {
        return NavError::kStartOutsideMap;
    }
    int goal_x = 0;
    int goal_y = 0;
    if (!map.world_to_grid(Vec2{goal.x, goal.y}, &goal_x, &goal_y)) {
        return NavError::kInvalidInput; // 目标在地图外：调用方给的坐标有问题
    }

    const int width = map.width();
    const int height = map.height();
    // 热路径入口：有连续内存就直接寻址，没有就退回虚函数（见 CostmapView::data）。
    const uint8_t* grid = map.data();
    const int grid_stride = map.stride();
    auto cost_of = [grid, grid_stride, &map](int gx, int gy) -> uint8_t {
        if (grid != nullptr) {
            return grid[static_cast<size_t>(gy) * static_cast<size_t>(grid_stride) +
                        static_cast<size_t>(gx)];
        }
        return map.cost_at(gx, gy);
    };
    const int max_expansions =
        options.max_expansions > 0 ? options.max_expansions : params_.max_expansions;
    const auto started = std::chrono::steady_clock::now();

    if (cost_of(start_x, start_y) == kCostLethal || cost_of(start_x, start_y) == kCostUnknown ||
        cost_of(start_x, start_y) == kCostReserved) {
        return NavError::kInvalidInput; // 起点在致死/未知格：先让上层把人放好
    }
    if (cost_of(goal_x, goal_y) == kCostLethal || cost_of(goal_x, goal_y) == kCostUnknown ||
        cost_of(goal_x, goal_y) == kCostReserved) {
        return NavError::kGoalInLethal;
    }

    if (width <= 0 || height <= 0) {
        return NavError::kInvalidInput;
    }
    const size_t total = static_cast<size_t>(width) * static_cast<size_t>(height);
    const double resolution = map.resolution();

    const int start_index = start_y * width + start_x;
    const int goal_index = goal_y * width + goal_x;
    if (start_index == goal_index) {
        out->push_back(Pose2{start.x, start.y, start.yaw});
        out->push_back(Pose2{goal.x, goal.y, goal.yaw});
        return NavError::kNone;
    }

    // 偏好区权重可能小于 1，启发式按最小权重缩放，保证可采纳（不破最优性）。
    const double heuristic_scale = std::min(1.0, std::max(0.05, params_.prefer_weight));

    // 复用成员缓冲（审计 AS-7）：尺寸变了才扩容，否则只重新填充。
    const size_t total_sz = static_cast<size_t>(total);
    if (g_score_.size() != total_sz) {
        g_score_.resize(total_sz);
        parent_.resize(total_sz);
        closed_.resize(total_sz);
    }
    std::fill(g_score_.begin(), g_score_.end(), std::numeric_limits<double>::infinity());
    std::fill(parent_.begin(), parent_.end(), -1);
    std::fill(closed_.begin(), closed_.end(), 0);
    std::vector<double>& g_score = g_score_;
    std::vector<int>& parent = parent_;
    std::vector<char>& closed = closed_;
    std::priority_queue<Node, std::vector<Node>, NodeGreater> open;

    g_score[static_cast<size_t>(start_index)] = 0.0;
    open.push(Node{heuristic_scale * heuristic(goal_x - start_x, goal_y - start_y, resolution),
                   start_index});

    const int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    const int kDy[8] = {0, 0, 1, -1, 1, -1, 1, -1};

    int expansions = 0;
    bool found = false;
    while (!open.empty()) {
        const Node current = open.top();
        open.pop();
        if (closed[static_cast<size_t>(current.index)] != 0) {
            continue;
        }
        closed[static_cast<size_t>(current.index)] = 1;
        if (current.index == goal_index) {
            found = true;
            break;
        }
        if (++expansions > max_expansions) {
            break; // 预算耗尽：本次不证明可达，按 kNoPath 返回
        }
        if (options.deadline_ns > 0) {
            const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                     std::chrono::steady_clock::now() - started)
                                     .count();
            if (elapsed > options.deadline_ns) {
                break; // 超时：同上
            }
        }

        const int cx = current.index % width;
        const int cy = current.index / width;

        // 方壳校验要按"这一条边的朝向"算，所以先把当前格的世界坐标取出来。
        Vec2 current_world{};
        const bool need_footprint = params_.footprint_half_width > 0.0;
        if (need_footprint) {
            if (!map.grid_to_world(cx, cy, &current_world)) {
                continue;
            }
        }

        for (int k = 0; k < 8; ++k) {
            const int nx = cx + kDx[k];
            const int ny = cy + kDy[k];
            if (nx < 0 || ny < 0 || nx >= width || ny >= height) {
                continue;
            }
            const int neighbor = ny * width + nx;
            if (closed[static_cast<size_t>(neighbor)] != 0) {
                continue;
            }
            const uint8_t cost = cost_of(nx, ny);
            if (cost == kCostLethal || cost == kCostUnknown || cost == kCostReserved) {
                continue;
            }
            const bool diagonal = (kDx[k] != 0) && (kDy[k] != 0);
            if (diagonal) {
                // 禁止斜穿犄角：两条正交邻格都得能走。
                const uint8_t side_a = cost_of(nx, cy);
                const uint8_t side_b = cost_of(cx, ny);
                if (side_a == kCostLethal || side_a == kCostUnknown || side_a == kCostReserved ||
                    side_b == kCostLethal || side_b == kCostUnknown || side_b == kCostReserved) {
                    continue;
                }
            }
            const double step = (diagonal ? std::sqrt(2.0) : 1.0) * resolution;
            // 方壳校验：按「当前格 → 邻格」的方向判一次。
            // 轴对齐的边只要半宽，45° 的边要 half×√2——窄口于是"只许摆正进"。
            // 起步放宽：贴墙停车时起点一圈按方壳全是死的，头 0.15 m 不判，先把车挪出来。
            const bool relax_start = g_score[static_cast<size_t>(current.index)] < kStartRelaxDist;
            if (need_footprint && !relax_start) {
                Vec2 neighbor_world{};
                if (!map.grid_to_world(nx, ny, &neighbor_world)) {
                    continue;
                }
                const double edge_yaw = params_.footprint_yaw_auto
                                            ? std::atan2(neighbor_world.y - current_world.y,
                                                         neighbor_world.x - current_world.x)
                                            : params_.footprint_yaw;
                if (!footprint_free(map, neighbor_world, edge_yaw, params_.footprint_half_width)) {
                    continue;
                }
            }
            const double candidate =
                g_score[static_cast<size_t>(current.index)] +
                step * step_weight(cost, params_.cost_weight, params_.prefer_weight);
            if (candidate < g_score[static_cast<size_t>(neighbor)]) {
                g_score[static_cast<size_t>(neighbor)] = candidate;
                parent[static_cast<size_t>(neighbor)] = current.index;
                open.push(Node{candidate + heuristic_scale *
                                               heuristic(goal_x - nx, goal_y - ny, resolution),
                               neighbor});
            }
        }
    }

    if (!found) {
        return NavError::kNoPath;
    }

    // 回溯并转成世界坐标。
    std::vector<Vec2> cells;
    for (int index = goal_index; index != -1; index = parent[static_cast<size_t>(index)]) {
        const int ix = index % width;
        const int iy = index / width;
        Vec2 world{};
        if (!map.grid_to_world(ix, iy, &world)) {
            return NavError::kInvalidInput;
        }
        cells.push_back(world);
        if (index == start_index) {
            break;
        }
    }
    std::reverse(cells.begin(), cells.end());

    // 视线捷径化：能直连、且**代价不变差**才跳过中间点。
    // 只看通不通是不够的——那会把"绕隧道"抄成直穿，偏好就白设了。
    std::vector<Vec2> reduced;
    bool smoothing_aborted = false;
    if (params_.smooth && cells.size() > 2) {
        reduced.push_back(cells.front());
        size_t anchor = 0;
        while (anchor + 1 < cells.size()) {
            // 平滑也必须守预算：超时就放弃平滑、原样返回（审计 AS-1）。
            if (options.deadline_ns > 0) {
                const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                         std::chrono::steady_clock::now() - started)
                                         .count();
                if (elapsed > options.deadline_ns) {
                    smoothing_aborted = true;
                    break;
                }
            }
            size_t best = anchor + 1;
            double best_chain = segment_cost(map, cells[anchor], cells[anchor + 1],
                                             params_.cost_weight, params_.prefer_weight);
            for (size_t next = anchor + 2; next < cells.size(); ++next) {
                best_chain += segment_cost(map, cells[next - 1], cells[next], params_.cost_weight,
                                           params_.prefer_weight);
                if (!line_of_sight(map, cells[anchor], cells[next], params_.footprint_half_width,
                                   params_.footprint_yaw_auto, params_.footprint_yaw)) {
                    continue;
                }
                const double direct = segment_cost(map, cells[anchor], cells[next],
                                                   params_.cost_weight, params_.prefer_weight);
                // 直连允许比"沿格链走"贵一点点：格子化会让直线路径的格链代价略高于直线，
                // 不留这点余量就永远捷径化不了。2% 来自实测（审计 AS-3 要求注明出处）。
                if (direct <= best_chain * kSmoothingCostSlack) {
                    best = next;
                }
            }
            reduced.push_back(cells[best]);
            anchor = best;
        }
        if (smoothing_aborted) {
            // 超预算：原样交回未平滑的格子序列，宁可路径糙，也不许超时。
            reduced = cells;
        } else if (reduced.size() >= 2 &&
                   (reduced.back().x != cells.back().x || reduced.back().y != cells.back().y)) {
            reduced.push_back(cells.back());
        }
        // 末段也要过方壳：平滑只保证了「格子链内部」的直连，而输出会在最后补一个精确的
        // 终点位姿——那一段没人判过。实测（2026-12-07）左上→右下就是这条末段斜切墙角，
        // 方壳校验 −0.118 m。失败就退回未平滑的格链（糙但合法）。
        if (params_.footprint_half_width > 0.0 && !reduced.empty() &&
            !line_of_sight(map, reduced.back(), Vec2{goal.x, goal.y}, params_.footprint_half_width,
                           params_.footprint_yaw_auto, params_.footprint_yaw)) {
            reduced = cells;
        }
    } else {
        reduced = cells;
    }

    // 拐点磨圆角（只在方壳口径下做：圆盘口径本来就不切角）。
    if (params_.footprint_half_width > 0.0) {
        round_corners(map, &reduced, params_.corner_radius, params_.footprint_half_width);
    }

    out->reserve(reduced.size() + 2);
    out->push_back(Pose2{start.x, start.y, start.yaw});
    // 第一个点通常是"起点格的格心"，与真实起点最多差半格；直接接上会形成一个几厘米的折角，
    // 按弧长参数化的控制器会在首段看到零长/反向微段（审计 AS-6）。太近就跳过它。
    size_t first = 0;
    if (!reduced.empty()) {
        const double gap = std::hypot(reduced[0].x - start.x, reduced[0].y - start.y);
        if (gap < resolution) {
            first = 1;
        }
    }
    // 中间点的朝向按"前后两点连线"给：一律置 0 会让 Path 的位姿语义失效
    // （审计 AS-2：起点有朝向、中间全 0、终点又有朝向，读的人会以为朝向没意义）。
    for (size_t i = first; i < reduced.size(); ++i) {
        double yaw = 0.0;
        const Vec2 before = (i == 0) ? Vec2{start.x, start.y} : reduced[i - 1];
        const Vec2 after = (i + 1 < reduced.size()) ? reduced[i + 1] : Vec2{goal.x, goal.y};
        const double dx = after.x - before.x;
        const double dy = after.y - before.y;
        if (std::hypot(dx, dy) > 1e-9) {
            yaw = std::atan2(dy, dx);
        }
        out->push_back(Pose2{reduced[i].x, reduced[i].y, yaw});
    }
    out->push_back(Pose2{goal.x, goal.y, goal.yaw});
    return NavError::kNone;
}

} // namespace nav
} // namespace diesel
