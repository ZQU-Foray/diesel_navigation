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

#include "diesel/nav/costmap.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace diesel {
namespace nav {
namespace {

int64_t now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
}

/// 实例号发号器：让两张不同的 `Costmap` 的 `content_version()` 永不相等。
///
/// 为什么需要：低 32 位只是写入次数，两张不同的图各写 6000 次会得到同一个值，
/// 引擎据此以为"地图没变"，沿用旧安全图（2026-12-13 review P0 实测重 6 帧）。
uint64_t next_instance_id() {
    static std::atomic<uint64_t> counter{0};
    return counter.fetch_add(1) + 1;
}

/// 膨胀层能写的最大代价：比"致死"低一档，避免把衰减路径当成硬障碍。
constexpr uint8_t kMaxInflatedCost = 252;

/// 点到多边形（简单多边形，不含自交）。
bool point_in_polygon(const std::vector<Vec2>& polygon, const Vec2& p) {
    if (polygon.size() < 3) {
        return false;
    }
    bool inside = false;
    const size_t n = polygon.size();
    for (size_t i = 0, j = n - 1; i < n; j = i++) {
        const Vec2& a = polygon[i];
        const Vec2& b = polygon[j];
        const bool crosses = ((a.y > p.y) != (b.y > p.y));
        if (!crosses) {
            continue;
        }
        const double x_at_y = a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y);
        if (p.x < x_at_y) {
            inside = !inside;
        }
    }
    return inside;
}

/// 点到线段的最短距离（米）。
double point_segment_distance(const Vec2& p, const Vec2& a, const Vec2& b) {
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double len2 = dx * dx + dy * dy;
    double t = 0.0;
    if (len2 > 1e-18) {
        t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2;
        t = std::max(0.0, std::min(1.0, t));
    }
    const double qx = a.x + dx * t;
    const double qy = a.y + dy * t;
    return std::hypot(p.x - qx, p.y - qy);
}

} // namespace

bool Costmap::init(int width, int height, double resolution, const Vec2& origin,
                   std::string* error) {
    if (width <= 0 || height <= 0) {
        if (error) {
            *error = "costmap size must be positive";
        }
        return false;
    }
    if (!(resolution > 0.0) || !std::isfinite(resolution)) {
        if (error) {
            *error = "costmap resolution must be a finite positive number";
        }
        return false;
    }
    if (!std::isfinite(origin.x) || !std::isfinite(origin.y)) {
        if (error) {
            *error = "costmap origin must be finite";
        }
        return false;
    }
    width_ = width;
    height_ = height;
    resolution_ = resolution;
    origin_ = origin;
    costs_.assign(static_cast<size_t>(width) * static_cast<size_t>(height), kCostUnknown);
    base_costs_.clear();
    has_base_ = false;
    stamp_ns_ = now_ns();
    // 内容版本 = (实例号 << 32) | 写入次数。
    // 低 32 位只管写入次数，两张**不同**的图各写 6000 次会撞成同一个值，
    // 引擎据此会以为"地图没变"、沿用旧安全图（2026-12-13 review P0）。实例号把它们分开。
    content_version_ = next_instance_id() << 32;
    has_obstacle_free_ = false;
    obstacle_free_costs_.clear();
    dynamic_mask_.clear();
    return true;
}

Costmap::Costmap(const Costmap& other)
    : obstacle_free_costs_(other.obstacle_free_costs_),
      has_obstacle_free_(other.has_obstacle_free_), dynamic_mask_(other.dynamic_mask_),
      resolution_(other.resolution_), origin_(other.origin_), width_(other.width_),
      height_(other.height_), costs_(other.costs_), base_costs_(other.base_costs_),
      has_base_(other.has_base_), stamp_ns_(other.stamp_ns_),
      // 副本是**新的身份**：原件和副本各写 300 次会得到同一个写入次数，
      // 若沿用同一实例号，两张分叉后的图版本号仍会相同、引擎漏掉变化
      // （2026-12-14 review P0）。
      content_version_(next_instance_id() << 32), obstacle_timeout_ns_(other.obstacle_timeout_ns_) {
}

Costmap& Costmap::operator=(const Costmap& other) {
    if (this == &other) {
        return *this;
    }
    resolution_ = other.resolution_;
    origin_ = other.origin_;
    width_ = other.width_;
    height_ = other.height_;
    costs_ = other.costs_;
    base_costs_ = other.base_costs_;
    has_base_ = other.has_base_;
    obstacle_free_costs_ = other.obstacle_free_costs_;
    has_obstacle_free_ = other.has_obstacle_free_;
    dynamic_mask_ = other.dynamic_mask_;
    stamp_ns_ = other.stamp_ns_;
    content_version_ = next_instance_id() << 32;
    obstacle_timeout_ns_ = other.obstacle_timeout_ns_;
    return *this;
}

bool Costmap::set_static_layer(const CostmapView& static_map, std::string* error) {
    drop_dynamic_layer();
    restore_base();
    if (width_ <= 0 || height_ <= 0) {
        if (error) {
            *error = "costmap not initialized";
        }
        return false;
    }
    if (static_map.width() != width_ || static_map.height() != height_) {
        if (error) {
            *error = "static layer size mismatch";
        }
        return false;
    }
    if (std::fabs(static_map.resolution() - resolution_) > 1e-12) {
        if (error) {
            *error = "static layer resolution mismatch";
        }
        return false;
    }
    // 换一张静态图时先把旧内容清成未知，否则上一张图的致死格会留在原地
    // （审计 CM-6：旧 lethal 残留，换图后路被"幽灵障碍"堵住）。
    costs_.assign(costs_.size(), kCostUnknown);
    for (int iy = 0; iy < height_; ++iy) {
        for (int ix = 0; ix < width_; ++ix) {
            const uint8_t cost = static_map.cost_at(ix, iy);
            // 静态层不覆盖未知：缺数据的地方宁可保守。
            if (cost != kCostUnknown) {
                costs_[static_cast<size_t>(iy) * static_cast<size_t>(width_) +
                       static_cast<size_t>(ix)] = cost;
            }
        }
    }
    save_base();
    has_obstacle_free_ = false;
    obstacle_free_costs_.clear();
    stamp_ns_ = now_ns(); // 校验全部通过、数据也写完了，才推进版本号
    ++content_version_;
    return true;
}

void Costmap::fill_polygon(const std::vector<Vec2>& polygon, uint8_t cost) {
    stamp_ns_ = now_ns();
    ++content_version_;
    if (polygon.size() < 3) {
        return;
    }
    drop_dynamic_layer();
    restore_base();
    // 格子化会把"比一格还窄"的带整条漏掉：只判格心在不在于多边形内，2 cm 的禁行线会
    // 一条都不中（审计「fill_polygon 细窄带」）。所以再补一条：格心到任一边的距离
    // 不超过半对角线，也算命中。
    // 半对角线 ≈ 0.7071 × 格宽：格心到边的距离小于它，格子就算碰到这条边。
    const double max_offset = resolution_ * 0.7071;
    const size_t n = polygon.size();

    // 只扫多边形的包围盒：全图扫描在 600×320 格上是几十万次无用判定（审计 CM-8）。
    double min_x = polygon[0].x;
    double max_x = polygon[0].x;
    double min_y = polygon[0].y;
    double max_y = polygon[0].y;
    for (const auto& p : polygon) {
        min_x = std::min(min_x, p.x);
        max_x = std::max(max_x, p.x);
        min_y = std::min(min_y, p.y);
        max_y = std::max(max_y, p.y);
    }
    const double margin = resolution_ * 2.0; // 留出"格心到边"的判定余量
    int ix0 = 0;
    int iy0 = 0;
    int ix1 = width_ - 1;
    int iy1 = height_ - 1;
    int cx = 0;
    int cy = 0;
    if (world_to_grid(Vec2{min_x - margin, min_y - margin}, &cx, &cy)) {
        ix0 = std::max(0, cx);
        iy0 = std::max(0, cy);
    }
    if (world_to_grid(Vec2{max_x + margin, max_y + margin}, &cx, &cy)) {
        ix1 = std::min(width_ - 1, cx);
        iy1 = std::min(height_ - 1, cy);
    }
    if (ix1 < ix0 || iy1 < iy0) {
        save_base();
        has_obstacle_free_ = false;
        obstacle_free_costs_.clear();
        return;
    }

    for (int iy = iy0; iy <= iy1; ++iy) {
        for (int ix = ix0; ix <= ix1; ++ix) {
            Vec2 center{};
            if (!grid_to_world(ix, iy, &center)) {
                continue;
            }
            bool hit = point_in_polygon(polygon, center);
            if (!hit) {
                for (size_t k = 0; k < n; ++k) {
                    const Vec2& a = polygon[k];
                    const Vec2& b = polygon[(k + 1) % n];
                    if (point_segment_distance(center, a, b) <= max_offset) {
                        hit = true;
                        break;
                    }
                }
            }
            if (hit) {
                costs_[static_cast<size_t>(iy) * static_cast<size_t>(width_) +
                       static_cast<size_t>(ix)] = cost;
            }
        }
    }
    save_base();
    has_obstacle_free_ = false;
    obstacle_free_costs_.clear();
}

void Costmap::restore_base() {
    if (has_base_ && base_costs_.size() == costs_.size()) {
        costs_ = base_costs_;
    }
}

void Costmap::save_base() {
    base_costs_ = costs_;
    has_base_ = true;
}

void Costmap::drop_dynamic_layer() {
    if (has_obstacle_free_ && obstacle_free_costs_.size() == costs_.size()) {
        costs_ = obstacle_free_costs_;
    }
    has_obstacle_free_ = false;
    obstacle_free_costs_.clear();
    dynamic_mask_.clear();
}

void Costmap::inflate(double inscribed_radius, double inflation_radius, double cost_scaling) {
    stamp_ns_ = now_ns();
    ++content_version_;
    if (width_ <= 0 || height_ <= 0 || inflation_radius <= 0.0) {
        return;
    }
    // 幂等：每次都从"膨胀前"的数据重算，连调多次结果不变（审计 CM-1）。
    drop_dynamic_layer();
    restore_base();
    const double inscribed = std::max(0.0, std::min(inscribed_radius, inflation_radius));
    const double decay_span = inflation_radius - inscribed;

    // 倒角距离变换（两遍），单位是米；起点为所有致死格**和未知格**。
    // 未知格本身不会被改写，但要参与距离——否则贴地图边界的路径和穿场地中央一样便宜
    // （审计 CM-5）。
    const double kInf = std::numeric_limits<double>::infinity();
    std::vector<double> dist(costs_.size(), kInf);
    const double w_diag = std::sqrt(2.0) * resolution_;
    for (size_t i = 0; i < costs_.size(); ++i) {
        if (costs_[i] == kCostLethal || costs_[i] == kCostUnknown) {
            dist[i] = 0.0;
        }
    }

    const int w = width_;
    const int h = height_;
    auto at = [w](int ix, int iy) {
        return static_cast<size_t>(iy) * static_cast<size_t>(w) + static_cast<size_t>(ix);
    };

    // 前向
    for (int iy = 0; iy < h; ++iy) {
        for (int ix = 0; ix < w; ++ix) {
            double& d = dist[at(ix, iy)];
            if (ix > 0) {
                d = std::min(d, dist[at(ix - 1, iy)] + resolution_);
            }
            if (iy > 0) {
                d = std::min(d, dist[at(ix, iy - 1)] + resolution_);
            }
            if (ix > 0 && iy > 0) {
                d = std::min(d, dist[at(ix - 1, iy - 1)] + w_diag);
            }
            if (ix + 1 < w && iy > 0) {
                d = std::min(d, dist[at(ix + 1, iy - 1)] + w_diag);
            }
        }
    }
    // 后向
    for (int iy = h - 1; iy >= 0; --iy) {
        for (int ix = w - 1; ix >= 0; --ix) {
            double& d = dist[at(ix, iy)];
            if (ix + 1 < w) {
                d = std::min(d, dist[at(ix + 1, iy)] + resolution_);
            }
            if (iy + 1 < h) {
                d = std::min(d, dist[at(ix, iy + 1)] + resolution_);
            }
            if (ix + 1 < w && iy + 1 < h) {
                d = std::min(d, dist[at(ix + 1, iy + 1)] + w_diag);
            }
            if (ix > 0 && iy + 1 < h) {
                d = std::min(d, dist[at(ix - 1, iy + 1)] + w_diag);
            }
        }
    }

    for (size_t i = 0; i < costs_.size(); ++i) {
        if (costs_[i] == kCostLethal || costs_[i] == kCostUnknown) {
            continue;
        }
        const double d = dist[i];
        if (!std::isfinite(d) || d >= inflation_radius) {
            continue;
        }
        if (d <= inscribed) {
            costs_[i] = kCostLethal;
            continue;
        }
        const double ratio = (d - inscribed) / decay_span; // 0..1
        // 指数衰减：cost = max * e^(-scaling * ratio)。
        // 文档写的是"越大衰减越快"，原来用 pow(ratio, scaling*0.1) 恰好相反
        // （审计 CM-2：scaling=8 时离致死格 0.4 m 处 cost 反而 208）。
        const double scaled =
            static_cast<double>(kMaxInflatedCost) * std::exp(-std::max(0.01, cost_scaling) * ratio);
        costs_[i] = static_cast<uint8_t>(std::max(1.0, std::min<double>(kMaxInflatedCost, scaled)));
    }
    // 膨胀之后这张图才是新的"无动态障碍底图"；之前它只是"膨胀前"快照。
    has_obstacle_free_ = false;
    obstacle_free_costs_.clear();
}

void Costmap::set_obstacle_timeout_ns(int64_t timeout_ns) {
    obstacle_timeout_ns_ = timeout_ns;
}

void Costmap::stamp_obstacles(const std::vector<DynamicObstacle>& obstacles, int64_t now) {
    stamp_ns_ = (now > 0) ? now : now_ns();
    ++content_version_;
    if (width_ <= 0 || height_ <= 0) {
        return;
    }
    // 动态层是**临时覆盖**，不是新基线：每次先回到"没有动态障碍"的那一层，再按本次列表重盖。
    //
    // 回到哪一层？**不是** `restore_base()`——那是"膨胀前"，会把已经算好的静态膨胀一起抹掉
    // （2026-12-14 review P1：写墙→膨胀→`stamp_obstacles({})` 后相邻膨胀格 255/75 → 1）。
    // 用的是 `obstacle_free_costs_`：当前这张图**去掉动态障碍**的样子。
    // 头一次盖章时它等于当时的 `costs_`（所以 `force_cost` 填出来的图也能正确清掉障碍：
    // 那种图根本没有 `base_costs_`，`restore_base()` 是空操作，障碍就永远留在图上）。
    if (!has_obstacle_free_) {
        obstacle_free_costs_ = costs_;
        has_obstacle_free_ = true;
    }
    costs_ = obstacle_free_costs_;
    dynamic_mask_.assign(costs_.size(), 0);

    // 过期障碍按"不存在"处理：人走了、影子还留在图上比没有更坏（审计 CM-3）。
    const int64_t expire_at = stamp_ns_;
    std::vector<DynamicObstacle> fresh;
    fresh.reserve(obstacles.size());
    for (const auto& obstacle : obstacles) {
        if (obstacle_timeout_ns_ > 0 && obstacle.stamp_ns > 0 &&
            expire_at - obstacle.stamp_ns > obstacle_timeout_ns_) {
            continue;
        }
        fresh.push_back(obstacle);
    }
    if (fresh.empty()) {
        return; // 已经回到干净层
    }

    // 每个障碍只扫自己的包围盒：全图 × 全障碍是 O(W·H·N)，
    // 600×320 格 × 30 个障碍 ≈ 600 万次距离计算（审计 CM-8）。
    int cx = 0;
    int cy = 0;
    for (const auto& obstacle : fresh) {
        const double margin = resolution_ * 1.5;
        int ix0 = 0;
        int iy0 = 0;
        int ix1 = width_ - 1;
        int iy1 = height_ - 1;
        if (world_to_grid(Vec2{obstacle.center.x - obstacle.radius - margin,
                               obstacle.center.y - obstacle.radius - margin},
                          &cx, &cy)) {
            ix0 = std::max(0, cx);
            iy0 = std::max(0, cy);
        }
        if (world_to_grid(Vec2{obstacle.center.x + obstacle.radius + margin,
                               obstacle.center.y + obstacle.radius + margin},
                          &cx, &cy)) {
            ix1 = std::min(width_ - 1, cx);
            iy1 = std::min(height_ - 1, cy);
        }
        for (int iy = iy0; iy <= iy1; ++iy) {
            for (int ix = ix0; ix <= ix1; ++ix) {
                Vec2 center{};
                if (!grid_to_world(ix, iy, &center)) {
                    continue;
                }
                const double dx = center.x - obstacle.center.x;
                const double dy = center.y - obstacle.center.y;
                if (std::sqrt(dx * dx + dy * dy) <= obstacle.radius) {
                    const size_t cell = static_cast<size_t>(iy) * static_cast<size_t>(width_) +
                                        static_cast<size_t>(ix);
                    costs_[cell] = kCostLethal;
                    dynamic_mask_[cell] = 1;
                }
            }
        }
    }
    // **不 save_base()**：障碍是临时层。存成基线后，后续传空集合也回不到干净状态。
}

uint8_t Costmap::cost_at(int ix, int iy) const {
    if (ix < 0 || iy < 0 || ix >= width_ || iy >= height_ || costs_.empty()) {
        return kCostUnknown;
    }
    return costs_[static_cast<size_t>(iy) * static_cast<size_t>(width_) + static_cast<size_t>(ix)];
}

void Costmap::set_layer(const std::vector<uint8_t>& values) {
    if (width_ <= 0 || height_ <= 0 || values.size() != costs_.size()) {
        return;
    }
    costs_ = values;
    save_base();
    has_obstacle_free_ = false;
    obstacle_free_costs_.clear();
    dynamic_mask_.clear();
    stamp_ns_ = now_ns();
    ++content_version_;
}

bool Costmap::dynamic_cell(int ix, int iy) const {
    if (dynamic_mask_.size() != costs_.size()) {
        return false;
    }
    if (ix < 0 || iy < 0 || ix >= width_ || iy >= height_) {
        return false;
    }
    const size_t i =
        static_cast<size_t>(iy) * static_cast<size_t>(width_) + static_cast<size_t>(ix);
    return dynamic_mask_[i] != 0;
}

void Costmap::force_cost(int ix, int iy, uint8_t cost) {
    if (ix < 0 || iy < 0 || ix >= width_ || iy >= height_) {
        return;
    }
    const size_t index =
        static_cast<size_t>(iy) * static_cast<size_t>(width_) + static_cast<size_t>(ix);
    costs_[index] = cost;
    if (has_base_ && base_costs_.size() == costs_.size()) {
        base_costs_[index] = cost;
    }
    // `force_cost` 是"在已经膨胀好的图上挖洞"：它同时改快照。动态层用的是
    // `obstacle_free_costs_`，这里也一起改，否则下次 `stamp_obstacles()` 会把这次改写回滚掉。
    if (has_obstacle_free_ && obstacle_free_costs_.size() == costs_.size()) {
        obstacle_free_costs_[index] = cost;
    }
    if (!dynamic_mask_.empty() && index < dynamic_mask_.size()) {
        dynamic_mask_[index] = 0; // force_cost 把这一格改成别的代价 → 不再是动态障碍
    }
    ++content_version_;
}

void Costmap::set_cost(int ix, int iy, uint8_t cost) {
    if (ix < 0 || iy < 0 || ix >= width_ || iy >= height_) {
        return;
    }
    drop_dynamic_layer();
    restore_base();
    costs_[static_cast<size_t>(iy) * static_cast<size_t>(width_) + static_cast<size_t>(ix)] = cost;
    save_base();
    has_obstacle_free_ = false;
    obstacle_free_costs_.clear();
    ++content_version_;
}

bool Costmap::world_to_grid(const Vec2& world, int* ix, int* iy) const {
    if (ix == nullptr || iy == nullptr || width_ <= 0 || height_ <= 0 || resolution_ <= 0.0) {
        return false;
    }
    const int cx = static_cast<int>(std::floor((world.x - origin_.x) / resolution_));
    const int cy = static_cast<int>(std::floor((world.y - origin_.y) / resolution_));
    if (cx < 0 || cy < 0 || cx >= width_ || cy >= height_) {
        return false;
    }
    *ix = cx;
    *iy = cy;
    return true;
}

bool Costmap::grid_to_world(int ix, int iy, Vec2* world) const {
    if (world == nullptr || ix < 0 || iy < 0 || ix >= width_ || iy >= height_) {
        return false;
    }
    world->x = origin_.x + (static_cast<double>(ix) + 0.5) * resolution_;
    world->y = origin_.y + (static_cast<double>(iy) + 0.5) * resolution_;
    return true;
}

int Costmap::lethal_count() const {
    int count = 0;
    for (const uint8_t cost : costs_) {
        if (cost == kCostLethal) {
            ++count;
        }
    }
    return count;
}

} // namespace nav
} // namespace diesel
