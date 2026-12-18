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

#ifndef DIESEL__NAV__COSTMAP_HPP_
#define DIESEL__NAV__COSTMAP_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include "diesel/nav/costmap_view.hpp"
#include "diesel/nav/types.hpp"

namespace diesel {
namespace nav {

/// 分层代价图：把静态层、禁行层、膨胀层、动态层叠成一张**可读快照**。
///
/// 分层顺序固定，后盖前：
/// 1. 静态层：来自 `GridMap`（占据 / 自由 / 未知）；
/// 2. 禁行层：按通行档案写入的致死区（对方补给区、高地等）；
/// 3. 膨胀层：从致死格向外衰减，半径由 `min_passable_width` 反推；
/// 4. 动态层：从 `DynamicObstacle` 写入的圆，只按几何，不解释语义。
///
/// 约定：
/// - `kCostUnknown` 永远是"不可通行"，膨胀**不会**把未知刷成可走；
/// - 膨胀只降低"贴墙"的风险，不会把致死格改成可走；
/// - 所有写入操作都在构造期/装配期完成，算法只读。
class Costmap : public CostmapView {
  public:
    Costmap() = default;
    /// 复制出来的是一张新的图：**身份也新**，内容版本号不能和原件撞上
    /// （2026-12-14 review P0：两张副本各写 300 次 → 版本相同 → 引擎沿用旧安全图）。
    Costmap(const Costmap& other);
    Costmap& operator=(const Costmap& other);
    Costmap(Costmap&&) = default;
    Costmap& operator=(Costmap&&) = default;

    /// 按栅格尺寸初始化。分辨率必须为正。
    bool init(int width, int height, double resolution, const Vec2& origin, std::string* error);

    /// 静态层：整张拷入（要求尺寸一致）。
    bool set_static_layer(const CostmapView& static_map, std::string* error);

    /// 禁行层：把多边形内部刷成致死（测试与装配用）。
    void fill_polygon(const std::vector<Vec2>& polygon, uint8_t cost = kCostLethal);

    /// 膨胀层：从所有致死格出发做倒角距离变换，按半径给衰减代价。
    /// @param inscribed_radius 内切半径（米）：该距离内一律致死
    /// @param inflation_radius 膨胀半径（米）：超出该距离不加代价
    /// @param cost_scaling     衰减系数，越大衰减越快
    void inflate(double inscribed_radius, double inflation_radius, double cost_scaling);

    /// 动态层：按圆心与半径把格子刷成致死（不做敌我判断，见设计 §2.1）。
    /// @param now 判定「过期」用的当前时刻（纳秒）：跨包时间戳统一用 ROS 时钟域——
    ///        节点要传 `now().nanoseconds()`。0 = 用本进程系统时钟（只给离线 / 单测用；
    ///        `/clock` 仿真或节点时间与系统时钟不一致时会错域：2026-12-15 review 对齐里自曝）。
    void stamp_obstacles(const std::vector<DynamicObstacle>& obstacles, int64_t now = 0);

    /// 动态障碍的最长存活时间（纳秒）：`stamp_ns` 早于"现在 - 这个值"的障碍按不存在处理。
    /// 0 表示不过期（不推荐：人走了、影子还在）。默认 500 ms。
    /// @note 2026-11-03 审计 CM-3：原来 `stamp_ns` 从头到尾没被读过，障碍永不过期。
    void set_obstacle_timeout_ns(int64_t timeout_ns);

    // ---- CostmapView ----
    double resolution() const override {
        return resolution_;
    }
    int width() const override {
        return width_;
    }
    int height() const override {
        return height_;
    }
    Vec2 origin() const override {
        return origin_;
    }
    int64_t stamp_ns() const override {
        return stamp_ns_;
    }
    /// 内容版本号：任何一次写入（含就地 `set_cost` / `force_cost`）都会 +1。
    uint64_t content_version() const override {
        return content_version_;
    }
    const uint8_t* data() const override {
        return costs_.empty() ? nullptr : costs_.data();
    }
    int stride() const override {
        return width_;
    }
    uint8_t cost_at(int ix, int iy) const override;
    bool dynamic_cell(int ix, int iy) const override;
    bool world_to_grid(const Vec2& world, int* ix, int* iy) const override;
    bool grid_to_world(int ix, int iy, Vec2* world) const override;

    /// 直接改写某一格（测试与装配用）。**会先还原膨胀前快照**——用于"层写入"。
    void set_cost(int ix, int iy, uint8_t cost);

    /// 整层批量写入：用 `values`（行优先，`iy * width + ix`）替换当前内容。
    ///
    /// 语义等价于「init 之后逐格 `set_cost`」，但只做**一次**快照。
    /// 逐格 `set_cost` 每次都会复制整张图（`restore_base` + `save_base`，O(N)），
    /// 512×352 整图要 ~0.9 s（2026-12-15 review 实测节点发布间隔 0.81–0.90 s，
    /// 本机复现 0.918 s），会把控制循环堵住、上一帧 `cmd_vel` 超出安全阀检查窗口。
    /// `values.size()` 必须等于 `width() * height()`，否则不做任何改动。
    void set_layer(const std::vector<uint8_t>& values);

    /// 直接覆盖某一格，**同时改快照**（不还原膨胀）。
    /// 用于"在已经膨胀好的图上挖一个洞"：起终点兜底、临时放行等。
    /// @warning 用 `set_cost()` 做这件事会把整张图的膨胀抹掉（2026-11-07 踩过）。
    void force_cost(int ix, int iy, uint8_t cost);

    /// 统计致死格数量（测试与可观测用）。
    int lethal_count() const;

  private:
    /// 回到"膨胀前"的数据：有快照就还原，没有就用当前数据建快照。
    /// 所有层写入与 `inflate()` 都先走这一步，膨胀才不会被叠两次。
    void restore_base();
    /// 把当前数据记为新的"膨胀前"快照。
    void save_base();
    /// 把**动态障碍**从当前图里摘掉（回到 `obstacle_free_costs_`），并丢掉这份快照。
    ///
    /// 每个层写入（`set_cost` / `inflate` / `fill_polygon` / `set_static_layer`）开头先调它：
    /// 层写入必须从「没有动态障碍的底图」开始算，否则动态障碍会被 `save_base()` 烤进新基线、
    /// 之后 `stamp_obstacles({})` 也清不掉（2026-12-15 review P1：盖章后插一次 set_cost/inflate，
    /// 原来那格一直 255）。
    void drop_dynamic_layer();
    /// 动态层是"临时覆盖"：`stamp_obstacles()` 每次都从这份**无动态障碍**的快照重盖，
    /// 这样空集合能清掉障碍、又不会把已经算好的静态膨胀一起抹掉
    /// （2026-12-14 review P1：`restore_base()` 回到的是膨胀前的图）。
    /// 任何层写入之后这份快照就失效（那之后的图才是新的"干净底图"）。
    std::vector<uint8_t> obstacle_free_costs_{};
    bool has_obstacle_free_{false};
    /// 动态障碍盖住的格子（1 = 动态层，0 = 静态层）。`dynamic_cell()` 读它，
    /// 区域表据此跳过动态障碍（隧道只开静态墙）。
    /// 不能靠「当前值 vs 底图」推出来：动态障碍常常正好压在静态致死格上（隧道墙就是），
    /// 底图和当前值都是 255，差值为 0。
    std::vector<uint8_t> dynamic_mask_{};
    double resolution_{0.05};
    Vec2 origin_{};
    int width_{0};
    int height_{0};
    std::vector<uint8_t> costs_{};
    /// 膨胀前的层数据快照：`inflate()` 每次都从这里重算，保证幂等
    /// （2026-11-03 审计 CM-1：原地膨胀会让可通行区越调越窄）。
    std::vector<uint8_t> base_costs_{};
    /// 快照是否有效。
    bool has_base_{false};
    /// 最近一次写入层的时间（纳秒），作为代价图版本。
    int64_t stamp_ns_{0};
    /// 内容版本号：每次写入 +1（含就地写格）。派生图靠它判断"内容变了没有"。
    uint64_t content_version_{0};
    /// 动态障碍的最长存活时间（纳秒），0 表示不过期。
    int64_t obstacle_timeout_ns_{500000000};
};

} // namespace nav
} // namespace diesel

#endif // DIESEL__NAV__COSTMAP_HPP_
