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

#ifndef DIESEL__NAV__ASTAR_PLANNER_HPP_
#define DIESEL__NAV__ASTAR_PLANNER_HPP_

#include <vector>

#include "diesel/nav/planner.hpp"

namespace diesel {
namespace nav {

/// A* 全局规划器参数。
struct AstarParams {
    /// 膨胀代价折算成行走代价的权重：代价 252 的格子视为 weigh 的 (1 + weight) 倍。
    double cost_weight{3.0};
    /// 偏好区（kCostPreferred）的行走权重：小于 1 表示"更想走这里"。
    double prefer_weight{0.5};
    /// 是否做视线捷径化（去掉"能直连却还绕一格"的锯齿点）。
    bool smooth{true};
    /// 单次规划最多展开的格子数上限（防御性上界）。可被 `PlanningOptions` 覆盖。
    int max_expansions{200000};
    /// 车身方块的**实测半宽**（米）：> 0 时按「旋转方壳」校验每条边和每段捷径。
    ///
    /// 0 表示关闭（只按格子致死判，等价于圆盘口径）——留这个开关是为了 A/B 对比。
    /// 为什么不直接调大 `cost_weight` 或膨胀半径：方壳在 45° 时的角点在
    /// `half × √2`（0.2965 → 0.419 m），拿圆盘顶会在"轴对齐能过、斜着过不去"的窄口
    /// 上给出矛盾结论（2026-12-02 实测：规划说能走、执行说被挡）。
    /// 直接带朝向判，才能同时表达"轴对齐能进、斜穿被挡"。
    double footprint_half_width{0.0};
    /// 方壳校验用的**固定航向**（弧度），只在 `footprint_yaw_auto == false` 时生效。
    ///
    /// 为什么需要：全向控制器平时**不转车头**（yaw 保持起步值），而按边方向判会给出
    /// 「车斜着摆才过得去」的路径；执行时车仍按原 yaw 走，方壳就卡在凸角上
    /// （2026-12-10：22 个任务卡在 (2.0,2.9)、距离柱角 0.43 m，正好是方壳对角）。
    /// `NavEngine` 每次规划前用当前位姿的 yaw 灌进来，让规划与执行同一把尺子。
    ///
    /// @note 以前用「负值 = 自动」的哨兵，结果 **-45° 这种合法航向被当成自动**
    ///       （2026-12-12 review P1），所以改成独立开关。
    double footprint_yaw{0.0};
    /// 方壳校验是否按**每条边的方向**取航向（旧行为）。
    ///
    /// 默认 true：单独用规划器时按边方向最保守；`NavEngine` 每次规划前会关掉它并灌 `pose.yaw`，
    /// 只有「斜航向兜底」那一次才重新打开。
    bool footprint_yaw_auto{true};
    /// 折线拐点的圆角半径（米）：纯追踪在尖角处会切内圈——593 方壳实测切进去 12 cm，
    /// 而方壳对角 0.419 m，一压就上柱角（2026-12-08，300 组随机任务的压墙点全在柱角）。
    /// 磨圆角之后控制器就没内圈可切了。0 = 不磨。
    ///
    /// **默认 0（关）**：2026-12-08 实测 0.30 m 圆角 —— 压墙任务数 78 → 78（没变），
    /// 撞墙帧 275 → 270，到达 78.0% → 75.3%。因为剩下那些压墙不是"切角"造成的，
    /// 而是"直线贴着凸角走 + 跟踪误差"，磨圆角救不了。留着接口，等控制器改好再看。
    double corner_radius{0.0};
};

/// A* 全局规划器：8 邻接、禁止斜穿犄角、视线捷径化。
///
/// 依据设计 §7：2027 赛季 3V3 战场 12 m × 8 m，0.05 m/格只有 240 × 160 格，
/// A* 足够；θ\* 留到实测显示"折线导致跟随抖动"时再换。
class AstarPlanner : public GlobalPlanner {
  public:
    AstarPlanner() = default;
    explicit AstarPlanner(const AstarParams& params) : params_(params) {
    }

    NavError plan(const CostmapView& map, const Pose2& start, const Pose2& goal,
                  const PlanningOptions& options, Path* out) override;

    /// 当前参数（测试与调参用）。
    const AstarParams& params() const {
        return params_;
    }

    /// 运行期设置方壳半宽（0 = 关闭方壳校验）。
    ///
    /// 由 `NavEngine` 每次规划前从 `Options::footprint_half_width` 灌进来，
    /// 保证「规划」与「执行」用的是同一把尺子。
    void set_footprint_half_width(double half_width) {
        params_.footprint_half_width = half_width > 0.0 ? half_width : 0.0;
    }

    /// 运行期设置方壳校验的固定航向（同时关掉「按边方向」）。任意弧度都合法，包括负值。
    void set_footprint_yaw(double yaw) {
        params_.footprint_yaw = yaw;
        params_.footprint_yaw_auto = false;
    }

    /// 运行期切换「按每条边方向取航向」（旧行为）。
    void set_footprint_auto_yaw(bool auto_yaw) {
        params_.footprint_yaw_auto = auto_yaw;
    }

  private:
    AstarParams params_{};

    // 复用的工作缓冲：每次 plan 只 resize / 重新填充，不再重新申请。
    // 原来每次规划要租约 500 KB（g_score + parent + closed），20 Hz 重规划会一直抖分配器
    // （审计 AS-7）。
    std::vector<double> g_score_{};
    std::vector<int> parent_{};
    std::vector<char> closed_{};
};

} // namespace nav
} // namespace diesel

#endif // DIESEL__NAV__ASTAR_PLANNER_HPP_
