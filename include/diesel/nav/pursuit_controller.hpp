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

#ifndef DIESEL__NAV__PURSUIT_CONTROLLER_HPP_
#define DIESEL__NAV__PURSUIT_CONTROLLER_HPP_

#include "diesel/nav/controller.hpp"

namespace diesel {
namespace nav {

/// 纯追踪（全向底盘）参数。
///
/// 默认值口径：幅值与周期取自参考实机配置，**我方车体未标定，一律待实测**
/// （见 docs/nav_architecture.md §11）。
struct PursuitParams {
    /// 前视距离（米）：速度自适应时为上限，固定时为定值。
    double lookahead_min{0.35};
    double lookahead_max{2.0};
    /// 速度缩放的前视时间（秒）：前视 = clamp(v * t, min, max)。
    double lookahead_time{1.0};

    /// 平移速度上限（绝对值，两个轴同用）。
    double max_linear{2.5};
    /// 速度变化率上限（m/s²），用于限幅，防甩。
    double max_accel{6.0};

    /// 底盘是不是**差速**（非全向）：差速车没有横向自由度，指令里不许出现 `vy`。
    ///
    /// 打开后控制器把「想横着挪多少」折算成转向：横向越大，前向越慢
    /// （前向 = 速度 × cos 航向差，超过 90° 就不许再往前冲），同时给出 `omega`。
    /// 默认关闭——本仓原设计（含全部历史实测数字）都是全向底盘口径，关掉才不改变旧行为。
    /// `rmul_2027.yaml` 里按实车打开。
    bool differential_drive{false};

    /// 用 Stanley 控制器代替纯追踪（2026-12-02）。
    ///
    /// 纯追踪只看「前方一个点」，横向偏差要靠前视点慢慢拽回来；实测在拐角会切内圈 0.2~0.5 m。
    /// Stanley 显式分两项：**航向误差**（车头对不齐路径切线）+ **横向偏差**（车离线多远），
    /// 后者用 `atan(k·e/v)` 折算成转向，直道上也会主动往回走。
    /// @note 低速时 atan(k·e/v) 会发散，分母取 `max(v, stanley_speed_floor)`。
    bool stanley{false};
    /// 横向偏差的增益 k（米 → 弧度）。越大回流越急，太大在直道上会摆。
    double stanley_gain{0.8};
    /// 折算横向项时的速度下限（m/s）：越小越灵敏，太小会抖。
    double stanley_speed_floor{0.30};

    /// 起步先原地转向（差速车专用；照 nav2 RPP 的 rotate_to_heading）。
    ///
    /// 打开后：一条新路径刚开始跟时，如果车头与「车→前视点」的方向差超过
    /// `rotate_to_heading_min_angle`，就**只转不走**（vx=0），转进阈值以内再往前。
    /// 不这么做的话，差速车会一边转一边蹭，蹭出一个大弧——2026-12-02 实测在
    /// 掉头那次偏出 0.67 m，最后卡在内角。
    bool rotate_to_heading{false};
    /// 触发原地转向的最小航向差（弧度）。45° 是 nav2 RPP 的默认口径。
    double rotate_to_heading_min_angle{0.785};
    /// 原地转向时的角速度（rad/s）。
    double rotate_to_heading_omega{1.2};

    /// 贴墙降速（照 nav2 RPP 的 cost regulated scaling）。
    ///
    /// 车身净空小于 `cost_scaling_dist` 时线性降速，比例 = clamp(净空/该距离, 下限, 1)。
    /// 为什么要：窄缝里全速走，跟踪误差直接变成碰撞；2026-12-02 实测 0.9 m/s 进
    /// 0.82 m 的隧道，横向摆 ±0.1 m 就蹭墙。
    double cost_scaling_dist{0.60};
    /// 贴墙降速的下限比例（0.35 = 最多降到 35% 速度）。
    double cost_scaling_min_ratio{0.35};

    /// 到点减速：距终点该距离内开始线性降速。
    double approach_scaling_dist{1.0};
    /// 到点减速时的最低速度（米/秒）。
    double min_approach_speed{0.3};

    /// 曲率降速：曲率超过 min 开始降，超过 max 降到 reduction_ratio。
    double curvature_min{0.4};
    double curvature_max{0.7};
    double reduction_ratio_at_high_curvature{0.5};
    /// 拐角处的前视缩短比例：曲率到 `curvature_max` 时，前视缩到这个倍数。
    ///
    /// 为什么需要：前视越长，拐弯越贴内圈。2026-11-10 实测（**当时按 0.25 m 安全线**）：
    /// 纯追踪在左高地的两个角上切成 0.166 m，跟踪误差最大 0.241 m——比车体半宽还小。
    /// 缩到 0.35 倍后同一批任务跟踪误差 0.241 → 0.173 m。
    /// **注意**：它改善的是「跟随精度」，不直接提高「离墙距离」——后者靠 `robot_radius`
    /// 与 `inflation_span`。按实测车体 0.32 m 重跑，十组最大跟踪误差 0.185 m。
    double lookahead_corner_ratio{0.35};
    /// 前视下限与横向偏差的倍数：`L ≥ gain × 横向偏差`（默认 1.6）。
    ///
    /// 为什么：车离线 e、前视 L 时，前视点相对车头的偏角 ≈ atan(e / L)。
    /// L 太短（拐角会把前视压到 0.15 m）而 e 有 0.28 m 时，这个角接近 90°，
    /// `vx = v·cos(90°) ≈ 0`——车只会原地打转（2026-12-04 实测）。
    /// 1.6 倍时同样偏差只给 32°（cos 0.85），车会一边前进一边收敛。
    double lookahead_lateral_gain{1.6};

    /// 估计曲率时向前/向后看的距离（米）。
    double curvature_forward_dist{0.7};

    /// 停止容差（米）：距终点小于它时输出零速度。
    /// @note **不是到达判定**——到达由状态机按 `NavGoal::xy_tolerance` 判。
    double stop_tolerance{0.15};

    /// 到点后要不要把车头对到路径末端的朝向。
    /// 全向底盘默认 false（平移就够用）；要「到位后朝向也对」的场景再打开。
    /// @note 2026-11-03 审计 PC-4：文档提过 `omega` 与 `require_heading`，代码里却是零。
    ///       现在补上：打开后到点阶段输出 omega 而不是硬停。
    bool align_heading_at_goal{false};
    /// 到点对朝向时的角度增益（1/s）与角速度上限（rad/s）。
    double heading_gain{2.0};
    double max_omega{2.0};
    /// 朝向误差小于该值（弧度）算对齐。
    double heading_tolerance{0.05};
};

/// 纯追踪控制器：全向底盘，**默认**不做航向对齐，直接朝前视点平移。
/// 需要「到位后朝向也对齐」时把 `PursuitParams::align_heading_at_goal` 打开。
///
/// 契约（见 controller.hpp）：
/// - 有状态：记住上一次指令做变化率限幅，`reset()` 归零；
/// - 输出前一定限幅：幅值、变化率都限；
/// - 路径为空、`dt` 非正、位姿非法时返回 `kInvalidInput`，不动上次指令。
class PursuitController : public LocalController {
  public:
    PursuitController() = default;
    explicit PursuitController(const PursuitParams& params) : params_(params) {
    }

    NavError compute(const Pose2& pose, const Path& path, double dt, VelocityCommand* out) override;

    void reset() override;

    double stop_tolerance() const override {
        return params_.stop_tolerance;
    }

    /// 当前参数（调参与测试用）。
    const PursuitParams& params() const {
        return params_;
    }

    /// 运行时缩短前视距离的比例（0.2~1.0）。
    /// 用途：前方被挡时先缩短前视，让车"贴着拐角"走小弧线，而不是对着远处的点硬切角。
    void set_lookahead_scale(double scale);

    /// 引擎每个周期告知「车身离最近障碍多远」（米），用于贴墙降速。
    /// 不设时按无穷远处理（不影响旧行为）；`reset()` 会清回无穷远。
    void set_clearance(double clearance_m);

    /// 最近一次输出的速度缩放因子（0..1，可观测用）。
    double last_scale() const {
        return last_scale_;
    }

  private:
    /// Stanley 控制：显式同时修正航向与横向偏差（差速车：vy 恒 0）。
    NavError compute_stanley(const Pose2& pose, const Path& path, double dt, VelocityCommand* out);
    PursuitParams params_{};
    double lookahead_scale_{1.0};
    VelocityCommand last_command_{};
    double last_scale_{1.0};
    bool has_last_{false};
    /// 车身净空（米）；引擎每周期更新。
    double clearance_{1.0e9};
    /// 是否还欠一次「起步原地转向」：reset() 时置 true，转进阈值后清掉。
    bool rotate_pending_{true};
    /// 车在路径上的弧长进度（米）；-1 = 还没定位过。
    /// 只许往前推进，投影窗口靠它收窄，避免弯道旁"跳段"导致前视点来回翻。
    double progress_s_{-1.0};
};

} // namespace nav
} // namespace diesel

#endif // DIESEL__NAV__PURSUIT_CONTROLLER_HPP_
