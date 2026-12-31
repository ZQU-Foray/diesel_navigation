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

#ifndef DIESEL__NAV__NAV_GUARDS_HPP_
#define DIESEL__NAV__NAV_GUARDS_HPP_

#include <cstdint>
#include <string>

#include "diesel/nav/types.hpp"

namespace diesel {
namespace nav {

/// 位姿守卫的配置。
struct PoseGuardOptions {
    /// odom 超过这个年龄就不许再闭环控制。默认 250 ms（20 Hz × 5 帧）。
    /// 取值依据：集成审计 §5.2「超时/失联/降级口径不统一」，决策侧同一口径也是 250 ms。
    int64_t pose_timeout_ns{250'000'000};
    /// 定位健康消息（localization/state）超过这个年龄就按"不知道"处理。
    /// 默认 500 ms：健康消息 50 Hz 发布，允许丢 25 帧。
    int64_t health_timeout_ns{500'000'000};
    /// 是否要求定位健康通道可用。`localization/state` 没接时为 false，
    /// 此时只靠 odom 新鲜度守门（退化为 v0 行为，但至少不会拿旧位姿跑）。
    bool health_required{false};
};

/// 位姿可用性守卫。
///
/// 把"位姿还能不能用"拆成三条**互相独立**的条件，任意一条不满足就不许进入闭环控制：
/// 1. 最近一次 odom 距今 ≤ `pose_timeout_ns`（没人喂数据就别跑）；
/// 2. 定位健康 `pose_valid` 为 true（`LocalizationState.msg` 里写明：这是导航/决策消费
///    pose 的**唯一放行条件**）；
/// 3. 健康消息本身距今 ≤ `health_timeout_ns`（健康通道断了也不能默认"还是好的"）。
///
/// 只做判断，不发数据、不持有时间源：`now_ns` 由调用方给，因此可以单测。
class PoseGuard {
  public:
    void configure(const PoseGuardOptions& options) noexcept {
        options_ = options;
    }

    const PoseGuardOptions& options() const noexcept {
        return options_;
    }

    /// 收到一帧 odom。`stamp_ns` 用消息自带的时刻（调用方把零时间戳换成"现在"）。
    void on_odom(int64_t stamp_ns) noexcept {
        last_odom_ns_ = stamp_ns;
        has_odom_ = true;
    }

    /// 收到一帧定位健康。`pose_valid=false` 时**立刻**失效，不等超时。
    void on_health(bool pose_valid, int64_t stamp_ns) noexcept {
        health_valid_ = pose_valid;
        last_health_ns_ = stamp_ns;
        has_health_ = true;
    }

    /// 掉线/恢复时清空，避免拿上一次会话的数据当"还新鲜"。
    void reset() noexcept {
        has_odom_ = false;
        has_health_ = false;
        health_valid_ = false;
        last_odom_ns_ = 0;
        last_health_ns_ = 0;
    }

    /// 是否已经收到过 odom（没收到时 `allow()` 也返回 false，这里只用于日志措辞）。
    bool has_odom() const noexcept {
        return has_odom_;
    }

    /// 是否已经收到过定位健康。
    bool has_health() const noexcept {
        return has_health_;
    }

    /// 当前是否允许进入闭环控制。
    /// @param now_ns 当前时刻（纳秒）。
    /// @param[out] reason 不允许时写明"哪一条"不满足，可传 nullptr。
    /// @return 允许返回 true。
    bool allow(int64_t now_ns, std::string* reason) const;

  private:
    PoseGuardOptions options_{};
    int64_t last_odom_ns_{0};
    int64_t last_health_ns_{0};
    bool has_odom_{false};
    bool has_health_{false};
    bool health_valid_{false};
};

/// 目标守卫的判定结果。
enum class GoalVerdict {
    /// 坐标系与时间戳都可信。
    kAccept,
    /// 坐标系对，但消息没带时间戳（只能按"刚收到"处理，记一条警告）。
    kAcceptUnknownStamp,
    /// 坐标系不是约定的地图系。
    kRejectFrame,
    /// 目标比 `max_age_ns` 更旧（积压/回放的目标）。
    kRejectStale,
};

/// 目标守卫的配置。
struct GoalGuardOptions {
    /// 目标必须在这个坐标系里。默认 `map`（本仓的规划地图系，见 README）。
    std::string map_frame{"map"};
    /// 目标时间戳的最大年龄，默认 500 ms。
    int64_t max_age_ns{500'000'000};
};

/// 目标合法性守卫：按坐标系与时间戳判断这条 `goal_pose` 该不该接。
///
/// 背景（集成审计 §5.2、§5.4）：`frame_id:"odom"` 的目标曾被 60/60 全部接受并按
/// 地图系执行；`stamp=0` 与 10 s 前的目标也照样跟踪。坐标系一错，规划出来的线
/// 就是"另一张地图上的线"，比撞墙更难查。
class GoalGuard {
  public:
    void configure(const GoalGuardOptions& options) noexcept {
        options_ = options;
    }

    const GoalGuardOptions& options() const noexcept {
        return options_;
    }

    /// 判断一条目标。
    /// @param frame_id 消息里的 `header.frame_id`。
    /// @param stamp_ns 消息里的 `header.stamp`（零表示"没带时间戳"）。
    /// @param now_ns 收到这条目标的时刻。
    /// @param[out] reason 被拒绝或降级时的原因，可传 nullptr。
    GoalVerdict check(const std::string& frame_id, int64_t stamp_ns, int64_t now_ns,
                      std::string* reason) const;

  private:
    GoalGuardOptions options_{};
};

/// 动态障碍几何的输入防护选项（2026-12-31 review P2）。
struct DynamicObstacleOptions {
    /// 上游没给尺寸（size 为 0）时的等效半径，默认 0.1 m。
    double default_radius{0.1};
    /// 等效半径上限，默认 1.0 m：哨兵半宽 0.297 m、RMUL 隧道最窄 0.74 m；再大的「障碍」
    /// 会把整段通道封死，说明上游数据异常。**超过时按上限截断，不是整条丢弃**
    /// （2026-12-31 review P2：`diesel_localization` 的消息契约并不保证 size 不超过上限，
    /// 不能因为一条大 cluster 就把障碍整条忽略；截断后仍保留「这里有东西」）。
    double max_radius{1.0};
};

/// 把上游给的一条动态障碍原始几何（圆心 + 外包尺寸，单位 m）整理成代价图要盖的圆。
///
/// 以下情况丢弃（返回 false）：
/// - 圆心或尺寸不是有限数（NaN / Inf）；
/// - 尺寸为负（负边长）。
///
/// 尺寸全 0 时用 `options.default_radius`；等效半径超过 `options.max_radius` 时截断到上限。
/// 成功时填 `out->center` / `out->radius`，`out->stamp_ns` 由调用方填。
/// 圆心是否在地图上由调用方再判。
bool sanitize_dynamic_obstacle(double centroid_x, double centroid_y, double size_x, double size_y,
                               const DynamicObstacleOptions& options, DynamicObstacle* out);

} // namespace nav
} // namespace diesel

#endif // DIESEL__NAV__NAV_GUARDS_HPP_
