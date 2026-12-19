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

#ifndef DIESEL__NAV__COMMAND_GUARD_HPP_
#define DIESEL__NAV__COMMAND_GUARD_HPP_

#include <cstdint>

namespace diesel {
namespace nav {

/// 指令失效守卫：决定"这一帧 `cmd_vel` 还能不能算数"（与 ROS、线程无关，时间由调用方按
/// 单调时钟纳秒给，方便单测）。
///
/// 两条规则：
/// 1. **指令刷新超时**：每次发布记 `deadline = now + dt + slack`；`poll()` 发现
///    `now > deadline` 且上一帧非零 → 要求发零速（2026-12-15 review P0 的看门狗）。
/// 2. **位姿断流**：最近一帧 odom 距今超过 `pose_timeout_s` → `poll()` **立刻**要求发零速，
///    不等下一次控制拍。2026-12-18 review P1：原来断流判断只在 `on_timer()` 里，
///    最低允许 2 Hz 时实测要 548–581 ms 才归零（20 Hz 也要 260–280 ms）。
///
/// 只在看门狗线程（`poll()`）和主线程（`on_odom()` / `on_publish()`）各调一次，
/// **线程安全由调用方负责**（`nav_node` 用同一把 `cmd_mutex_`）。
class CommandGuard {
  public:
    struct Config {
        /// odom 多久没更新就按"位姿失效"处理（秒）。250 ms 与 PR #4 `PoseGuard` 同口径。
        double pose_timeout_s{0.25};
        /// 指令 deadline 的抖动余量（秒）。
        double slack_s{0.01};
    };

    /// `poll()` 给出"该发零速"的原因（给日志用）。
    enum class Trigger {
        kNone = 0,
        kCommandTimeout, ///< 主循环太久没有刷新指令（被规划/回调堵住）
        kPoseTimeout,    ///< odom 断流（位姿不再可信）
    };

    void configure(const Config& config) noexcept {
        config_ = config;
    }

    /// 收到一帧 odom（单调时钟 ns）。
    void on_odom(int64_t now_ns) noexcept {
        last_odom_ns_ = now_ns;
        has_odom_ = true;
    }

    /// 发布了一帧指令：`dt` = 这一拍安全阀按它检查的间隔（秒）；`nonzero` = 指令是不是非零。
    void on_publish(int64_t now_ns, double dt, bool nonzero) noexcept {
        deadline_ns_ = now_ns + static_cast<int64_t>((dt + config_.slack_s) * 1e9);
        last_nonzero_ = nonzero;
    }

    /// 位姿是不是已经不可用（没收到过 odom 不算超时，只算"还没有位姿"）。
    bool pose_stale(int64_t now_ns) const noexcept {
        return has_odom_ &&
               now_ns - last_odom_ns_ > static_cast<int64_t>(config_.pose_timeout_s * 1e9);
    }

    /// 最近一帧 odom 距今多久（秒）；还没收到过返回 0（日志用）。
    double pose_age_s(int64_t now_ns) const noexcept {
        return has_odom_ ? static_cast<double>(now_ns - last_odom_ns_) / 1e9 : 0.0;
    }

    /// 看门狗轮询：返回该发零速的原因（`kNone` = 现在不用发）。
    ///
    /// 一次"超时事件"只要求一次零速：触发后清掉非零标记 / deadline，直到主循环
    /// 下一次 `on_publish()` 再重新计。
    Trigger poll(int64_t now_ns) noexcept {
        // 位姿断流优先：不能等下一拍（2 Hz 时最多要等 0.5 s）。
        if (pose_stale(now_ns)) {
            const bool need_zero = last_nonzero_;
            last_nonzero_ = false;
            deadline_ns_ = 0;
            return need_zero ? Trigger::kPoseTimeout : Trigger::kNone;
        }
        if (deadline_ns_ != 0 && now_ns > deadline_ns_) {
            deadline_ns_ = 0;
            if (last_nonzero_) {
                last_nonzero_ = false;
                return Trigger::kCommandTimeout;
            }
        }
        return Trigger::kNone;
    }

    /// 回到初始状态（测试 / 重启用）。
    void reset() noexcept {
        last_odom_ns_ = 0;
        has_odom_ = false;
        deadline_ns_ = 0;
        last_nonzero_ = false;
    }

  private:
    Config config_{};
    int64_t last_odom_ns_{0};
    bool has_odom_{false};
    int64_t deadline_ns_{0};
    bool last_nonzero_{false};
};

} // namespace nav
} // namespace diesel

#endif // DIESEL__NAV__COMMAND_GUARD_HPP_
