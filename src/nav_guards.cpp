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

#include "diesel/nav/nav_guards.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace diesel {
namespace nav {
namespace {

/// 把纳秒写成"xx.x ms"，日志与单测里都用它，避免各处各写一遍。
std::string ms_text(int64_t ns) {
    char buffer[32]{};
    std::snprintf(buffer, sizeof(buffer), "%.1f ms", static_cast<double>(ns) / 1e6);
    return std::string(buffer);
}

} // namespace

bool PoseGuard::allow(int64_t now_ns, std::string* reason) const {
    if (!has_odom_) {
        if (reason != nullptr) {
            *reason = "还没有收到 odom";
        }
        return false;
    }
    // 未来时间戳（时钟回跳/仿真重置）按"刚更新"处理：age 为负不当作超时。
    int64_t age = now_ns - last_odom_ns_;
    if (age < 0) {
        age = 0;
    }
    if (age > options_.pose_timeout_ns) {
        if (reason != nullptr) {
            *reason =
                "位姿超时 " + ms_text(age) + "（上限 " + ms_text(options_.pose_timeout_ns) + "）";
        }
        return false;
    }
    if (!options_.health_required) {
        return true;
    }
    if (!has_health_) {
        if (reason != nullptr) {
            *reason = "还没收到 localization/state（pose_valid 未知）";
        }
        return false;
    }
    if (!health_valid_) {
        if (reason != nullptr) {
            *reason = "定位报告 pose_valid=false";
        }
        return false;
    }
    int64_t health_age = now_ns - last_health_ns_;
    if (health_age < 0) {
        health_age = 0;
    }
    if (health_age > options_.health_timeout_ns) {
        if (reason != nullptr) {
            *reason = "定位健康消息超时 " + ms_text(health_age) + "（上限 " +
                      ms_text(options_.health_timeout_ns) + "）";
        }
        return false;
    }
    return true;
}

GoalVerdict GoalGuard::check(const std::string& frame_id, int64_t stamp_ns, int64_t now_ns,
                             std::string* reason) const {
    // 帧名空等于"没说自己在哪个系"：没法校验，按错帧处理，别赌。
    if (frame_id != options_.map_frame) {
        if (reason != nullptr) {
            *reason = "目标坐标系是 \"" + frame_id + "\"，只接受 \"" + options_.map_frame + "\"";
        }
        return GoalVerdict::kRejectFrame;
    }
    if (stamp_ns <= 0) {
        // RViz 等工具可能不带时间戳；接了但记一条，便于事后查"这条目标到底多旧"。
        if (reason != nullptr) {
            *reason = "目标没带时间戳，按刚收到处理";
        }
        return GoalVerdict::kAcceptUnknownStamp;
    }
    int64_t age = now_ns - stamp_ns;
    if (age < 0) {
        age = 0;
    }
    if (age > options_.max_age_ns) {
        if (reason != nullptr) {
            *reason = "目标过旧 " + ms_text(age) + "（上限 " + ms_text(options_.max_age_ns) + "）";
        }
        return GoalVerdict::kRejectStale;
    }
    return GoalVerdict::kAccept;
}

bool sanitize_dynamic_obstacle(double centroid_x, double centroid_y, double size_x, double size_y,
                               const DynamicObstacleOptions& options, DynamicObstacle* out) {
    if (out == nullptr) {
        return false;
    }
    if (!std::isfinite(centroid_x) || !std::isfinite(centroid_y) || !std::isfinite(size_x) ||
        !std::isfinite(size_y)) {
        return false;
    }
    if (size_x < 0.0 || size_y < 0.0) {
        return false;
    }
    const double half = 0.5 * std::max(size_x, size_y);
    const double raw_radius = half > 0.0 ? half : options.default_radius;
    // 半径非正（default_radius 配错）或上限配置非法 → 丢弃；超上限 → 截断到上限（2026-12-31 review
    // P2）。
    if (!(raw_radius > 0.0) || !(options.max_radius > 0.0)) {
        return false;
    }
    const double radius = std::min(raw_radius, options.max_radius);
    out->center = Vec2{centroid_x, centroid_y};
    out->radius = radius;
    out->stamp_ns = 0;
    return true;
}

} // namespace nav
} // namespace diesel