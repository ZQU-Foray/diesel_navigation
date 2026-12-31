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

// 位姿守卫 / 目标守卫的独立测试（集成审计 §5.2、§5.4 的回归）。

#include <cstdio>
#include <limits>
#include <string>

#include "diesel/nav/nav_guards.hpp"

namespace {

int g_failures = 0;

void check(bool condition, const char* what) {
    if (!condition) {
        std::printf("FAIL: %s\n", what);
        ++g_failures;
    }
}

constexpr int64_t kMs = 1'000'000;

void test_no_odom_blocks() {
    diesel::nav::PoseGuard guard;
    std::string reason;
    check(!guard.allow(1000 * kMs, &reason), "no odom -> blocked");
    check(reason.find("odom") != std::string::npos, "reason mentions odom");
}

void test_fresh_odom_allows() {
    diesel::nav::PoseGuard guard;
    guard.on_odom(1000 * kMs);
    check(guard.allow(1100 * kMs, nullptr), "fresh odom -> allowed");
    check(guard.has_odom(), "has_odom after one frame");
}

void test_stale_odom_blocks() {
    diesel::nav::PoseGuard guard; // 默认 250 ms
    guard.on_odom(1000 * kMs);
    std::string reason;
    check(!guard.allow(1400 * kMs, &reason), "stale odom -> blocked");
    check(reason.find("位姿超时") != std::string::npos, "reason says timeout");
}

void test_future_stamp_not_timeout() {
    diesel::nav::PoseGuard guard;
    guard.on_odom(2000 * kMs); // 时间戳在未来（时钟回跳 / 仿真重置）
    check(guard.allow(1000 * kMs, nullptr), "future stamp is not a timeout");
}

void test_health_required_blocks_without_health() {
    diesel::nav::PoseGuardOptions options;
    options.health_required = true;
    diesel::nav::PoseGuard guard;
    guard.configure(options);
    guard.on_odom(1000 * kMs);
    std::string reason;
    check(!guard.allow(1050 * kMs, &reason), "health missing -> blocked");
    check(reason.find("localization/state") != std::string::npos, "reason names the topic");
}

void test_health_invalid_blocks() {
    diesel::nav::PoseGuardOptions options;
    options.health_required = true;
    diesel::nav::PoseGuard guard;
    guard.configure(options);
    guard.on_odom(1000 * kMs);
    guard.on_health(false, 1000 * kMs);
    std::string reason;
    check(!guard.allow(1050 * kMs, &reason), "pose_valid=false -> blocked");
    check(reason.find("pose_valid") != std::string::npos, "reason says pose_valid");
}

void test_health_stale_blocks() {
    diesel::nav::PoseGuardOptions options;
    options.health_required = true;
    options.health_timeout_ns = 200 * kMs;
    diesel::nav::PoseGuard guard;
    guard.configure(options);
    guard.on_odom(2000 * kMs);
    guard.on_health(true, 1000 * kMs);
    std::string reason;
    check(!guard.allow(1300 * kMs, &reason), "stale health -> blocked");
    check(reason.find("健康消息超时") != std::string::npos, "reason says health timeout");
}

void test_health_valid_allows() {
    diesel::nav::PoseGuardOptions options;
    options.health_required = true;
    diesel::nav::PoseGuard guard;
    guard.configure(options);
    guard.on_odom(1000 * kMs);
    guard.on_health(true, 1000 * kMs);
    check(guard.allow(1100 * kMs, nullptr), "odom + pose_valid -> allowed");
}

void test_reset_clears() {
    diesel::nav::PoseGuard guard;
    guard.on_odom(1000 * kMs);
    guard.on_health(true, 1000 * kMs);
    guard.reset();
    check(!guard.has_odom(), "reset clears odom");
    check(!guard.has_health(), "reset clears health");
    check(!guard.allow(1000 * kMs, nullptr), "reset blocks control");
}

void test_goal_frame_checked() {
    diesel::nav::GoalGuard guard;
    std::string reason;
    check(guard.check("odom", 1000 * kMs, 1000 * kMs, &reason) ==
              diesel::nav::GoalVerdict::kRejectFrame,
          "odom frame rejected");
    check(reason.find("odom") != std::string::npos, "reason names the wrong frame");
    check(guard.check("", 1000 * kMs, 1000 * kMs, nullptr) ==
              diesel::nav::GoalVerdict::kRejectFrame,
          "empty frame rejected");
    check(guard.check("map", 1000 * kMs, 1010 * kMs, nullptr) == diesel::nav::GoalVerdict::kAccept,
          "map frame accepted");
}

void test_goal_stamp_checked() {
    diesel::nav::GoalGuard guard; // max_age 500 ms
    check(guard.check("map", 0, 1000 * kMs, nullptr) ==
              diesel::nav::GoalVerdict::kAcceptUnknownStamp,
          "zero stamp accepted with warning");
    std::string reason;
    check(guard.check("map", 1000 * kMs, 2000 * kMs, &reason) ==
              diesel::nav::GoalVerdict::kRejectStale,
          "10 s old goal rejected");
    check(reason.find("过旧") != std::string::npos, "reason says stale");
    check(guard.check("map", 2000 * kMs, 1000 * kMs, nullptr) == diesel::nav::GoalVerdict::kAccept,
          "future stamp accepted (clock skew)");
}

void test_goal_custom_frame() {
    diesel::nav::GoalGuardOptions options;
    options.map_frame = "arena";
    diesel::nav::GoalGuard guard;
    guard.configure(options);
    check(guard.check("map", 1000 * kMs, 1000 * kMs, nullptr) ==
              diesel::nav::GoalVerdict::kRejectFrame,
          "custom map frame rejects map");
    check(guard.check("arena", 1000 * kMs, 1000 * kMs, nullptr) ==
              diesel::nav::GoalVerdict::kAccept,
          "custom map frame accepts arena");
}

/// 动态障碍输入防护（2026-12-31 review P2）。
void test_dynamic_obstacle_validation() {
    using diesel::nav::DynamicObstacle;
    using diesel::nav::DynamicObstacleOptions;
    using diesel::nav::sanitize_dynamic_obstacle;
    const DynamicObstacleOptions options{};
    DynamicObstacle out;

    // 正常：0.6 × 0.4 m → 取长边一半 = 0.3 m。
    out = {};
    check(sanitize_dynamic_obstacle(1.0, 2.0, 0.6, 0.4, options, &out), "valid obstacle accepted");
    check(out.center.x == 1.0 && out.center.y == 2.0 && out.radius == 0.3,
          "valid obstacle center/radius filled");
    check(out.stamp_ns == 0, "sanitize leaves stamp_ns to caller");

    // 尺寸全 0（上游没给）→ 默认半径 0.1 m。
    out = {};
    check(sanitize_dynamic_obstacle(0.0, 0.0, 0.0, 0.0, options, &out) && out.radius == 0.1,
          "zero size uses default radius");

    // 半径正好等于上限 → 接受；略超 / 很大 → 截断到上限（不是丢弃；2026-12-31 review P2）。
    out = {};
    check(sanitize_dynamic_obstacle(0.0, 0.0, 2.0, 2.0, options, &out) && out.radius == 1.0,
          "radius at max accepted");
    out = {};
    check(sanitize_dynamic_obstacle(0.0, 0.0, 2.001, 2.001, options, &out) && out.radius == 1.0,
          "radius above max clamped to max");

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    check(!sanitize_dynamic_obstacle(nan, 0.0, 0.5, 0.5, options, &out), "NaN centroid x rejected");
    check(!sanitize_dynamic_obstacle(0.0, nan, 0.5, 0.5, options, &out), "NaN centroid y rejected");
    check(!sanitize_dynamic_obstacle(inf, 0.0, 0.5, 0.5, options, &out), "Inf centroid x rejected");
    check(!sanitize_dynamic_obstacle(0.0, -inf, 0.5, 0.5, options, &out),
          "Inf centroid y rejected");
    check(!sanitize_dynamic_obstacle(0.0, 0.0, nan, 0.5, options, &out), "NaN size x rejected");
    check(!sanitize_dynamic_obstacle(0.0, 0.0, 0.5, nan, options, &out), "NaN size y rejected");
    check(!sanitize_dynamic_obstacle(0.0, 0.0, 0.5, inf, options, &out), "Inf size y rejected");
    check(!sanitize_dynamic_obstacle(0.0, 0.0, -0.5, 0.5, options, &out),
          "negative size x rejected");
    check(!sanitize_dynamic_obstacle(0.0, 0.0, 0.5, -0.5, options, &out),
          "negative size y rejected");
    out = {};
    check(sanitize_dynamic_obstacle(0.0, 0.0, 1000.0, 1000.0, options, &out) && out.radius == 1.0,
          "huge size clamped to max");
    check(!sanitize_dynamic_obstacle(0.0, 0.0, 0.5, 0.5, options, nullptr), "null out rejected");
}

} // namespace

int main() {
    test_no_odom_blocks();
    test_fresh_odom_allows();
    test_stale_odom_blocks();
    test_future_stamp_not_timeout();
    test_health_required_blocks_without_health();
    test_health_invalid_blocks();
    test_health_stale_blocks();
    test_health_valid_allows();
    test_reset_clears();
    test_goal_frame_checked();
    test_goal_stamp_checked();
    test_goal_custom_frame();
    test_dynamic_obstacle_validation();

    if (g_failures != 0) {
        std::printf("%d test(s) failed\n", g_failures);
        return 1;
    }
    std::printf("ALL TESTS PASSED\n");
    return 0;
}