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

// 固定回放：旧版墙角 −69° 起步（真地图 + 真参数 + 真区域表，50 ms 步长）。
//
// 2026-12-13/14 review P1/P2：Gazebo 里 `wall_segment` 从 (7.864769, 5.413761, −69.002°)
// 静止起步、终点 (10.975, 4.15)，旧版 0/3 到达（耗尽重规划、还磨过侧墙），
// 而同一段离线回放旧版也耗尽 3 次重规划；`e10e951`（脱困方向按车体系）之后
// 离线 7.85 s 到达、重规划 0 次。把这段回放固化成 CTest，不用等 Gazebo CI。
//
// 随机压测固定 0° 起步，覆盖不到这个航向；这条用例就是补这个洞。

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "diesel/nav/costmap.hpp"
#include "diesel/nav/grid_map.hpp"
#include "diesel/nav/nav_engine.hpp"
#include "diesel/nav/params.hpp"
#include "diesel/nav/regions.hpp"

#ifndef DIESEL_SOURCE_DIR
#error "DIESEL_SOURCE_DIR must be defined by the build (points at the repo root)"
#endif

namespace {

int g_failures = 0;

void check(bool condition, const char* what) {
    if (!condition) {
        std::printf("FAIL: %s\n", what);
        ++g_failures;
    }
}

constexpr double kPi = 3.14159265358979323846;

diesel::nav::Pose2 advance(diesel::nav::Pose2 pose, const diesel::nav::VelocityCommand& cmd,
                           double dt) {
    const double c = std::cos(pose.yaw);
    const double s = std::sin(pose.yaw);
    pose.x += (cmd.vx * c - cmd.vy * s) * dt;
    pose.y += (cmd.vx * s + cmd.vy * c) * dt;
    pose.yaw += cmd.omega * dt;
    return pose;
}

} // namespace

int main() {
    const std::string root = DIESEL_SOURCE_DIR;
    diesel::nav::NavParams params;
    diesel::nav::GridMap map;
    std::vector<diesel::nav::RectRegion> regions;
    std::string error;
    check(diesel::nav::load_params(root + "/config/shared.yaml", root + "/config/rmul_2027.yaml",
                                   &params, &error),
          "params load");
    check(map.load_from_yaml(root + "/maps/rmul_2027/rmul_2027.yaml", &error), "map load");
    check(diesel::nav::load_regions_file(root + "/config/rmul_2027.regions.txt", &regions, &error),
          "regions load");
    if (g_failures != 0) {
        std::printf("%d FAILURE(S)\n", g_failures);
        return 1;
    }

    // 旧版墙角起点/终点（Gazebo wall_segment 用例）
    for (double deg : {-69.0, 0.0, -90.0}) {
        diesel::nav::NavEngine engine(params.astar, params.pursuit);
        engine.options() = params.engine;
        engine.set_preferred_regions(regions);
        diesel::nav::Pose2 pose{7.864769253812082, 5.413761137920236, deg * kPi / 180.0};
        diesel::nav::NavGoal goal;
        goal.pose = diesel::nav::Pose2{10.975, 4.15, 0.0};
        const diesel::nav::NavError plan = engine.set_goal(map, goal, pose);
        check(plan == diesel::nav::NavError::kNone, "plan");
        int steps = 0;
        for (; plan == diesel::nav::NavError::kNone && steps < 800; ++steps) {
            diesel::nav::VelocityCommand cmd{};
            engine.step(map, pose, 0.05, &cmd);
            if (engine.status() == diesel::nav::NavStatus::kReached ||
                engine.status() == diesel::nav::NavStatus::kFailed) {
                break;
            }
            pose = advance(pose, cmd, 0.05);
        }
        std::printf("corner yaw=%.0f: reached=%d time=%.2fs replans=%d final=(%.2f, %.2f)\n", deg,
                    engine.status() == diesel::nav::NavStatus::kReached, steps * 0.05,
                    engine.replan_count(), pose.x, pose.y);
        check(engine.status() == diesel::nav::NavStatus::kReached, "reached");
        // 脱困方向修好前这条回放会耗尽 3 次重规划；修好后一次都不该重规划。
        check(engine.replan_count() == 0, "no replans");
    }

    // 斜穿柱角（2026-12-18 换随机种子跑出来的；fuzz seed 1 task 173 / seed 3 task 337）：
    // 路径是从当前位姿斜穿 (2.2, 2.7) 那个柱角——斜向是通的，但「只按前向 vx 的弧预演」
    // 会去看 +x 方向先撞柱 → 车被按在 factor 0.17 慢慢挪 → 每 2 s 停滞重规划 → 3 次耗尽。
    // 改成三轴预演（与 Nav2 RPP 的碰撞预演同口径）后 73 步到达、0 重规划。
    {
        diesel::nav::NavEngine engine(params.astar, params.pursuit);
        engine.options() = params.engine;
        engine.set_preferred_regions(regions);
        diesel::nav::Pose2 pose{1.400, 5.200, 0.0};
        diesel::nav::NavGoal goal;
        goal.pose = diesel::nav::Pose2{4.550, 0.900, 0.0};
        const diesel::nav::NavError plan = engine.set_goal(map, goal, pose);
        check(plan == diesel::nav::NavError::kNone, "oblique corner: plan");
        int steps = 0;
        for (; plan == diesel::nav::NavError::kNone && steps < 400; ++steps) {
            diesel::nav::VelocityCommand cmd{};
            engine.step(map, pose, 0.05, &cmd);
            if (engine.status() == diesel::nav::NavStatus::kReached ||
                engine.status() == diesel::nav::NavStatus::kFailed) {
                break;
            }
            pose = advance(pose, cmd, 0.05);
        }
        std::printf("oblique corner: reached=%d time=%.2fs replans=%d final=(%.2f, %.2f)\n",
                    engine.status() == diesel::nav::NavStatus::kReached, steps * 0.05,
                    engine.replan_count(), pose.x, pose.y);
        check(engine.status() == diesel::nav::NavStatus::kReached, "oblique corner: reached");
        check(engine.replan_count() == 0, "oblique corner: no replans");
    }

    if (g_failures == 0) {
        std::printf("ALL TESTS PASSED\n");
        return 0;
    }
    std::printf("%d FAILURE(S)\n", g_failures);
    return 1;
}
