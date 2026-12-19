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

// 导航引擎测试：能不能真的走到终点、失败要带原因、偏离要重规划、停滞要重规划。

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "diesel/nav/costmap.hpp"
#include "diesel/nav/nav_engine.hpp"

namespace {

int g_failures = 0;

void check(bool condition, const char* what) {
    if (!condition) {
        std::printf("FAIL: %s\n", what);
        ++g_failures;
    }
}

constexpr int kW = 80;
constexpr int kH = 60;
constexpr double kRes = 0.05;
constexpr double kDt = 0.05;

diesel::nav::Costmap make_open_map() {
    diesel::nav::Costmap map;
    std::string error;
    map.init(kW, kH, kRes, diesel::nav::Vec2{0.0, 0.0}, &error);
    for (int iy = 0; iy < kH; ++iy) {
        for (int ix = 0; ix < kW; ++ix) {
            map.set_cost(ix, iy, diesel::nav::kCostFree);
        }
    }
    return map;
}

/// 用"指令速度 × dt"推演，直到到达或超步数。
struct DriveResult {
    diesel::nav::NavStatus status{diesel::nav::NavStatus::kIdle};
    double final_distance{0.0};
    int steps{0};
    diesel::nav::NavError error{diesel::nav::NavError::kNone};
};

DriveResult drive(diesel::nav::NavEngine* engine, const diesel::nav::CostmapView& map,
                  const diesel::nav::Pose2& start, const diesel::nav::Pose2& goal,
                  int max_steps = 4000) {
    DriveResult result;
    diesel::nav::NavGoal nav_goal;
    nav_goal.pose = goal;
    result.error = engine->set_goal(map, nav_goal, start);
    if (result.error != diesel::nav::NavError::kNone) {
        result.status = diesel::nav::NavStatus::kFailed;
        return result;
    }
    diesel::nav::Pose2 pose = start;
    int step = 0;
    for (; step < max_steps; ++step) {
        diesel::nav::VelocityCommand command{};
        const diesel::nav::NavError step_error = engine->step(map, pose, kDt, &command);
        if (engine->status() == diesel::nav::NavStatus::kFailed) {
            result.error = step_error;
            break;
        }
        pose.x += command.vx * kDt;
        pose.y += command.vy * kDt;
        pose.yaw += command.omega * kDt;
        if (engine->status() == diesel::nav::NavStatus::kReached) {
            break;
        }
    }
    result.steps = step;
    result.status = engine->status();
    result.final_distance = std::hypot(pose.x - goal.x, pose.y - goal.y);
    return result;
}

/// 走一条直线，必须真的到终点。
/// 区域表里的隧道不能被「方壳预演」判死（2026-12-08 回归）。
///
/// 当天真 bug：`arc_free_factor` 与 `local_clearance` 读的是**原始图**，而区域表只作用在
/// 派生图 `safe_`/`guard_` 上。于是隧道那一段在原始图里仍是实心黑墙——车一进洞口就被判
/// 「前方压墙」，逐帧先退再跟，重规划三次耗尽（真图上表现为 x≈2.95 原地罚站约 10 秒）。
///
/// 这里造一堵整墙 + 一条只由区域表开出来的隧道：车必须穿过去。
/// 谁把预演改回读原始图，这条会立刻红。
void test_tunnel_region_is_not_dead() {
    diesel::nav::Costmap map = make_open_map();
    // 竖墙：x ∈ [2.00, 2.60]，整列致死
    for (int ix = 40; ix <= 52; ++ix) {
        for (int iy = 0; iy < kH; ++iy) {
            map.set_cost(ix, iy, diesel::nav::kCostLethal);
        }
    }
    // 隧道：y ∈ [2.15, 2.95]，靠区域表 force_open 打开
    diesel::nav::RectRegion tunnel;
    tunnel.force_open = true;
    tunnel.x0 = 1.90;
    tunnel.y0 = 1.90;
    tunnel.x1 = 2.70;
    tunnel.y1 = 3.20;

    diesel::nav::NavEngine engine;
    engine.set_preferred_regions(std::vector<diesel::nav::RectRegion>{tunnel});
    const DriveResult r = drive(&engine, map, diesel::nav::Pose2{0.50, 2.55, 0.0},
                                diesel::nav::Pose2{3.50, 2.55, 0.0});
    check(r.status == diesel::nav::NavStatus::kReached,
          "engine: 走区域表开出来的隧道能到（预演不能用原始图判死）");
    check(r.final_distance <= 0.15, "engine: 穿隧道后终点误差在容差内");
}

/// 窄区接管：同一条隧道，打开 gate_align 后必须真的接管，并整车穿过去。
void test_gate_align_takes_over_tunnel() {
    diesel::nav::Costmap map = make_open_map();
    for (int ix = 40; ix <= 52; ++ix) {
        for (int iy = 0; iy < kH; ++iy) {
            map.set_cost(ix, iy, diesel::nav::kCostLethal);
        }
    }
    diesel::nav::RectRegion tunnel;
    tunnel.force_open = true;
    tunnel.x0 = 1.90;
    tunnel.y0 = 1.90;
    tunnel.x1 = 2.70;
    tunnel.y1 = 3.20;

    diesel::nav::NavEngine engine;
    engine.options().gate_align = true;
    engine.set_preferred_regions(std::vector<diesel::nav::RectRegion>{tunnel});

    diesel::nav::NavGoal goal;
    goal.pose = diesel::nav::Pose2{3.50, 2.55, 0.0};
    goal.xy_tolerance = 0.20;
    // 起点故意横向偏 0.15 m：接管后要先拉到轴线上。
    diesel::nav::Pose2 pose{0.50, 2.70, 0.0};
    check(engine.set_goal(map, goal, pose) == diesel::nav::NavError::kNone, "gate: set_goal ok");

    bool took_over = false;
    bool arrived = false;
    int steps = 0;
    for (int i = 0; i < 4000; ++i) {
        steps = i;
        diesel::nav::VelocityCommand cmd{};
        engine.step(map, pose, kDt, &cmd);
        if (engine.gate_active()) {
            took_over = true;
        }
        if (engine.status() == diesel::nav::NavStatus::kFailed) {
            break;
        }
        pose.x += cmd.vx * kDt;
        pose.y += cmd.vy * kDt;
        pose.yaw += cmd.omega * kDt;
        if (engine.status() == diesel::nav::NavStatus::kReached) {
            arrived = true;
            break;
        }
    }
    check(took_over, "gate: 接近隧道时应接管");
    check(arrived, "gate: 接管后仍应到达");
    if (!arrived) {
        std::printf("DEBUG gate: pos=(%.3f,%.3f,%.3f) status=%d err=%d steps=%d\n", pose.x, pose.y,
                    pose.yaw, static_cast<int>(engine.status()),
                    static_cast<int>(engine.last_error()), steps);
    }
}

void test_reaches_goal() {
    const diesel::nav::Costmap map = make_open_map();
    diesel::nav::NavEngine engine;
    const DriveResult r =
        drive(&engine, map, diesel::nav::Pose2{0.5, 0.5, 0.0}, diesel::nav::Pose2{3.5, 2.5, 0.0});
    check(r.status == diesel::nav::NavStatus::kReached, "engine: reaches the goal");
    check(r.final_distance <= 0.15, "engine: final distance within tolerance");
    check(engine.replan_count() == 0, "engine: no replan needed on a clear straight run");
}

/// 目标在致死格里：规划就该失败，且状态是 kFailed。
void test_goal_in_lethal_fails() {
    diesel::nav::Costmap map = make_open_map();
    map.set_cost(40, 30, diesel::nav::kCostLethal);
    map.set_cost(41, 30, diesel::nav::kCostLethal);
    map.set_cost(40, 31, diesel::nav::kCostLethal);
    map.set_cost(41, 31, diesel::nav::kCostLethal);

    diesel::nav::NavEngine engine;
    diesel::nav::NavGoal goal;
    goal.pose = diesel::nav::Pose2{2.025, 1.525, 0.0}; // 正好落在 (40,30) 格心
    const diesel::nav::NavError error =
        engine.set_goal(map, goal, diesel::nav::Pose2{0.5, 0.5, 0.0});
    check(error != diesel::nav::NavError::kNone, "engine: lethal goal rejected");
    check(engine.status() == diesel::nav::NavStatus::kFailed, "engine: status becomes failed");
}

/// 被强行挪到远离路径的地方，必须触发重规划并仍然到点。
void test_deviation_triggers_replan() {
    const diesel::nav::Costmap map = make_open_map();
    diesel::nav::NavEngine engine;
    diesel::nav::NavGoal goal;
    goal.pose = diesel::nav::Pose2{3.5, 0.5, 0.0};
    check(engine.set_goal(map, goal, diesel::nav::Pose2{0.5, 0.5, 0.0}) ==
              diesel::nav::NavError::kNone,
          "deviation: plan ok");

    // 先正常走几步，再把位姿"瞬移"到离路径 1.5 m 的地方（模拟被人推开）。
    diesel::nav::Pose2 pose{0.5, 0.5, 0.0};
    for (int i = 0; i < 10; ++i) {
        diesel::nav::VelocityCommand command{};
        engine.step(map, pose, kDt, &command);
        pose.x += command.vx * kDt;
        pose.y += command.vy * kDt;
    }
    pose.y += 1.5;

    diesel::nav::VelocityCommand command{};
    engine.step(map, pose, kDt, &command);
    check(engine.replan_count() >= 1, "deviation: replanned after being pushed away");

    bool arrived = false;
    for (int i = 0; i < 4000; ++i) {
        diesel::nav::VelocityCommand step_command{};
        if (engine.step(map, pose, kDt, &step_command) != diesel::nav::NavError::kNone &&
            engine.status() == diesel::nav::NavStatus::kFailed) {
            break;
        }
        pose.x += step_command.vx * kDt;
        pose.y += step_command.vy * kDt;
        if (engine.status() == diesel::nav::NavStatus::kReached) {
            arrived = true;
            break;
        }
    }
    check(arrived, "deviation: still reaches the goal after replanning");
}

/// 没设目标就 step：必须报非法输入，不能瞎走。
void test_step_without_goal() {
    const diesel::nav::Costmap map = make_open_map();
    diesel::nav::NavEngine engine;
    diesel::nav::VelocityCommand command{1.0, 1.0, 0.0};
    const diesel::nav::NavError error =
        engine.step(map, diesel::nav::Pose2{0.5, 0.5, 0.0}, kDt, &command);
    check(error == diesel::nav::NavError::kInvalidInput, "engine: step before goal is invalid");
    check(command.vx == 0.0 && command.vy == 0.0, "engine: invalid step outputs zero");
}

/// 到达之后继续 step：保持零速、状态不跳。
void test_hold_after_reached() {
    const diesel::nav::Costmap map = make_open_map();
    diesel::nav::NavEngine engine;
    const DriveResult r =
        drive(&engine, map, diesel::nav::Pose2{0.5, 0.5, 0.0}, diesel::nav::Pose2{1.5, 0.5, 0.0});
    check(r.status == diesel::nav::NavStatus::kReached, "hold: reached first");
    diesel::nav::VelocityCommand command{1.0, 1.0, 0.0};
    engine.step(map, diesel::nav::Pose2{1.5, 0.5, 0.0}, kDt, &command);
    check(command.vx == 0.0 && command.vy == 0.0, "hold: zero command after reached");
    check(engine.status() == diesel::nav::NavStatus::kReached, "hold: status stays reached");
}

/// 过窄口：全程不许压到致死格，且最近距离要够（防切角撞墙）。
void test_gap_passage_keeps_clearance() {
    diesel::nav::Costmap map;
    std::string error;
    check(map.init(kW, kH, kRes, diesel::nav::Vec2{0.0, 0.0}, &error), "gap: init");
    for (int iy = 0; iy < kH; ++iy) {
        for (int ix = 0; ix < kW; ++ix) {
            map.set_cost(ix, iy, diesel::nav::kCostFree);
        }
    }
    // 竖墙 x∈[1.9,2.1]，y<1.6 是墙，上面留 1.4 m 的口
    for (int iy = 0; iy < kH; ++iy) {
        for (int ix = 0; ix < kW; ++ix) {
            const double x = 0.025 + 0.05 * ix;
            const double y = 0.025 + 0.05 * iy;
            if (x >= 1.9 && x <= 2.1 && y < 1.6) {
                map.set_cost(ix, iy, diesel::nav::kCostLethal);
            }
        }
    }

    diesel::nav::NavEngine engine;
    diesel::nav::NavGoal goal;
    goal.pose = diesel::nav::Pose2{3.4, 1.0, 0.0};
    check(engine.set_goal(map, goal, diesel::nav::Pose2{0.5, 0.5, 0.0}) ==
              diesel::nav::NavError::kNone,
          "gap: plan ok");

    diesel::nav::Pose2 pose{0.5, 0.5, 0.0};
    int hits = 0;
    // 方壳压墙帧：车心离墙 3 cm 以内时中心判定看不见，但 593 mm 的车壳已经蹭上了。
    // 输出安全阀（`engine.safety_filter`）就是为了把这一类压到 0。
    int hull_hits = 0;
    double min_clear = 1e9;
    for (int step = 0; step < 4000; ++step) {
        diesel::nav::VelocityCommand command{};
        engine.step(map, pose, kDt, &command);
        pose.x += command.vx * kDt;
        pose.y += command.vy * kDt;
        pose.yaw += command.omega * kDt;
        const int ix = static_cast<int>(std::floor(pose.x / kRes));
        const int iy = static_cast<int>(std::floor(pose.y / kRes));
        if (map.cost_at(ix, iy) == diesel::nav::kCostLethal) {
            ++hits;
        }
        {
            // 半宽用实测车体（593 mm / 2），不带余量：只判"真压上"。
            const double half = 0.2965;
            const double cy = std::cos(pose.yaw);
            const double sy = std::sin(pose.yaw);
            for (int gy = 0; gy < kH; ++gy) {
                for (int gx = 0; gx < kW; ++gx) {
                    if (map.cost_at(gx, gy) != diesel::nav::kCostLethal) {
                        continue;
                    }
                    const double wx = 0.025 + kRes * gx;
                    const double wy = 0.025 + kRes * gy;
                    const double ddx = wx - pose.x;
                    const double ddy = wy - pose.y;
                    const double lx = cy * ddx + sy * ddy;
                    const double ly = -sy * ddx + cy * ddy;
                    if (std::fabs(lx) <= half && std::fabs(ly) <= half) {
                        ++hull_hits;
                    }
                }
            }
        }
        for (int dy = -8; dy <= 8; ++dy) {
            for (int dx = -8; dx <= 8; ++dx) {
                if (map.cost_at(ix + dx, iy + dy) == diesel::nav::kCostLethal) {
                    const double cx = 0.025 + kRes * (ix + dx);
                    const double cy = 0.025 + kRes * (iy + dy);
                    min_clear = std::min(min_clear, std::hypot(pose.x - cx, pose.y - cy));
                }
            }
        }
        if (engine.status() == diesel::nav::NavStatus::kReached) {
            break;
        }
    }
    check(engine.status() == diesel::nav::NavStatus::kReached, "gap: reaches through the gap");
    check(hits == 0, "gap: never steps onto a lethal cell");
    check(hull_hits == 0, "gap: the 593 mm hull never clips a wall");
    // 护栏半径是自适应的：正常 0.6×半径（0.15 m），车已经贴得比这更近时会退，
    // 但地板是 0.4×半径（0.10 m）。所以这里断言"不低于 0.4×半径"。
    check(min_clear >= 0.095, "gap: keeps a floor of 0.4 x robot radius");
}

/// 目标容差比控制器停车容差还小时，也必须真的到得了（原来会卡在"几乎到"）。
void test_tight_goal_tolerance() {
    const diesel::nav::Costmap map = make_open_map();
    diesel::nav::NavEngine engine;
    diesel::nav::NavGoal goal;
    goal.pose = diesel::nav::Pose2{2.5, 1.5, 0.0};
    goal.xy_tolerance = 0.08;

    diesel::nav::Pose2 pose{0.5, 0.5, 0.0};
    check(engine.set_goal(map, goal, pose) == diesel::nav::NavError::kNone, "tight: plan ok");
    bool arrived = false;
    for (int step = 0; step < 4000; ++step) {
        diesel::nav::VelocityCommand command{};
        if (engine.step(map, pose, kDt, &command) != diesel::nav::NavError::kNone &&
            engine.status() == diesel::nav::NavStatus::kFailed) {
            break;
        }
        pose.x += command.vx * kDt;
        pose.y += command.vy * kDt;
        if (engine.status() == diesel::nav::NavStatus::kReached) {
            arrived = true;
            break;
        }
    }
    check(arrived, "tight: reaches with an 8 cm tolerance");
}

/// reset() 不能把构造时给的参数丢掉（否则行为会被悄悄改回默认值）。
void test_reset_keeps_params() {
    diesel::nav::AstarParams planner_params;
    planner_params.smooth = false; // 关掉平滑：路径点数明显更多，能当指纹用
    diesel::nav::NavEngine engine(planner_params, diesel::nav::PursuitParams{});

    const diesel::nav::Costmap map = make_open_map();
    diesel::nav::NavGoal goal;
    goal.pose = diesel::nav::Pose2{3.5, 2.5, 0.0};
    check(engine.set_goal(map, goal, diesel::nav::Pose2{0.5, 0.5, 0.0}) ==
              diesel::nav::NavError::kNone,
          "reset: first plan ok");
    const size_t first_points = engine.path().size();

    engine.reset();
    check(engine.set_goal(map, goal, diesel::nav::Pose2{0.5, 0.5, 0.0}) ==
              diesel::nav::NavError::kNone,
          "reset: second plan ok");
    check(engine.path().size() == first_points, "reset: planner params survive reset");
}

/// 非法输入不许谎报成功：dt<=0、NaN 位姿都要返回 kInvalidInput。
void test_rejects_invalid_input() {
    const diesel::nav::Costmap map = make_open_map();
    diesel::nav::NavEngine engine;
    diesel::nav::NavGoal goal;
    goal.pose = diesel::nav::Pose2{2.0, 1.0, 0.0};
    check(engine.set_goal(map, goal, diesel::nav::Pose2{0.5, 0.5, 0.0}) ==
              diesel::nav::NavError::kNone,
          "invalid: plan ok");

    diesel::nav::VelocityCommand command{};
    check(engine.step(map, diesel::nav::Pose2{0.5, 0.5, 0.0}, 0.0, &command) ==
              diesel::nav::NavError::kInvalidInput,
          "invalid: dt == 0 rejected");
    check(command.vx == 0.0 && command.vy == 0.0, "invalid: zero output on bad dt");
    check(engine.status() == diesel::nav::NavStatus::kFollowing, "invalid: state not corrupted");

    const double nan = std::nan("");
    check(engine.step(map, diesel::nav::Pose2{nan, 0.5, 0.0}, kDt, &command) ==
              diesel::nav::NavError::kInvalidInput,
          "invalid: NaN pose rejected");
    check(engine.status() != diesel::nav::NavStatus::kReached,
          "invalid: NaN pose is not 'reached'");
}

/// 原点非零的地图：路径必须与真实的墙对齐。
/// 这个 bug 之前一直躲着，就是因为所有测试地图的 origin 都是 (0,0)
/// （2026-11-07：真图 origin=(-0.4,-0.4)，安全图用了 (0,0)，整张布局偏 0.4 m，路径穿墙）。
void test_nonzero_origin_alignment() {
    diesel::nav::Costmap map;
    std::string error;
    const diesel::nav::Vec2 origin{-2.0, -3.0};
    check(map.init(kW, kH, kRes, origin, &error), "origin: init");

    // 全自由，再在中间立一道竖墙（世界坐标 x ∈ [-0.05, 0.05]）
    for (int iy = 0; iy < kH; ++iy) {
        for (int ix = 0; ix < kW; ++ix) {
            map.set_cost(ix, iy, diesel::nav::kCostFree);
        }
    }
    for (int iy = 0; iy < kH; ++iy) {
        for (int ix = 0; ix < kW; ++ix) {
            diesel::nav::Vec2 world{};
            if (!map.grid_to_world(ix, iy, &world)) {
                continue;
            }
            if (world.x >= -0.05 && world.x <= 0.05 && world.y < -1.0) {
                map.set_cost(ix, iy, diesel::nav::kCostLethal);
            }
        }
    }

    // 起点在墙左、终点在墙右；墙从 y=-3 立到 y=-1，只有上方能绕。
    diesel::nav::NavEngine engine;
    diesel::nav::NavGoal goal;
    goal.pose = diesel::nav::Pose2{1.0, -2.0, 0.0};
    const diesel::nav::Pose2 start{-1.0, -2.0, 0.0};
    check(engine.set_goal(map, goal, start) == diesel::nav::NavError::kNone, "origin: plan ok");

    // 逐段采样，确认没有一步踩在致死格上。
    int crossings = 0;
    const auto& path = engine.path();
    for (size_t i = 0; i + 1 < path.size(); ++i) {
        const double length = std::hypot(path[i + 1].x - path[i].x, path[i + 1].y - path[i].y);
        const int samples = std::max(2, static_cast<int>(length / (kRes * 0.5)));
        for (int k = 0; k <= samples; ++k) {
            const double t = static_cast<double>(k) / samples;
            const diesel::nav::Vec2 p{path[i].x + (path[i + 1].x - path[i].x) * t,
                                      path[i].y + (path[i + 1].y - path[i].y) * t};
            int ix = 0;
            int iy = 0;
            if (!map.world_to_grid(p, &ix, &iy)) {
                continue;
            }
            if (map.cost_at(ix, iy) == diesel::nav::kCostLethal) {
                ++crossings;
            }
        }
    }
    check(crossings == 0, "origin: path never crosses a wall on a shifted map");
}

/// 沿指令弧看**车身方块**：撞墙前要提前停，而不是贴上去。
///
/// 旧的检查只把指令投影 0.15 s（0.9 m/s 下 0.13 m）、只看一个点、只按圆盘护栏；
/// 现在推演 0.6 s（约 0.54 m）并按 593 方壳的 9 个点判。差别就是"提前 0.4 m 收脚"。
void test_arc_collision_stops_before_wall() {
    diesel::nav::Costmap map = make_open_map();
    const int wall_ix = static_cast<int>(2.00 / kRes);
    for (int iy = 0; iy < kH; ++iy) {
        map.set_cost(wall_ix, iy, diesel::nav::kCostLethal);
        map.set_cost(wall_ix + 1, iy, diesel::nav::kCostLethal);
    }

    diesel::nav::NavEngine engine;
    diesel::nav::Path path;
    path.push_back(diesel::nav::Pose2{1.00, 1.50, 0.0});
    path.push_back(diesel::nav::Pose2{3.50, 1.50, 0.0}); // 这条线是故意穿墙的
    engine.set_external_path(path);

    diesel::nav::Pose2 pose{1.00, 1.50, 0.0};
    const double half = engine.options().robot_radius;
    const double touch_x = 2.00 - half; // 车身前缘碰到墙的位置
    for (int i = 0; i < 400; ++i) {
        diesel::nav::VelocityCommand cmd{};
        engine.step(map, pose, kDt, &cmd);
        pose.x += cmd.vx * std::cos(pose.yaw) * kDt;
        pose.y += cmd.vx * std::sin(pose.yaw) * kDt;
        pose.yaw += cmd.omega * kDt;
        if (pose.x > touch_x) {
            break;
        }
    }
    check(pose.x < touch_x, "arc: stops before the footprint touches the wall");
    check(pose.x > 1.20, "arc: actually approached the wall (not frozen at start)");
}

/// 从洞口**同侧**进出不能触发接管（2026-12-11 review P1）。
///
/// 原来的判据是「段的端点落在区域内就算横穿」，于是折返、贴着洞口绕圈都会接管，
/// 车被带过另一端再也回不来（对方实测 35 s 内接管 10 次仍未到达）。
/// 现在要求「从一侧竖边进、再从另一侧竖边出」。
void test_gate_ignores_same_side_excursion() {
    diesel::nav::Costmap map = make_open_map();
    for (int ix = 40; ix <= 52; ++ix) {
        for (int iy = 0; iy < kH; ++iy) {
            map.set_cost(ix, iy, diesel::nav::kCostLethal);
        }
    }
    diesel::nav::RectRegion tunnel;
    tunnel.force_open = true;
    tunnel.x0 = 1.90;
    tunnel.y0 = 1.90;
    tunnel.x1 = 2.70;
    tunnel.y1 = 3.20;

    diesel::nav::NavEngine engine;
    engine.options().gate_align = true;
    engine.set_preferred_regions(std::vector<diesel::nav::RectRegion>{tunnel});

    // 外部给一条「进洞口又原路退回来」的线：进的是左边、出的还是左边。
    diesel::nav::Path path;
    path.push_back(diesel::nav::Pose2{1.20, 2.55, 0.0});
    path.push_back(diesel::nav::Pose2{2.30, 2.55, 0.0});
    path.push_back(diesel::nav::Pose2{1.20, 2.55, 0.0});
    path.push_back(diesel::nav::Pose2{0.60, 2.55, 0.0});
    engine.set_external_path(path);

    diesel::nav::Pose2 pose{1.20, 2.55, 0.0};
    for (int i = 0; i < 60; ++i) {
        diesel::nav::VelocityCommand cmd{};
        engine.step(map, pose, kDt, &cmd);
        pose.x += cmd.vx * kDt;
        pose.y += cmd.vy * kDt;
    }
    check(engine.gate_start_count() == 0, "gate: 同侧进出不应触发接管");
}

/// 规划之后地图同尺寸更新（动态障碍就这么进来），安全阀必须看到新图（2026-12-11 review P0）。
///
/// 原来的重建条件只比宽高：宽高没变就沿用旧 `safe_`，于是对新增障碍视而不见
/// ——对方实测车身与障碍重叠 7 帧。
void test_guard_sees_same_size_map_update() {
    diesel::nav::Costmap map = make_open_map();
    diesel::nav::NavEngine engine;
    diesel::nav::NavGoal goal;
    goal.pose = diesel::nav::Pose2{3.40, 1.50, 0.0};
    check(engine.set_goal(map, goal, diesel::nav::Pose2{0.50, 1.50, 0.0}) ==
              diesel::nav::NavError::kNone,
          "guard: plan ok");

    // 同一尺寸的新图：在车前方 0.5 m 处横一堵墙（初始化会推进版本戳）。
    diesel::nav::Costmap updated;
    std::string error;
    check(updated.init(kW, kH, kRes, diesel::nav::Vec2{0.0, 0.0}, &error), "guard: init");
    for (int iy = 0; iy < kH; ++iy) {
        for (int ix = 0; ix < kW; ++ix) {
            updated.set_cost(ix, iy, diesel::nav::kCostFree);
        }
    }
    for (int iy = 0; iy < kH; ++iy) {
        for (int ix = 38; ix <= 42; ++ix) {
            updated.set_cost(ix, iy, diesel::nav::kCostLethal);
        }
    }
    check(updated.stamp_ns() != map.stamp_ns(), "guard: 两张图版本戳不同");

    diesel::nav::Pose2 pose{1.00, 1.50, 0.0};
    const double wall_x = 0.025 + 0.05 * 38.0; // 墙的第一列中心
    for (int i = 0; i < 80; ++i) {
        diesel::nav::VelocityCommand cmd{};
        engine.step(updated, pose, kDt, &cmd);
        pose.x += cmd.vx * kDt;
        pose.y += cmd.vy * kDt;
        pose.yaw += cmd.omega * kDt;
    }
    // 半宽 0.2965：车身前缘最多到 x=1.00+... 总之不能越过墙的第一列。
    check(pose.x < wall_x - 0.15, "guard: 新图里的障碍把人挡住了（没有沿用旧图）");
}

/// 斜航向起步不该把窄区排除掉（2026-12-11 review P1）。
///
/// 整条路径按「起始航向」判方壳时，45° 起步的方壳包围盒是 0.838 m，比 0.74 m 的洞还宽，
/// 规划于是直接绕行；同一批位姿在 0° 起步时能直穿。修法是「本来就该穿洞但没穿」时
/// 再按边方向规划一次，取那条穿洞的路（窄区接管会在洞口前把车摆正）。
void test_oblique_start_still_takes_tunnel() {
    diesel::nav::Costmap map = make_open_map();
    // 墙 x∈[2.0, 2.6]、y∈[0, 2.0] 整片致死，靠区域表在 y∈[0.4, 1.14] 开一个 0.74 m 的洞。
    for (int ix = 40; ix <= 51; ++ix) {
        for (int iy = 0; iy <= 39; ++iy) {
            map.set_cost(ix, iy, diesel::nav::kCostLethal);
        }
    }
    diesel::nav::RectRegion tunnel;
    tunnel.force_open = true;
    tunnel.x0 = 1.90;
    tunnel.y0 = 0.40;
    tunnel.x1 = 2.70;
    tunnel.y1 = 1.14;

    diesel::nav::NavEngine engine;
    engine.options().gate_align = true;
    engine.options().footprint_half_width = 0.2965; // 打开方壳校验（默认是关的）
    engine.options().footprint_margin = 0.03;
    engine.options().footprint_margin_strict = 0.05;
    engine.set_preferred_regions(std::vector<diesel::nav::RectRegion>{tunnel});

    diesel::nav::NavGoal goal;
    goal.pose = diesel::nav::Pose2{3.40, 0.77, 0.0};
    // 45° 起步：方壳包围盒 0.838 m，按起始航向判就过不去 0.74 m 的洞。
    check(
        engine.set_goal(map, goal, diesel::nav::Pose2{0.60, 0.77, 3.14159265358979323846 / 4.0}) ==
            diesel::nav::NavError::kNone,
        "oblique: plan ok");
    check(engine.gate_oblique_retry_count() > 0, "oblique: 触发了按边方向的重规划");

    // 判「穿洞」要按线段看：视线捷径之后整条路可能只有两个点，洞里没有顶点。
    bool through = false;
    const diesel::nav::Path& path = engine.path();
    for (size_t i = 1; i < path.size(); ++i) {
        const auto& a = path[i - 1];
        const auto& b = path[i];
        if (std::min(a.y, b.y) < tunnel.y0 - 0.05 || std::max(a.y, b.y) > tunnel.y1 + 0.05) {
            continue;
        }
        if ((a.x < tunnel.x0 && b.x > tunnel.x1) || (a.x > tunnel.x1 && b.x < tunnel.x0)) {
            through = true;
        }
    }
    if (!through) {
        std::printf("DEBUG oblique: pts=%zu retries=%d\n", path.size(),
                    engine.gate_oblique_retry_count());
        for (const auto& p : path) {
            std::printf("  (%.3f, %.3f)\n", p.x, p.y);
        }
    }
    check(through, "oblique: 路径从洞里穿过去了（没有绕行）");
}

/// 就地 `set_cost()` 改图（时间戳不变）也必须被安全阀看到（2026-12-12 review P0）。
///
/// 上一版只比 `stamp_ns()`，而就地写格不推进时间戳：规划后原地加一堵墙，
/// 安全阀继续用旧安全图，车心照样开过墙（对方实测走到 x=3.267 m 而墙在 x=1.90）。
/// 现在比 `content_version()`——任何一次写入都会推进。
void test_guard_sees_inplace_map_update() {
    diesel::nav::Costmap map = make_open_map();
    diesel::nav::NavEngine engine;
    diesel::nav::NavGoal goal;
    goal.pose = diesel::nav::Pose2{3.40, 1.50, 0.0};
    check(engine.set_goal(map, goal, diesel::nav::Pose2{0.50, 1.50, 0.0}) ==
              diesel::nav::NavError::kNone,
          "inplace: plan ok");
    const uint64_t version_before = map.content_version();
    const int64_t stamp_before = map.stamp_ns();

    // **就地**加墙：不重新 init、不碰静止层，所以时间戳不变。
    for (int iy = 0; iy < kH; ++iy) {
        for (int ix = 38; ix <= 42; ++ix) {
            map.set_cost(ix, iy, diesel::nav::kCostLethal);
        }
    }
    check(map.stamp_ns() == stamp_before, "inplace: 时间戳确实没变（复现前提）");
    check(map.content_version() != version_before, "inplace: 内容版本号变了");

    diesel::nav::Pose2 pose{1.00, 1.50, 0.0};
    const double wall_x = 0.025 + 0.05 * 38.0;
    for (int i = 0; i < 80; ++i) {
        diesel::nav::VelocityCommand cmd{};
        engine.step(map, pose, kDt, &cmd);
        pose.x += cmd.vx * kDt;
        pose.y += cmd.vy * kDt;
    }
    check(pose.x < wall_x - 0.15, "inplace: 就地加的墙把人挡住了");
}

/// 负航向是**合法航向**，不能被当成「按边方向」的哨兵（2026-12-12 review P1）。
///
/// 老实现用 `footprint_yaw < 0` 表示自动，于是 -45° 起步会被静默当成自动航向。
/// 现在用独立开关：固定 -45° 时方壳包围盒 0.838 m，过不去 0.74 m 的洞，必须绕行。
void test_negative_yaw_is_honoured() {
    diesel::nav::Costmap map = make_open_map();
    for (int ix = 40; ix <= 51; ++ix) {
        for (int iy = 0; iy <= 39; ++iy) {
            map.set_cost(ix, iy, diesel::nav::kCostLethal);
        }
    }
    diesel::nav::RectRegion tunnel;
    tunnel.force_open = true;
    tunnel.x0 = 1.90;
    tunnel.y0 = 0.40;
    tunnel.x1 = 2.70;
    tunnel.y1 = 1.14;

    diesel::nav::AstarParams params;
    params.footprint_half_width = 0.2965;
    params.footprint_yaw_auto = false;                    // 固定航向
    params.footprint_yaw = -3.14159265358979323846 / 4.0; // -45°
    diesel::nav::AstarPlanner planner{params};
    diesel::nav::PlanningOptions options;
    diesel::nav::Path direct;
    const diesel::nav::NavError err =
        planner.plan(map, diesel::nav::Pose2{0.60, 0.77, 0.0}, diesel::nav::Pose2{3.40, 0.77, 0.0},
                     options, &direct);
    bool crossed = false;
    for (size_t i = 1; i < direct.size(); ++i) {
        const auto& a = direct[i - 1];
        const auto& b = direct[i];
        if ((a.x < tunnel.x0 && b.x > tunnel.x1) || (a.x > tunnel.x1 && b.x < tunnel.x0)) {
            crossed = true;
        }
    }
    // -45° 方壳过不去 0.74 m 的洞：要么找不到路，要么绕行，总之不能从洞里直穿。
    check(err != diesel::nav::NavError::kNone || !crossed, "-45° 被当成真航向来判（不是自动航向）");
}

/// 隧道是唯一通路时，斜航向兜底要能救回来（2026-12-12 review P1）。
///
/// 墙一直延伸到地图边缘，45° 起步按起始航向规划直接 kNoPath；只有按边方向重规划
/// 才能找到穿洞路线。老实现只在**规划成功**时才做兜底，这种情况救不回来。
void test_oblique_retry_when_only_path_is_tunnel() {
    diesel::nav::Costmap map = make_open_map();
    for (int ix = 40; ix <= 51; ++ix) {
        for (int iy = 0; iy < kH; ++iy) {
            map.set_cost(ix, iy, diesel::nav::kCostLethal);
        }
    }
    diesel::nav::RectRegion tunnel;
    tunnel.force_open = true;
    tunnel.x0 = 1.90;
    tunnel.y0 = 0.40;
    tunnel.x1 = 2.70;
    tunnel.y1 = 1.14;

    diesel::nav::NavEngine engine;
    engine.options().gate_align = true;
    engine.options().footprint_half_width = 0.2965;
    engine.options().footprint_margin = 0.03;
    engine.options().footprint_margin_strict = 0.05;
    engine.set_preferred_regions(std::vector<diesel::nav::RectRegion>{tunnel});

    diesel::nav::NavGoal goal;
    goal.pose = diesel::nav::Pose2{3.40, 0.77, 0.0};
    const diesel::nav::NavError err =
        engine.set_goal(map, goal, diesel::nav::Pose2{0.60, 0.77, 3.14159265358979323846 / 4.0});
    check(err == diesel::nav::NavError::kNone, "oblique-only: 45° 起步也能规划出来");
    check(engine.gate_oblique_retry_count() > 0, "oblique-only: 走了按边方向的兜底");
}

/// 两张**不同**的图，写入次数一样，内容版本也必须不同（2026-12-13 review P0）。
///
/// 版本号低 32 位只是写入次数：两张 100×60 的图各写 6001 次会撞成同一个值，
/// 引擎以为"地图没变"、沿用旧安全图，车会直接开过墙。
void test_content_version_distinguishes_instances() {
    diesel::nav::Costmap a;
    diesel::nav::Costmap b;
    std::string error;
    check(a.init(40, 30, kRes, diesel::nav::Vec2{0.0, 0.0}, &error), "version: init a");
    check(b.init(40, 30, kRes, diesel::nav::Vec2{0.0, 0.0}, &error), "version: init b");
    // 两边写同样多次数，内容不同（b 在 x∈[1.4,1.6] 写一堵墙）。
    for (int iy = 0; iy < 30; ++iy) {
        for (int ix = 0; ix < 40; ++ix) {
            a.set_cost(ix, iy, diesel::nav::kCostFree);
            const bool wall = (ix >= 28 && ix <= 32);
            b.set_cost(ix, iy, wall ? diesel::nav::kCostLethal : diesel::nav::kCostFree);
        }
    }
    check(a.content_version() != b.content_version(), "version: 两张图的版本号必须不同");
}

/// 动态障碍传空集合后必须清掉（2026-12-13 review P1）。
///
/// `stamp_obstacles()` 原来在末尾 `save_base()`，把障碍烤进了基线，
/// 之后传空集合直接 return，原位置的 255 永远清不掉。
void test_obstacles_clear_on_empty_set() {
    diesel::nav::Costmap map = make_open_map();
    diesel::nav::DynamicObstacle obstacle;
    obstacle.center = diesel::nav::Vec2{2.00, 1.50};
    obstacle.radius = 0.30;
    obstacle.stamp_ns = 0; // 0 = 不过期
    map.stamp_obstacles(std::vector<diesel::nav::DynamicObstacle>{obstacle});
    int ix = 0;
    int iy = 0;
    map.world_to_grid(diesel::nav::Vec2{2.00, 1.50}, &ix, &iy);
    check(map.cost_at(ix, iy) == diesel::nav::kCostLethal, "obstacle: 障碍写进去了");
    map.stamp_obstacles({});
    check(map.cost_at(ix, iy) != diesel::nav::kCostLethal, "obstacle: 空集合后障碍被清掉");
}

/// 地图原点变了（宽高/分辨率不变）派生图必须重建（2026-12-13 review P0）。
///
/// 只比宽高和分辨率时，原点挪 0.5 m 派生图仍按旧原点解释世界坐标，
/// world→grid 整体错位，车会直接压进墙里。
void test_origin_change_rebuilds_derived_maps() {
    diesel::nav::Costmap map = make_open_map();
    diesel::nav::NavEngine engine;
    diesel::nav::NavGoal goal;
    goal.pose = diesel::nav::Pose2{3.40, 1.50, 0.0};
    check(engine.set_goal(map, goal, diesel::nav::Pose2{0.50, 1.50, 0.0}) ==
              diesel::nav::NavError::kNone,
          "origin: plan ok");

    // 同样宽高/分辨率，原点挪到 (-0.5, 0)，墙放在世界系 x∈[1.4,1.6]。
    diesel::nav::Costmap shifted;
    std::string error;
    check(shifted.init(kW, kH, kRes, diesel::nav::Vec2{-0.50, 0.0}, &error), "origin: init");
    for (int iy = 0; iy < kH; ++iy) {
        for (int ix = 0; ix < kW; ++ix) {
            shifted.set_cost(ix, iy, diesel::nav::kCostFree);
        }
    }
    for (int iy = 0; iy < kH; ++iy) {
        for (int ix = 38; ix <= 41; ++ix) {
            shifted.set_cost(ix, iy, diesel::nav::kCostLethal);
        }
    }

    diesel::nav::Pose2 pose{1.00, 1.50, 0.0};
    double worst_x = pose.x;
    for (int i = 0; i < 80; ++i) {
        diesel::nav::VelocityCommand cmd{};
        engine.step(shifted, pose, kDt, &cmd);
        pose.x += cmd.vx * kDt;
        pose.y += cmd.vy * kDt;
        worst_x = std::max(worst_x, pose.x);
    }
    // shifted 图里 ix=38 → 世界 x = -0.5 + 38.5*0.05 = 1.425；车心越过 1.425-0.2965-0.03 就是压上。
    check(worst_x < 1.10, "origin: 原点改变后安全图跟着重建，车没压进墙");
}

/// 未知区也要挡住车壳（2026-12-13 review P1）。
///
/// `footprint_blocked` 原来只判 `kCostLethal`，外部路径穿过未知区时车体直接压进去。
void test_unknown_blocks_hull() {
    diesel::nav::Costmap map = make_open_map();
    for (int iy = 0; iy < kH; ++iy) {
        for (int ix = 32; ix <= 36; ++ix) { // x ≈ 1.625~1.825 的未知带
            map.set_cost(ix, iy, diesel::nav::kCostUnknown);
        }
    }
    diesel::nav::NavEngine engine;
    diesel::nav::Path path;
    path.push_back(diesel::nav::Pose2{0.80, 1.50, 0.0});
    path.push_back(diesel::nav::Pose2{3.50, 1.50, 0.0});
    engine.set_external_path(path);

    diesel::nav::Pose2 pose{1.00, 1.50, 0.0};
    for (int i = 0; i < 80; ++i) {
        diesel::nav::VelocityCommand cmd{};
        engine.step(map, pose, kDt, &cmd);
        pose.x += cmd.vx * kDt;
        pose.y += cmd.vy * kDt;
    }
    // 未知带左沿 x=1.625，车半宽 0.2965 → 车心不能越过 1.33。
    check(pose.x < 1.33, "unknown: 车没有压进未知区");
}

/// 从同一张图复制出来的两张副本，各写同样多次，也必须是不同版本（2026-12-14 review P0）。
///
/// 副本原来共用原件的实例号：`Costmap a=seed, b=seed` 后各写 300 次，
/// 版本号相同 → 引擎沿用旧安全图 → 车开过墙（对方实测重叠 6 帧）。
void test_copied_maps_get_distinct_versions() {
    diesel::nav::Costmap seed = make_open_map();
    diesel::nav::Costmap a = seed;
    diesel::nav::Costmap b = seed;
    for (int iy = 0; iy < kH; ++iy) {
        for (int ix = 38; ix <= 42; ++ix) {
            a.set_cost(ix, iy, diesel::nav::kCostFree);   // a 保持空
            b.set_cost(ix, iy, diesel::nav::kCostLethal); // b 加一堵墙（x≈1.90）
        }
    }
    check(a.content_version() != b.content_version(), "copy: 两张副本的版本号必须不同");

    diesel::nav::NavEngine engine;
    engine.options().footprint_half_width = 0.2965;
    engine.options().footprint_margin = 0.03;
    diesel::nav::NavGoal goal;
    goal.pose = diesel::nav::Pose2{3.40, 1.50, 0.0};
    check(engine.set_goal(a, goal, diesel::nav::Pose2{0.50, 1.50, 0.0}) ==
              diesel::nav::NavError::kNone,
          "copy: 用 a 规划成功");
    diesel::nav::Pose2 pose{1.00, 1.50, 0.0};
    double worst_x = pose.x;
    for (int i = 0; i < 80; ++i) {
        diesel::nav::VelocityCommand cmd{};
        engine.step(b, pose, kDt, &cmd);
        pose.x += cmd.vx * kDt;
        pose.y += cmd.vy * kDt;
        worst_x = std::max(worst_x, pose.x);
    }
    // 墙在 x=1.90，车心越过 1.90-0.2965-0.03≈1.57 就是压上
    check(worst_x < 1.57, "copy: 副本里新加的墙把人挡住了");
}

/// `content_version()` 返回 0 的视图（接口约定 0 = "无版本信息"，是合法返回值）。
class ZeroVersionMap : public diesel::nav::Costmap {
  public:
    uint64_t content_version() const override {
        return 0;
    }
};

ZeroVersionMap make_zero_version_open_map() {
    ZeroVersionMap map;
    std::string error;
    map.init(kW, kH, kRes, diesel::nav::Vec2{0.0, 0.0}, &error);
    for (int iy = 0; iy < kH; ++iy) {
        for (int ix = 0; ix < kW; ++ix) {
            map.set_cost(ix, iy, diesel::nav::kCostFree);
        }
    }
    return map;
}

/// 车壳（593 mm 方壳）有没有压到致死格——只判"真压上"，不带余量。
int hull_hits_on(const diesel::nav::CostmapView& map, const diesel::nav::Pose2& pose) {
    const double half = 0.2965;
    const double cy = std::cos(pose.yaw);
    const double sy = std::sin(pose.yaw);
    int hits = 0;
    for (int gy = 0; gy < map.height(); ++gy) {
        for (int gx = 0; gx < map.width(); ++gx) {
            if (map.cost_at(gx, gy) != diesel::nav::kCostLethal) {
                continue;
            }
            diesel::nav::Vec2 c{};
            if (!map.grid_to_world(gx, gy, &c)) {
                continue;
            }
            const double ddx = c.x - pose.x;
            const double ddy = c.y - pose.y;
            const double lx = cy * ddx + sy * ddy;
            const double ly = -sy * ddx + cy * ddy;
            if (std::fabs(lx) <= half && std::fabs(ly) <= half) {
                ++hits;
            }
        }
    }
    return hits;
}

/// 撤销区域表后，返回 0（"无版本信息"）的地图也必须重建安全图（2026-12-15 review P0）。
///
/// `safe_version_ = 0` 当哨兵会和合法版本 0 撞上：视图一直返回 0 → 永远判成"没变"，
/// 旧的开洞图继续生效，车直接穿过已经撤销的隧道。
void test_revoke_regions_before_takeover_zero_version() {
    ZeroVersionMap map = make_zero_version_open_map();
    for (int ix = 40; ix <= 52; ++ix) {
        for (int iy = 0; iy < kH; ++iy) {
            map.set_cost(ix, iy, diesel::nav::kCostLethal);
        }
    }
    diesel::nav::RectRegion tunnel;
    tunnel.force_open = true;
    tunnel.x0 = 1.90;
    tunnel.y0 = 1.90;
    tunnel.x1 = 2.70;
    tunnel.y1 = 3.20;

    diesel::nav::NavEngine engine;
    engine.options().gate_align = true;
    engine.set_preferred_regions(std::vector<diesel::nav::RectRegion>{tunnel});
    diesel::nav::NavGoal goal;
    goal.pose = diesel::nav::Pose2{3.50, 2.55, 0.0};
    goal.xy_tolerance = 0.20;
    diesel::nav::Pose2 pose{0.50, 2.70, 0.0};
    check(engine.set_goal(map, goal, pose) == diesel::nav::NavError::kNone,
          "revoke(zero): plan ok");

    engine.set_preferred_regions({}); // 规划后、接管前撤销
    int hits = 0;
    for (int i = 0; i < 1500; ++i) {
        diesel::nav::VelocityCommand cmd{};
        engine.step(map, pose, kDt, &cmd);
        if (engine.status() == diesel::nav::NavStatus::kFailed) {
            break;
        }
        pose.x += cmd.vx * kDt;
        pose.y += cmd.vy * kDt;
        pose.yaw += cmd.omega * kDt;
        hits += hull_hits_on(map, pose);
        if (engine.status() == diesel::nav::NavStatus::kReached) {
            break;
        }
    }
    check(hits == 0, "revoke(zero): 撤销区域后车壳不压墙");
}

/// `content_version()` 一直返回 0（"无版本信息"）的视图：内容变没变没法判断，
/// 按接口约定必须当"可能变了"——每次 `step()` 都重建安全图。
///
/// 只比版本号会把 0 == 0 判成"没变"，安全图永远停在第一版：规划后在原地加一堵墙，
/// 车直接开过去（和 2026-12-12 / 12-13 两次 review P0 同类，那次靠 content_version 修，
/// 这次是它退化成 0 的情况）。
void test_zero_version_view_sees_inplace_update() {
    ZeroVersionMap map = make_zero_version_open_map();
    diesel::nav::NavEngine engine;
    diesel::nav::NavGoal goal;
    goal.pose = diesel::nav::Pose2{3.40, 1.50, 0.0};
    check(engine.set_goal(map, goal, diesel::nav::Pose2{0.50, 1.50, 0.0}) ==
              diesel::nav::NavError::kNone,
          "zero-version: plan ok");

    for (int iy = 0; iy < kH; ++iy) {
        for (int ix = 38; ix <= 42; ++ix) {
            map.set_cost(ix, iy, diesel::nav::kCostLethal); // 视图版本号还是 0
        }
    }
    diesel::nav::Pose2 pose{1.00, 1.50, 0.0};
    const double wall_x = 0.025 + 0.05 * 38.0;
    for (int i = 0; i < 80; ++i) {
        diesel::nav::VelocityCommand cmd{};
        engine.step(map, pose, kDt, &cmd);
        pose.x += cmd.vx * kDt;
        pose.y += cmd.vy * kDt;
    }
    check(pose.x < wall_x - 0.15, "zero-version: 就地加的墙把人挡住了");
}

/// `astar.max_expansions` 这个预算旋钮必须真的生效。
///
/// `plan_once` 原来用默认构造的 `PlanningOptions options;`（max_expansions=120000），
/// 配置/参数里写的 200000 从来没被传下去——调小想限制重规划阻塞也没用（2026-12-18 独立审计）。
void test_planner_budget_comes_from_params() {
    diesel::nav::Costmap map = make_open_map();
    diesel::nav::AstarParams tiny;
    tiny.max_expansions = 1; // 只许展开 1 个节点：2.9 m 的路必然找不到
    diesel::nav::NavEngine limited{tiny, diesel::nav::PursuitParams{}};
    diesel::nav::NavGoal goal;
    goal.pose = diesel::nav::Pose2{3.40, 1.50, 0.0};
    const diesel::nav::NavError err =
        limited.set_goal(map, goal, diesel::nav::Pose2{0.50, 1.50, 0.0});
    check(err == diesel::nav::NavError::kNoPath,
          "budget: astar.max_expansions=1 必须让规划失败（预算要真的传下去）");
    // 同一张图用默认预算能过，证明失败不是图/目标的问题
    diesel::nav::NavEngine normal;
    check(normal.set_goal(map, goal, diesel::nav::Pose2{0.50, 1.50, 0.0}) ==
              diesel::nav::NavError::kNone,
          "budget: 默认预算能规划出来");
}

/// 到点那一下也不能一帧从 0.375 m/s 直接清零：`max_accel*dt` 的契约在引擎这一层也得守。
///
/// 审计 PC-3 只修了控制器内部的到点收速；引擎的 `reached()` 直接 `*out = 0`，绕过了它
/// （默认配置到点前 0.375 m/s，一步清零 = 7.5 m/s²，限幅 6.0）。
void test_reached_respects_accel_limit() {
    diesel::nav::Costmap map = make_open_map();
    diesel::nav::NavEngine engine;
    diesel::nav::NavGoal goal;
    goal.pose = diesel::nav::Pose2{2.40, 1.50, 0.0};
    check(engine.set_goal(map, goal, diesel::nav::Pose2{0.50, 1.50, 0.0}) ==
              diesel::nav::NavError::kNone,
          "stop-ramp: plan ok");
    const double limit = diesel::nav::PursuitParams{}.max_accel * kDt;
    diesel::nav::Pose2 pose{0.50, 1.50, 0.0};
    double prev = 0.0;
    bool arrived = false;
    for (int i = 0; i < 400; ++i) {
        diesel::nav::VelocityCommand cmd{};
        engine.step(map, pose, kDt, &cmd);
        const double speed = std::hypot(cmd.vx, cmd.vy);
        if (std::fabs(speed - prev) > limit + 1e-6) {
            check(false, "stop-ramp: 单步速度变化超过 max_accel*dt（到点瞬停？）");
            return;
        }
        prev = speed;
        if (engine.status() == diesel::nav::NavStatus::kReached) {
            arrived = true;
            break;
        }
        pose.x += cmd.vx * kDt;
        pose.y += cmd.vy * kDt;
        pose.yaw += cmd.omega * kDt;
    }
    check(arrived, "stop-ramp: 最终到达");
}

/// 窄区接管进行中撤销区域表：接管必须立刻作废，不能按旧轴线继续往墙里开（2026-12-15 review P0）。
void test_revoke_regions_during_gate_takeover() {
    diesel::nav::Costmap map = make_open_map();
    for (int ix = 40; ix <= 52; ++ix) {
        for (int iy = 0; iy < kH; ++iy) {
            map.set_cost(ix, iy, diesel::nav::kCostLethal);
        }
    }
    diesel::nav::RectRegion tunnel;
    tunnel.force_open = true;
    tunnel.x0 = 1.90;
    tunnel.y0 = 1.90;
    tunnel.x1 = 2.70;
    tunnel.y1 = 3.20;

    diesel::nav::NavEngine engine;
    engine.options().gate_align = true;
    engine.set_preferred_regions(std::vector<diesel::nav::RectRegion>{tunnel});
    diesel::nav::NavGoal goal;
    goal.pose = diesel::nav::Pose2{3.50, 2.55, 0.0};
    goal.xy_tolerance = 0.20;
    diesel::nav::Pose2 pose{0.50, 2.70, 0.0};
    check(engine.set_goal(map, goal, pose) == diesel::nav::NavError::kNone,
          "revoke(gate): plan ok");

    bool revoked = false;
    int hits = 0;
    for (int i = 0; i < 2000; ++i) {
        if (!revoked && engine.gate_active()) {
            engine.set_preferred_regions({});
            revoked = true;
        }
        diesel::nav::VelocityCommand cmd{};
        engine.step(map, pose, kDt, &cmd);
        if (engine.status() == diesel::nav::NavStatus::kFailed) {
            break;
        }
        pose.x += cmd.vx * kDt;
        pose.y += cmd.vy * kDt;
        pose.yaw += cmd.omega * kDt;
        hits += hull_hits_on(map, pose);
        if (engine.status() == diesel::nav::NavStatus::kReached) {
            break;
        }
    }
    check(revoked, "revoke(gate): 撤销前应该已经接管");
    check(hits == 0, "revoke(gate): 接管中撤销区域，车壳不压墙");
}

/// 隧道区域（`force_open`）只能打开静态墙，不能把盖在上面的动态障碍一起打开
/// （2026-12-11 review P0 后半：先写洞内障碍再开洞，障碍被抹掉、重叠 17 帧）。
void test_tunnel_region_keeps_dynamic_obstacles() {
    diesel::nav::Costmap map = make_open_map();
    for (int ix = 40; ix <= 52; ++ix) {
        for (int iy = 0; iy < kH; ++iy) {
            map.set_cost(ix, iy, diesel::nav::kCostLethal);
        }
    }
    diesel::nav::RectRegion tunnel;
    tunnel.force_open = true;
    tunnel.x0 = 1.90;
    tunnel.y0 = 1.90;
    tunnel.x1 = 2.70;
    tunnel.y1 = 3.20;
    diesel::nav::DynamicObstacle obstacle;
    obstacle.center = diesel::nav::Vec2{2.30, 2.55};
    obstacle.radius = 0.15;
    obstacle.stamp_ns = 0; // 不过期
    map.stamp_obstacles({obstacle});

    diesel::nav::NavEngine engine;
    engine.set_preferred_regions(std::vector<diesel::nav::RectRegion>{tunnel});
    diesel::nav::NavGoal goal;
    goal.pose = diesel::nav::Pose2{3.50, 2.55, 0.0};
    goal.xy_tolerance = 0.20;
    const diesel::nav::NavError err =
        engine.set_goal(map, goal, diesel::nav::Pose2{0.50, 2.70, 0.0});
    // 动态障碍横在 1.3 m 宽的洞里（左右各只剩 ~0.5 m），车壳过不去：
    // 开洞后它必须还在，规划应当失败；被抹掉的话这里会误报"能过"。
    check(err != diesel::nav::NavError::kNone,
          "tunnel: 洞内动态障碍必须保留（区域表不许把动态障碍一起打开）");
}

} // namespace

int main() {
    test_reaches_goal();
    test_goal_in_lethal_fails();
    test_deviation_triggers_replan();
    test_step_without_goal();
    test_hold_after_reached();
    test_gap_passage_keeps_clearance();
    test_tight_goal_tolerance();
    test_reset_keeps_params();
    test_rejects_invalid_input();
    test_nonzero_origin_alignment();
    test_arc_collision_stops_before_wall();
    test_tunnel_region_is_not_dead();
    test_gate_align_takes_over_tunnel();
    test_gate_ignores_same_side_excursion();
    test_guard_sees_same_size_map_update();
    test_oblique_start_still_takes_tunnel();
    test_guard_sees_inplace_map_update();
    test_negative_yaw_is_honoured();
    test_oblique_retry_when_only_path_is_tunnel();
    test_content_version_distinguishes_instances();
    test_obstacles_clear_on_empty_set();
    test_origin_change_rebuilds_derived_maps();
    test_unknown_blocks_hull();
    test_copied_maps_get_distinct_versions();
    test_revoke_regions_before_takeover_zero_version();
    test_zero_version_view_sees_inplace_update();
    test_planner_budget_comes_from_params();
    test_reached_respects_accel_limit();
    test_revoke_regions_during_gate_takeover();
    test_tunnel_region_keeps_dynamic_obstacles();

    if (g_failures == 0) {
        std::printf("ALL TESTS PASSED\n");
        return 0;
    }
    std::printf("%d FAILURE(S)\n", g_failures);
    return 1;
}
