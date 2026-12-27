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

// 纯追踪控制器测试：直线跟踪收敛、幅值限幅、变化率限幅、到点归零、非法输入。

#include <cmath>
#include <cstdio>

#include "diesel/nav/pursuit_controller.hpp"

namespace {

int g_failures = 0;

void check(bool condition, const char* what) {
    if (!condition) {
        std::printf("FAIL: %s\n", what);
        ++g_failures;
    }
}

diesel::nav::Path make_straight_path() {
    diesel::nav::Path path;
    for (int i = 0; i <= 40; ++i) {
        path.push_back(diesel::nav::Pose2{0.05 * i, 0.0, 0.0});
    }
    return path;
}

/// 用一个假的积分器推演：位姿按指令前进 dt，看能不能贴到路径上。
void test_tracking_converges() {
    diesel::nav::PursuitController controller;
    const diesel::nav::Path path = make_straight_path();
    // 起点偏离路径 0.5 m
    diesel::nav::Pose2 pose{0.2, 0.5, 0.0};
    const double dt = 0.05;
    for (int step = 0; step < 400; ++step) {
        diesel::nav::VelocityCommand command;
        const auto error = controller.compute(pose, path, dt, &command);
        check(error == diesel::nav::NavError::kNone, "tracking: compute ok");
        pose.x += command.vx * dt;
        pose.y += command.vy * dt;
        if (std::fabs(pose.y) < 0.01 && pose.x > 1.0) {
            break;
        }
    }
    check(std::fabs(pose.y) < 0.05, "tracking: converges onto the path");
    check(pose.x > 1.0, "tracking: makes progress along the path");
}

void test_limits() {
    diesel::nav::PursuitParams params;
    params.max_linear = 1.0;
    params.max_accel = 2.0;
    diesel::nav::PursuitController controller(params);
    const diesel::nav::Path path = make_straight_path();
    diesel::nav::Pose2 pose{0.1, 0.1, 0.0};
    const double dt = 0.1;
    diesel::nav::VelocityCommand previous{};
    for (int step = 0; step < 50; ++step) {
        diesel::nav::VelocityCommand command;
        check(controller.compute(pose, path, dt, &command) == diesel::nav::NavError::kNone,
              "limits: ok");
        check(std::hypot(command.vx, command.vy) <= params.max_linear + 1e-9,
              "limits: magnitude capped");
        const double delta = std::hypot(command.vx - previous.vx, command.vy - previous.vy);
        check(delta <= params.max_accel * dt + 1e-9, "limits: rate capped");
        previous = command;
        pose.x += command.vx * dt;
        pose.y += command.vy * dt;
    }
}

void test_goal_zero() {
    diesel::nav::PursuitController controller;
    const diesel::nav::Path path = make_straight_path();
    const diesel::nav::Vec2 goal{path.back().x, path.back().y};
    const diesel::nav::Pose2 pose{goal.x + 0.05, goal.y, 0.0}; // 在容差内
    diesel::nav::VelocityCommand command{1.0, 1.0, 0.0};
    check(controller.compute(pose, path, 0.05, &command) == diesel::nav::NavError::kNone,
          "goal: ok");
    check(std::fabs(command.vx) < 1e-12 && std::fabs(command.vy) < 1e-12, "goal: zero velocity");
}

void test_invalid_inputs() {
    diesel::nav::PursuitController controller;
    diesel::nav::VelocityCommand command;
    diesel::nav::Path empty;
    check(controller.compute(diesel::nav::Pose2{}, empty, 0.05, &command) ==
              diesel::nav::NavError::kInvalidInput,
          "invalid: empty path");
    const diesel::nav::Path path = make_straight_path();
    check(controller.compute(diesel::nav::Pose2{}, path, 0.0, &command) ==
              diesel::nav::NavError::kInvalidInput,
          "invalid: dt must be positive");
    check(controller.compute(diesel::nav::Pose2{}, path, 0.05, nullptr) ==
              diesel::nav::NavError::kInvalidInput,
          "invalid: null out");
}

void test_reset_clears_state() {
    diesel::nav::PursuitController controller;
    const diesel::nav::Path path = make_straight_path();
    diesel::nav::VelocityCommand command;
    controller.compute(diesel::nav::Pose2{0.1, 0.0, 0.0}, path, 0.05, &command);
    controller.reset();
    // reset 之后第一帧不受变化率限幅约束：可以立刻给出较大的期望速度
    diesel::nav::PursuitController fresh;
    diesel::nav::VelocityCommand a;
    diesel::nav::VelocityCommand b;
    controller.compute(diesel::nav::Pose2{0.1, 0.0, 0.0}, path, 0.05, &a);
    fresh.compute(diesel::nav::Pose2{0.1, 0.0, 0.0}, path, 0.05, &b);
    check(std::fabs(a.vx - b.vx) < 1e-9, "reset: behaves like a fresh controller");
}

// ---- 以下是 2026-11-03 审计（PC-1 / PC-2 / PC-3）补的回归测试 ----
// 原来的用例都从 path[0] 出发、只走一两步，正好绕开了"车已前进"这一段。

/// PC-1：20 m 直线，车必须真的走到终点，且全程不许报错、不许倒车。
void test_reaches_goal_on_long_straight() {
    diesel::nav::Path path;
    for (int i = 0; i <= 200; ++i) {
        path.push_back(diesel::nav::Pose2{0.1 * i, 0.0, 0.0});
    }
    diesel::nav::PursuitController controller;
    diesel::nav::Pose2 pose{0.0, 0.0, 0.0};
    const double dt = 0.05;
    const diesel::nav::Vec2 goal{path.back().x, path.back().y};
    bool ever_negative = false;
    bool ever_error = false;
    for (int step = 0; step < 4000; ++step) {
        diesel::nav::VelocityCommand command;
        if (controller.compute(pose, path, dt, &command) != diesel::nav::NavError::kNone) {
            ever_error = true;
            break;
        }
        // 直线路径上沿 x 前进，vx 一旦变负就是"倒车"——PC-1 的典型症状
        if (command.vx < -1e-9) {
            ever_negative = true;
        }
        pose.x += command.vx * dt;
        pose.y += command.vy * dt;
        if (std::hypot(pose.x - goal.x, pose.y - goal.y) < 0.20) {
            break;
        }
    }
    check(!ever_error, "long straight: never fails");
    check(!ever_negative, "long straight: never drives backwards");
    check(std::hypot(pose.x - goal.x, pose.y - goal.y) < 0.20,
          "long straight: actually reaches the goal");
}

/// PC-2：直线上的曲率必须约等于 0，速度缩放不能被砍半。
void test_straight_line_has_no_curvature() {
    diesel::nav::PursuitController controller;
    const diesel::nav::Path path = make_straight_path();
    for (int step = 0; step < 200; ++step) {
        diesel::nav::Pose2 pose{0.05 * step, 0.0, 0.0};
        diesel::nav::VelocityCommand command;
        check(controller.compute(pose, path, 0.05, &command) == diesel::nav::NavError::kNone,
              "straight: ok");
        // 直线且速度未到顶时限速只能来自"到点减速"，不该在中段就掉到一半
        if (pose.x > 0.5 && pose.x < 1.5) {
            check(std::hypot(command.vx, command.vy) > 0.5 * controller.params().max_linear,
                  "straight: not halved by bogus curvature");
        }
    }
}

/// PC-3：到点停车也必须过变化率限幅，不许一帧从巡航速度跳到 0。
void test_goal_stop_respects_rate_limit() {
    diesel::nav::PursuitParams params;
    params.max_linear = 2.5;
    params.max_accel = 6.0;
    diesel::nav::PursuitController controller(params);
    const diesel::nav::Path path = make_straight_path();
    const double dt = 0.05;

    // 先跑起来，攒一点速度
    diesel::nav::VelocityCommand command;
    diesel::nav::Pose2 pose{0.0, 0.0, 0.0};
    for (int step = 0; step < 20; ++step) {
        controller.compute(pose, path, dt, &command);
        pose.x += command.vx * dt;
    }
    const double speed_before = std::hypot(command.vx, command.vy);
    check(speed_before > 0.5, "stop: got up to speed first");

    // 一步跨进到点容差内
    const diesel::nav::Vec2 goal{path.back().x, path.back().y};
    diesel::nav::Pose2 near_goal{goal.x - 0.01, goal.y, 0.0};
    diesel::nav::VelocityCommand stop{};
    check(controller.compute(near_goal, path, dt, &stop) == diesel::nav::NavError::kNone,
          "stop: ok");
    const double drop = speed_before - std::hypot(stop.vx, stop.vy);
    check(drop <= params.max_accel * dt + 1e-9, "stop: rate limited");
}

/// PC-4：打开 align_heading_at_goal 后，到点阶段要输出 omega（原来恒为 0）。
void test_heading_alignment_at_goal() {
    diesel::nav::PursuitParams params;
    params.align_heading_at_goal = true;
    diesel::nav::PursuitController controller(params);
    diesel::nav::Path path;
    path.push_back(diesel::nav::Pose2{0.0, 0.0, 0.0});
    path.push_back(diesel::nav::Pose2{1.0, 0.0, 1.0}); // 末端要求朝向 1 rad
    const diesel::nav::Pose2 pose{1.0, 0.0, 0.0};      // 位置到了，朝向差 1 rad
    diesel::nav::VelocityCommand command;
    check(controller.compute(pose, path, 0.05, &command) == diesel::nav::NavError::kNone,
          "align: ok");
    check(std::fabs(command.omega) > 1e-6, "align: omega is produced when heading off");
}

/// 差速底盘：横向需求必须折成转向，指令里不许出现 vy。
///
/// 场景：车在原地朝 +x，但前视点在正侧方（+y）。全向底盘会直接给 vy；
/// 差速底盘只能「先摆正车头」，所以要看到 vy == 0、omega 明显不为 0，
/// 而且前向速度被 cos 折掉。
void test_differential_folds_lateral_into_turn() {
    diesel::nav::PursuitParams omni;
    diesel::nav::PursuitController omni_controller(omni);

    diesel::nav::PursuitParams diff = omni;
    diff.differential_drive = true;
    diesel::nav::PursuitController diff_controller(diff);

    diesel::nav::Path path;
    path.push_back(diesel::nav::Pose2{0.0, 0.0, 1.5707963});
    path.push_back(diesel::nav::Pose2{0.0, 2.0, 1.5707963});
    const diesel::nav::Pose2 pose{0.0, 0.0, 0.0};

    diesel::nav::VelocityCommand omni_cmd;
    diesel::nav::VelocityCommand diff_cmd;
    check(omni_controller.compute(pose, path, 0.05, &omni_cmd) == diesel::nav::NavError::kNone,
          "diff: omni ok");
    check(diff_controller.compute(pose, path, 0.05, &diff_cmd) == diesel::nav::NavError::kNone,
          "diff: diff ok");

    check(std::fabs(omni_cmd.vy) > 1e-3, "diff: omni still uses lateral velocity");
    check(std::fabs(diff_cmd.vy) < 1e-9, "diff: lateral velocity is zeroed");
    check(diff_cmd.omega > 1e-3, "diff: turn command is produced");
    check(std::fabs(diff_cmd.vx) < std::hypot(omni_cmd.vx, omni_cmd.vy) + 1e-9,
          "diff: forward speed is discounted by cos(heading error)");
    check(diff_cmd.omega <= diff.max_omega + 1e-9, "diff: omega respects max_omega");
}

/// 指令必须是**车体系**量：车头歪着走直线，修正方向也要跟着车头走。
///
/// 场景：路径沿 +x 铺在 y=0，车就在路径上，但车头已经偏了 +45°。
/// 正确做法是往右下修（omega < 0）；如果拿世界系方向当车体系发，
/// atan2(vy, vx) 会算成 0°，omega ≈ 0，车就顶着 45° 一路斜着冲出去。
/// 2026-12-02 实跑就是这样：隧道之后航向 -13°~-45° 的斜段一路画圈、切内圈 0.5~1.0 m。
void test_command_is_in_body_frame() {
    diesel::nav::PursuitParams omni;
    diesel::nav::PursuitController omni_controller(omni);

    diesel::nav::PursuitParams diff = omni;
    diff.differential_drive = true;
    diesel::nav::PursuitController diff_controller(diff);

    diesel::nav::Path path;
    for (int i = 0; i <= 40; ++i) {
        path.push_back(diesel::nav::Pose2{0.05 * i, 0.0, 0.0});
    }
    const diesel::nav::Pose2 pose{0.2, 0.0, 0.7853982}; // 车头 +45°

    diesel::nav::VelocityCommand omni_cmd;
    diesel::nav::VelocityCommand diff_cmd;
    check(omni_controller.compute(pose, path, 0.05, &omni_cmd) == diesel::nav::NavError::kNone,
          "body frame: omni ok");
    check(diff_controller.compute(pose, path, 0.05, &diff_cmd) == diesel::nav::NavError::kNone,
          "body frame: diff ok");

    check(omni_cmd.vy < -1e-3, "body frame: omni vy is negative in the car frame");
    check(diff_cmd.omega < -0.5, "body frame: diff turns right when yaw is left of the path");

    // 车头正对路径时两种底盘都该是「直着走」：差速不给 omega、全向没有 vy。
    // 注意要换新控制器：同一个实例还带着上一帧的 last_command_，变化率限幅
    // 会把上一帧的横向速度慢慢放掉，这里测的就不是"对齐时的需求"了。
    diesel::nav::PursuitController omni_fresh(omni);
    diesel::nav::PursuitController diff_fresh(diff);
    const diesel::nav::Pose2 straight{0.2, 0.0, 0.0};
    diesel::nav::VelocityCommand omni_straight;
    diesel::nav::VelocityCommand diff_straight;
    omni_fresh.compute(straight, path, 0.05, &omni_straight);
    diff_fresh.compute(straight, path, 0.05, &diff_straight);
    check(std::fabs(omni_straight.vy) < 1e-6, "body frame: no lateral demand when aligned");
    check(std::fabs(diff_straight.omega) < 1e-6, "body frame: no turn when aligned");
}

/// 起步先原地转向：车头背对路径时**只转不走**（nav2 RPP 的 rotate_to_heading）。
///
/// 差速车一边转一边往前蹭会蹭出大弧：2026-12-02 反方向实跑时车头 -41°、路径要
/// 往 +139° 走，纯追踪边转边冲，偏出 0.67 m，最后卡在内角。
void test_rotate_to_heading_before_moving() {
    diesel::nav::PursuitParams params;
    params.differential_drive = true;
    params.rotate_to_heading = true;
    params.rotate_to_heading_min_angle = 0.785;
    params.rotate_to_heading_omega = 1.2;
    diesel::nav::PursuitController controller(params);

    const diesel::nav::Path path = make_straight_path(); // 沿 +x 的一条直线
    // 车头朝 -x（背对路径），人站在路径起点上
    const diesel::nav::Pose2 backwards{0.10, 0.0, 3.14159265358979324};
    diesel::nav::VelocityCommand cmd;
    check(controller.compute(backwards, path, 0.05, &cmd) == diesel::nav::NavError::kNone,
          "rotate: compute ok");
    check(std::fabs(cmd.vx) < 1e-9, "rotate: no forward motion while turning");
    // 正好 180° 时转向的符号由浮点符号决定（+π 或 -π），只要求"确实在按设定速率转"。
    check(std::fabs(std::fabs(cmd.omega) - params.rotate_to_heading_omega) < 1e-6,
          "rotate: turns at the configured rate");
    check(std::fabs(cmd.omega) <= params.rotate_to_heading_omega + 1e-9,
          "rotate: uses the configured rotate rate");

    // 车头已经对正：这一帧起不再原地转，正常往前走。
    const diesel::nav::Pose2 aligned{0.10, 0.0, 0.0};
    diesel::nav::VelocityCommand cmd2;
    check(controller.compute(aligned, path, 0.05, &cmd2) == diesel::nav::NavError::kNone,
          "rotate: aligned compute ok");
    check(std::fabs(cmd2.vx) > 1e-6, "rotate: drives once aligned");
}

/// 贴墙降速：净空小于 cost_scaling_dist 时按比例降（nav2 RPP 的 cost regulation）。
void test_clearance_scaling_slows_down() {
    diesel::nav::PursuitParams params;
    params.max_linear = 1.0;
    params.cost_scaling_dist = 0.60;
    params.cost_scaling_min_ratio = 0.35;
    // 一条够长的直线（10 m）：否则 40 帧就到头了，比的是"到点减速"而不是"贴墙降速"。
    diesel::nav::Path path;
    for (int i = 0; i <= 200; ++i) {
        path.push_back(diesel::nav::Pose2{0.05 * i, 0.0, 0.0});
    }
    const diesel::nav::Pose2 start{0.10, 0.0, 0.0};

    // 跑几十帧再比：第一帧被变化率限幅压着（6 m/s² × 0.05 s = 0.3 m/s），
    // 两边都会被压到同一档，看不出差别。
    diesel::nav::PursuitController far(params);
    diesel::nav::Pose2 free_pose = start;
    diesel::nav::VelocityCommand free_cmd;
    for (int i = 0; i < 40; ++i) {
        far.compute(free_pose, path, 0.05, &free_cmd);
        free_pose.x += free_cmd.vx * 0.05;
    }

    diesel::nav::PursuitController near(params);
    near.set_clearance(0.30); // 0.30 / 0.60 = 0.5 倍
    diesel::nav::Pose2 near_pose = start;
    diesel::nav::VelocityCommand near_cmd;
    for (int i = 0; i < 40; ++i) {
        near.compute(near_pose, path, 0.05, &near_cmd);
        near_pose.x += near_cmd.vx * 0.05;
    }

    check(near_cmd.vx < free_cmd.vx * 0.6, "clearance: slows down near a wall");
    check(near_cmd.vx > 1e-3, "clearance: still makes progress");

    // 贴到极限也不能停死：min_ratio 是下限。
    diesel::nav::PursuitController hug(params);
    hug.set_clearance(0.05);
    diesel::nav::VelocityCommand hug_cmd;
    hug.compute(start, path, 0.05, &hug_cmd);
    check(hug_cmd.vx > 1e-3, "clearance: never stalls completely");
}

/// Stanley 横向项的**符号**：车在线的左边要往右修，反之亦然。
///
/// 2026-12-04 实测踩到的就是这个：符号反了，横向项把车往线的外侧推，
/// 车一边爬一边远离线，最后被碰撞预演按到 0.117 m/s。这种错纯靠跑车很难看出来
/// （看上去"在动、也在转"），必须用单测钉死。
void test_stanley_cross_track_sign() {
    diesel::nav::PursuitParams params;
    params.stanley = true;
    params.differential_drive = true;
    params.stanley_gain = 1.0;
    params.stanley_speed_floor = 0.35;
    params.heading_gain = 2.5;

    diesel::nav::Path path;
    for (int i = 0; i <= 100; ++i) {
        path.push_back(diesel::nav::Pose2{0.05 * i, 0.0, 0.0}); // 沿 +x 的直线
    }

    // 车在线的左侧（y > 0）、车头已经和线平行 → 该往右（负 omega）修。
    diesel::nav::PursuitController left(params);
    diesel::nav::VelocityCommand cmd_left;
    check(left.compute(diesel::nav::Pose2{1.00, 0.30, 0.0}, path, 0.05, &cmd_left) ==
              diesel::nav::NavError::kNone,
          "stanley: left ok");
    check(cmd_left.omega < -1e-3, "stanley: car on the left steers right");

    // 车在线的右侧（y < 0）→ 该往左（正 omega）修。
    diesel::nav::PursuitController right(params);
    diesel::nav::VelocityCommand cmd_right;
    check(right.compute(diesel::nav::Pose2{1.00, -0.30, 0.0}, path, 0.05, &cmd_right) ==
              diesel::nav::NavError::kNone,
          "stanley: right ok");
    check(cmd_right.omega > 1e-3, "stanley: car on the right steers left");

    // 正好在线上、车头也正 → 不该有转向。
    diesel::nav::PursuitController centred(params);
    diesel::nav::VelocityCommand cmd_centre;
    centred.compute(diesel::nav::Pose2{1.00, 0.0, 0.0}, path, 0.05, &cmd_centre);
    check(std::fabs(cmd_centre.omega) < 1e-6, "stanley: no turn when on the line");
}

/// `pursuit.lookahead_lateral_gain` 要真的接进控制器（2026-12-27 自查：结构体里有字段、
/// 控制器里却写死 1.6，yaml/loader 也没有这个键——调它不会有任何反应）。
/// 车离线 0.5 m、初始前视 0.35 m：gain 越大前视拉得越远，方向越贴路径（|vy/vx| 越小）。
void test_lookahead_lateral_gain_wired() {
    diesel::nav::Path path;
    for (int i = 0; i <= 40; ++i) {
        path.push_back(diesel::nav::Pose2{0.05 * i, 0.0, 0.0}); // 沿 +x、2 m 长
    }
    const diesel::nav::Pose2 pose{0.2, 0.5, 0.0};

    auto ratio_with_gain = [&](double gain) {
        diesel::nav::PursuitParams params;
        params.lookahead_lateral_gain = gain;
        diesel::nav::PursuitController controller(params);
        diesel::nav::VelocityCommand cmd;
        controller.compute(pose, path, 0.05, &cmd);
        return std::fabs(cmd.vy) / std::fabs(cmd.vx); // 车体系 = 世界系（yaw=0）
    };

    const double small_gain = ratio_with_gain(0.2);   // 前视留在 0.35 m → 方向更侧
    const double default_gain = ratio_with_gain(1.6); // 前视被拉到 0.8 m
    const double big_gain = ratio_with_gain(4.0);     // 前视拉到 lookahead_max=2.0 m
    check(small_gain > default_gain + 1e-6, "lateral gain: smaller gain turns more sideways");
    check(default_gain > big_gain + 1e-6, "lateral gain: larger gain looks farther ahead");
    check(std::fabs(diesel::nav::PursuitParams{}.lookahead_lateral_gain - 1.6) < 1e-12,
          "lateral gain: default stays 1.6 (baseline unchanged)");
}

/// 位姿 yaw 是 NaN 也必须判非法（`NavEngine` 会挡，但控制器是公共类，直接调用方也会中）。
/// 否则 cos/sin→NaN，幅值限幅的比较为假，直接把 NaN 指令发出去。
void test_nan_yaw_is_invalid() {
    diesel::nav::PursuitController controller;
    const diesel::nav::Path path = make_straight_path();
    diesel::nav::VelocityCommand command{};
    check(controller.compute(diesel::nav::Pose2{0.2, 0.0, std::nan("")}, path, 0.05, &command) ==
              diesel::nav::NavError::kInvalidInput,
          "invalid: NaN yaw rejected");
}

} // namespace

int main() {
    test_tracking_converges();
    test_limits();
    test_goal_zero();
    test_invalid_inputs();
    test_reset_clears_state();
    test_reaches_goal_on_long_straight();
    test_straight_line_has_no_curvature();
    test_goal_stop_respects_rate_limit();
    test_heading_alignment_at_goal();
    test_differential_folds_lateral_into_turn();
    test_command_is_in_body_frame();
    test_rotate_to_heading_before_moving();
    test_clearance_scaling_slows_down();
    test_stanley_cross_track_sign();
    test_lookahead_lateral_gain_wired();
    test_nan_yaw_is_invalid();

    if (g_failures == 0) {
        std::printf("ALL TESTS PASSED\n");
        return 0;
    }
    std::printf("%d FAILURE(S)\n", g_failures);
    return 1;
}
