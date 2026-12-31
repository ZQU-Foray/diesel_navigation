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

// 两段式对准控制器的独立测试：切段条件、限幅、贴墙降速。
//
// 为什么单独测切段：这一步错了不会崩，只会「还没摆正就放行」——离线压测里
// 23 次碰撞全是这么来的（开局就在对准线右边，对准段根本没跑）。

#include <cmath>
#include <cstdio>

#include "diesel/nav/gate_align.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

int g_failures = 0;

void check(bool condition, const char* what) {
    if (!condition) {
        std::printf("FAIL: %s\n", what);
        ++g_failures;
    }
}

bool near(double a, double b, double tol = 1e-9) {
    return std::fabs(a - b) <= tol;
}

diesel::nav::GateAlignParams make_params() {
    diesel::nav::GateAlignParams p;
    p.line_x = 2.35;
    p.axis_y = 7.45;
    p.goal_x = 4.60;
    p.ramp_ref = 0.0; // 默认关掉降速，单独测
    return p;
}

// 开局就在对准线上、姿态也正：第一拍就该切到进洞段，而且朝 goal_x 走。
void test_switch_when_aligned() {
    diesel::nav::GateAlignParams params = make_params();
    diesel::nav::GateAlignController controller(params);
    check(controller.phase() == diesel::nav::GateAlignPhase::kAlign, "初始应在对准段");

    const diesel::nav::VelocityCommand cmd =
        controller.Update(diesel::nav::Pose2{2.35, 7.45, 0.0}, 1.0);
    check(controller.phase() == diesel::nav::GateAlignPhase::kEnter, "对准后应切进洞段");
    check(cmd.vx > 0.0, "进洞段应朝 goal_x 前进");
    check(near(cmd.vy, 0.0, 1e-12), "在轴线上不该有横向指令");
    check(near(cmd.omega, 0.0, 1e-12), "航向朝正前不该有角速度");
}

// 位置到了、航向没正：不许放行。
void test_no_switch_when_yaw_off() {
    diesel::nav::GateAlignParams params = make_params();
    diesel::nav::GateAlignController controller(params);
    controller.Update(diesel::nav::Pose2{2.35, 7.45, 0.2}, 1.0);
    check(controller.phase() == diesel::nav::GateAlignPhase::kAlign, "航向偏 11° 不该放行");
}

// 航向正、位置偏了：不许放行。
void test_no_switch_when_lateral_off() {
    diesel::nav::GateAlignParams params = make_params();
    diesel::nav::GateAlignController controller(params);
    controller.Update(diesel::nav::Pose2{2.35, 7.45 + 0.05, 0.0}, 1.0);
    check(controller.phase() == diesel::nav::GateAlignPhase::kAlign, "横向偏 5 cm 不该放行");
}

// 站在对准线右边（更靠近洞口）：先退回线，不许直接往里冲。
void test_back_off_when_past_line() {
    diesel::nav::GateAlignParams params = make_params();
    diesel::nav::GateAlignController controller(params);
    const diesel::nav::VelocityCommand cmd =
        controller.Update(diesel::nav::Pose2{2.50, 7.45, 0.0}, 1.0);
    check(controller.phase() == diesel::nav::GateAlignPhase::kAlign, "过线也不许跳过对准段");
    check(cmd.vx < 0.0, "站在线右边应往回走");
}

// 各轴限幅。
void test_limits() {
    diesel::nav::GateAlignParams params = make_params();
    params.max_linear = 0.4;
    params.max_angular = 0.7;
    diesel::nav::GateAlignController controller(params);
    const diesel::nav::VelocityCommand cmd =
        controller.Update(diesel::nav::Pose2{0.0, 7.45, 1.2}, 1.0);
    check(std::fabs(cmd.vx) <= 0.4 + 1e-12, "线速度要被限幅");
    check(std::fabs(cmd.omega) <= 0.7 + 1e-12, "角速度要被限幅");
}

// 贴墙降速：净空越小，指令越小；净空大时不该动它。
void test_ramp() {
    diesel::nav::GateAlignParams params = make_params();
    params.ramp_ref = 0.12;
    diesel::nav::GateAlignController wide(params);
    const diesel::nav::VelocityCommand c_wide =
        wide.Update(diesel::nav::Pose2{2.35, 7.45, 0.0}, 0.30);

    diesel::nav::GateAlignController tight(params);
    const diesel::nav::VelocityCommand c_tight =
        tight.Update(diesel::nav::Pose2{2.35, 7.45, 0.0}, 0.02);

    check(c_wide.vx > 0.0, "净空大时应该有前进指令");
    check(c_tight.vx < c_wide.vx, "净空小时指令应该更小");
    check(c_tight.vx > 0.0, "降速但不该归零（下限保护）");
}

// 航向角要按最短路径折回，不能因为绕一圈就反向。
void test_angle_wrap() {
    diesel::nav::GateAlignParams params = make_params();
    diesel::nav::GateAlignController controller(params);
    const diesel::nav::VelocityCommand cmd =
        controller.Update(diesel::nav::Pose2{2.35, 7.45, 2.0 * kPi - 0.05}, 1.0);
    // 等效航向是 -0.05 rad，应该往正方向修（omega > 0）
    check(cmd.omega > 0.0, "2π 附近的航向应按最短路径修正");
}

// 反向穿洞（-x）：axis_yaw = π，车头朝 -x 时前进量在车体系里是正的。
void test_reverse_direction() {
    diesel::nav::GateAlignParams params = make_params();
    params.line_x = 3.65;
    params.goal_x = 2.40;
    params.axis_yaw = kPi;
    params.ramp_ref = 0.0;
    diesel::nav::GateAlignController controller(params);

    const diesel::nav::VelocityCommand cmd =
        controller.Update(diesel::nav::Pose2{3.65, 7.45, kPi}, 1.0);
    check(controller.phase() == diesel::nav::GateAlignPhase::kEnter, "反向对准后应切进洞段");
    check(cmd.vx < 0.0, "输出是世界系：朝 -x 走 = vx < 0（进引擎后转车体系）");
    check(near(cmd.vy, 0.0, 1e-12), "轴线上不该有横向指令");
    check(near(cmd.omega, 0.0, 1e-12), "已朝 -x 不该有角速度");
}

// 反向穿洞时航向没正，同样不许放行。
void test_reverse_no_switch_when_yaw_off() {
    diesel::nav::GateAlignParams params = make_params();
    params.line_x = 3.65;
    params.goal_x = 2.40;
    params.axis_yaw = kPi;
    diesel::nav::GateAlignController controller(params);
    controller.Update(diesel::nav::Pose2{3.65, 7.45, kPi + 0.2}, 1.0);
    check(controller.phase() == diesel::nav::GateAlignPhase::kAlign, "反向航向偏 11° 不该放行");
}

} // namespace

int main() {
    test_switch_when_aligned();
    test_no_switch_when_yaw_off();
    test_no_switch_when_lateral_off();
    test_back_off_when_past_line();
    test_limits();
    test_ramp();
    test_angle_wrap();
    test_reverse_direction();
    test_reverse_no_switch_when_yaw_off();

    if (g_failures == 0) {
        std::printf("gate_align_test: all passed\n");
        return 0;
    }
    std::printf("gate_align_test: %d failure(s)\n", g_failures);
    return 1;
}