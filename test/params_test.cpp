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

// 参数文件的独立测试：能不能读、键名写错会不会报、两级覆盖对不对、越界拦不拦。
//
// 参数读错的代价特别高——它不会崩，只会「车走得怪」，然后人去找算法的问题。
// 所以这里专门测「错了要说话」的那几条。

#include <cmath>
#include <cstdio>
#include <string>

#include "diesel/nav/params.hpp"

namespace {

int g_failures = 0;

void check(bool condition, const char* what) {
    if (!condition) {
        std::printf("FAIL: %s\n", what);
        ++g_failures;
    }
}

bool contains(const std::string& haystack, const std::string& needle) {
    return haystack.find(needle) != std::string::npos;
}

void test_defaults_match_struct_defaults() {
    diesel::nav::NavParams params;

    check(params.engine.robot_radius == 0.32, "engine.robot_radius default 0.32 (593 mm 车体)");
    check(params.engine.max_replans == 3, "engine.max_replans default 3");
    check(params.astar.cost_weight == 3.0, "astar.cost_weight default 3.0");
    check(params.pursuit.max_linear == 2.5, "pursuit.max_linear default 2.5");
    check(params.pursuit.align_heading_at_goal == false, "align heading default off");
}

void test_parse_overrides_numbers_and_bools() {
    diesel::nav::NavParams params;
    std::string error;
    const char* text = "# 注释行\n"
                       "\n"
                       "engine.robot_radius: 0.31\n"
                       "engine.max_replans: 5    # 行尾注释\n"
                       "astar.smooth: false\n"
                       "pursuit.max_linear: 1.75\n";

    check(diesel::nav::parse_params_text(text, &params, &error, "<test>"), "parse ok");
    check(error.empty(), "no error text");
    check(params.engine.robot_radius == 0.31, "robot_radius overridden");
    check(params.engine.max_replans == 5, "max_replans overridden");
    check(params.astar.smooth == false, "smooth overridden");
    check(params.pursuit.max_linear == 1.75, "max_linear overridden");
    // 没写到的键保持默认值
    check(params.engine.deviation_replan_dist == 0.50, "untouched key keeps default");
}

/// 差速开关：`pursuit.differential_drive` 能读、默认关、值不合法要报错。
void test_differential_drive_key() {
    diesel::nav::NavParams params;
    std::string error;
    check(params.pursuit.differential_drive == false, "differential_drive defaults off");

    check(diesel::nav::parse_params_text("pursuit.differential_drive: true\n", &params, &error,
                                         "<test>"),
          "differential_drive parses");
    check(params.pursuit.differential_drive == true, "differential_drive set to true");

    diesel::nav::NavParams broken;
    std::string broken_error;
    check(!diesel::nav::parse_params_text("pursuit.differential_drive: maybe\n", &broken,
                                          &broken_error, "<test>"),
          "differential_drive rejects bad value");
    check(!broken_error.empty(), "differential_drive reports error text");
}

/// 方壳余量：能读、默认 0、负数要报错。
/// 为什么单测：这个值直接决定"路径离墙多远"，写错一个数量级会让整个场地过不去。
void test_footprint_margin_key() {
    diesel::nav::NavParams params;
    std::string error;
    check(params.engine.footprint_margin == 0.0, "footprint_margin defaults to 0");

    check(diesel::nav::parse_params_text("engine.footprint_margin: 0.03\n", &params, &error,
                                         "<test>"),
          "footprint_margin parses");
    check(params.engine.footprint_margin > 0.029 && params.engine.footprint_margin < 0.031,
          "footprint_margin set to 0.03");

    diesel::nav::NavParams broken;
    std::string broken_error;
    check(!diesel::nav::parse_params_text("engine.footprint_margin: -0.01\n", &broken,
                                          &broken_error, "<test>"),
          "footprint_margin rejects negative");
    check(!broken_error.empty(), "footprint_margin reports error text");
}
/// 两级：先 shared，再 robot——robot 只覆盖它写到的键。
void test_two_level_override() {
    diesel::nav::NavParams params;
    std::string error;

    const char* shared = "engine.robot_radius: 0.25\npursuit.max_linear: 2.5\n";
    const char* robot = "engine.robot_radius: 0.40\n";

    check(diesel::nav::parse_params_text(shared, &params, &error, "<shared>"), "shared parses");
    check(diesel::nav::parse_params_text(robot, &params, &error, "<robot>"), "robot parses");
    check(params.engine.robot_radius == 0.40, "robot overrides shared");
    check(params.pursuit.max_linear == 2.5, "shared value survives robot layer");
}

void test_unknown_key_is_error() {
    diesel::nav::NavParams params;
    std::string error;
    check(!diesel::nav::parse_params_text("engine.robot_radiuz: 0.3\n", &params, &error, "x.yaml"),
          "typo rejected");
    check(contains(error, "engine.robot_radiuz"), "error names the bad key");
    check(contains(error, "x.yaml"), "error names the file");
}

void test_bad_number_is_error() {
    diesel::nav::NavParams params;
    std::string error;
    check(!diesel::nav::parse_params_text("engine.robot_radius: abc\n", &params, &error, "x.yaml"),
          "non-numeric rejected");
    check(contains(error, "engine.robot_radius"), "error names the key");
}

void test_missing_colon_is_error() {
    diesel::nav::NavParams params;
    std::string error;
    check(!diesel::nav::parse_params_text("engine.robot_radius 0.3\n", &params, &error, "x.yaml"),
          "missing colon rejected");
    check(contains(error, ":1"), "error points at line 1");
}

void test_range_validation() {
    diesel::nav::NavParams params;
    std::string error;

    check(!diesel::nav::parse_params_text("engine.robot_radius: -0.2\n", &params, &error, "x.yaml"),
          "negative radius rejected");

    // 2026-12-27：`engine.preview_time_s` / `engine.creep_scale` 是旧自检的残留字段
    // （解析并校验了、却没有任何代码读），已删；旧配置还留着会按未知键报错（见 README 升级注意）。
    diesel::nav::NavParams params2;
    check(!diesel::nav::parse_params_text("engine.creep_scale: 1.5\n", &params2, &error, "x.yaml"),
          "removed creep_scale is rejected as an unknown key");

    diesel::nav::NavParams params3;
    check(
        !diesel::nav::parse_params_text("pursuit.curvature_max: 0.2\n", &params3, &error, "x.yaml"),
        "curvature_max below curvature_min rejected");

    // 2026-12-27：`pursuit.lookahead_lateral_gain` 以前是「结构体有字段、控制器写死 1.6、
    // yaml 也没这个键」；现在接上 loader 与校验，0 / 负数必须拒绝。
    diesel::nav::NavParams params4;
    check(!diesel::nav::parse_params_text("pursuit.lookahead_lateral_gain: 0\n", &params4, &error,
                                          "x.yaml"),
          "lookahead_lateral_gain 0 rejected");
    diesel::nav::NavParams params5;
    check(!diesel::nav::parse_params_text("pursuit.lookahead_lateral_gain: -1.1\n", &params5,
                                          &error, "x.yaml"),
          "negative lookahead_lateral_gain rejected");
}

void test_missing_file_is_error() {
    diesel::nav::NavParams params;
    std::string error;
    check(!diesel::nav::load_params_file("config/__no_such_file__.yaml", &params, &error),
          "missing file rejected");
    check(contains(error, "__no_such_file__"), "error names the missing file");
}

/// 仓库里真实的两份配置必须能读通——否则「文档里写的参数」和「能跑的参数」会悄悄分叉。
void test_repo_config_files_load() {
    diesel::nav::NavParams params;
    std::string error;
    const bool ok =
        diesel::nav::load_params("config/shared.yaml", "config/rmul_2027.yaml", &params, &error);
    if (!ok) {
        std::printf("NOTE: 仓库配置没找到（在构建目录里跑测试时正常）：%s\n", error.c_str());
        return; // 构建目录不是仓库根时不算失败
    }
    check(params.engine.robot_radius > 0.0, "repo config gives a usable radius");
    check(params.pursuit.max_linear > 0.0, "repo config gives a usable speed limit");
    check(std::fabs(params.pursuit.lookahead_lateral_gain - 1.6) < 1e-9,
          "repo config carries pursuit.lookahead_lateral_gain");
}

/// 控制周期必须 ≤ 安全阀的检查窗口（2026-12-15 review P0：1 Hz 时 0.876 s 压上墙）。
void test_control_rate_bounds() {
    std::string error;
    check(diesel::nav::validate_control_rate(20.0, &error), "20 Hz accepted");
    check(diesel::nav::validate_control_rate(2.0, &error), "2 Hz (== horizon) accepted");
    check(!diesel::nav::validate_control_rate(1.0, &error), "1 Hz rejected");
    check(contains(error, "control_rate"), "error names control_rate");
    check(!diesel::nav::validate_control_rate(0.0, &error), "0 Hz rejected");
    check(!diesel::nav::validate_control_rate(-5.0, &error), "negative rejected");
    check(!diesel::nav::validate_control_rate(std::nan(""), &error), "NaN rejected");
    // 支持范围上界 100 Hz（节点里 dt 的下限 0.01 s；再快量到的时间就失真了）
    check(diesel::nav::validate_control_rate(100.0, &error), "100 Hz accepted");
    check(!diesel::nav::validate_control_rate(101.0, &error), "101 Hz rejected");
    check(!diesel::nav::validate_control_rate(1e8, &error), "absurd high rate rejected");
    check(contains(error, "control_rate"), "high-rate error names control_rate");
    // 常量自洽：窗口 0.5 s → 最低 2 Hz
    check(diesel::nav::kMinControlRateHz * diesel::nav::kSafetyCheckHorizonS == 1.0,
          "horizon == 1 / min rate");
}

/// 安全阀的余量只能是 0 或正数：负数会把车壳判小（方壳半宽变小）→ 安全阀反而看不见墙。
void test_validate_params_rejects_negative_safety_margin() {
    std::string error;
    diesel::nav::NavParams params;
    check(diesel::nav::validate_params(params, &error), "default params are valid");
    params.engine.safety_margin = -0.01;
    check(!diesel::nav::validate_params(params, &error), "negative safety_margin rejected");
    check(contains(error, "safety_margin"), "error names safety_margin");
}

} // namespace

int main() {
    test_defaults_match_struct_defaults();
    test_parse_overrides_numbers_and_bools();
    test_differential_drive_key();
    test_footprint_margin_key();
    test_two_level_override();
    test_unknown_key_is_error();
    test_bad_number_is_error();
    test_missing_colon_is_error();
    test_range_validation();
    test_missing_file_is_error();
    test_repo_config_files_load();
    test_control_rate_bounds();
    test_validate_params_rejects_negative_safety_margin();

    if (g_failures != 0) {
        std::printf("%d test(s) failed\n", g_failures);
        return 1;
    }
    std::printf("ALL TESTS PASSED\n");
    return 0;
}
