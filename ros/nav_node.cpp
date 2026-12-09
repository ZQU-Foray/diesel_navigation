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

// ROS 2 适配层：把 NavEngine 包成一个节点。**核心库不依赖 ROS**，这一层只做话题/参数/时间。
//
// 订阅：
//   map                nav_msgs/OccupancyGrid       （transient_local，晚到的节点也能拿到）
//   odom               nav_msgs/Odometry            （取位姿；TF 以后再说）
//   goal_pose          geometry_msgs/PoseStamped    （RViz 的 "2D Goal Pose" 默认话题）
//   path_topic          nav_msgs/Path                （可选，外部路径模式）
//   localization/state  diesel_localization_ros/LocalizationState（可选，位姿放行条件）
//   dynamic_obstacles   diesel_localization_ros/DynamicObstacleArray（可选，动态层）
// 发布：
//   cmd_vel    geometry_msgs/Twist
//   nav/status diagnostic_msgs/DiagnosticStatus（只在"能用/不能用"翻转时发一条）
//
// 参数：
//   params_file             通用参数 YAML（同 config/shared.yaml）
//   robot_file              车种覆盖 YAML（同 config/rmul_2027.yaml）
//   regions_file            区域表（隧道）；空表示不用
//   control_rate            控制周期（Hz），默认 20
//   pose_timeout            odom 最大年龄（秒），默认 0.25
//   health_timeout          localization/state 最大年龄（秒），默认 0.5
//   goal_max_age            goal_pose 最大年龄（秒），默认 0.5
//   map_frame               目标必须在这个坐标系里，默认 "map"
//   localization_state_topic 定位健康话题，默认 "localization/state"
//   dynamic_obstacles_topic  动态障碍话题，默认 "dynamic_obstacles"
//
// 设计取舍：位姿仍吃 odom（定位的 pose 只当**放行条件**，不改数据源）。
// 集成审计 §5.2/§5.4 指出的三条守卫——位姿超时、goal 帧校验、has_pose_ 复位——
// 都在这里落到 `PoseGuard`/`GoalGuard` 上，逻辑本体在核心库里可单测。

// 节点入口。类本身在 `nav_node.hpp`，这样集成测试可以直接在进程内实例化。
#include "nav_node.hpp"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<diesel::nav::NavNode>();
        rclcpp::spin(node);
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("diesel_navigation"), "节点启动失败：%s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}