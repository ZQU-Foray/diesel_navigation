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

// 进程内集成验收：把 NavNode 与"假世界"（地图/odom/定位健康/目标）放在同一个
// executor 里跑，逐条对上集成审计给的验收判据：
//   B. frame_id="odom" 的目标被拒（不产生运动）
//   C. frame_id="map" 的目标被接受（出非零速度）
//   A. 断 odom 后 ≤300 ms 速度归零，并有一条 nav/status ERROR
//   D. pose_valid=false 后 ≤300 ms 归零并上报；pose_valid=true 后恢复
//
// 为什么放进程内：本机 WSL 的跨进程 DDS 数据面不通（discovery 能看到、消息收不到），
// 进程内共享同一个 participant，能稳定复现判据；跨进程验收另跑
// tmp/nav_acceptance.py。

#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diesel_localization_ros/msg/localization_state.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/qos.hpp"

#include "nav_node.hpp"

namespace {

int g_failures = 0;

void check(bool ok, const char* what, const std::string& detail = std::string()) {
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", what,
                detail.empty() ? "" : "  :: ", detail.c_str());
    if (!ok) {
        ++g_failures;
    }
}

using std::chrono::duration_cast;
using std::chrono::milliseconds;
using std::chrono::steady_clock;

/// 假世界：发布地图 / odom / 定位健康 / 目标，收 cmd_vel 与 nav/status。
class FakeWorld : public rclcpp::Node {
  public:
    FakeWorld() : rclcpp::Node("acceptance_world") {
        rclcpp::QoS latched(1);
        latched.durability(rclcpp::DurabilityPolicy::TransientLocal);
        latched.reliability(rclcpp::ReliabilityPolicy::Reliable);
        map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("map", latched);
        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
        goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("goal_pose", 10);
        state_pub_ = create_publisher<diesel_localization_ros::msg::LocalizationState>(
            "localization/state", 10);
        cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 50, [this](geometry_msgs::msg::Twist::SharedPtr msg) {
                const double speed =
                    std::fabs(msg->linear.x) + std::fabs(msg->linear.y) + std::fabs(msg->angular.z);
                last_speed_ = speed;
                last_cmd_time_ = steady_clock::now();
                if (speed > 1e-3) {
                    last_move_time_ = last_cmd_time_;
                }
            });
        status_sub_ = create_subscription<diagnostic_msgs::msg::DiagnosticStatus>(
            "nav/status", latched, [this](diagnostic_msgs::msg::DiagnosticStatus::SharedPtr msg) {
                if (msg->level == diagnostic_msgs::msg::DiagnosticStatus::ERROR) {
                    ++error_status_;
                }
            });
    }

    void publish_map() {
        nav_msgs::msg::OccupancyGrid grid;
        grid.header.frame_id = "map";
        grid.header.stamp = now();
        grid.info.resolution = 0.05;
        grid.info.width = 400;
        grid.info.height = 400;
        grid.info.origin.position.x = -10.0;
        grid.info.origin.position.y = -10.0;
        grid.info.origin.orientation.w = 1.0;
        grid.data.assign(static_cast<size_t>(grid.info.width) * grid.info.height, 0);
        map_pub_->publish(grid);
    }

    void publish_odom() {
        nav_msgs::msg::Odometry odom;
        odom.header.frame_id = "odom";
        odom.header.stamp = now();
        odom.pose.pose.orientation.w = 1.0;
        odom_pub_->publish(odom);
    }

    void publish_state(bool pose_valid) {
        diesel_localization_ros::msg::LocalizationState state;
        state.header.frame_id = "map";
        state.header.stamp = now();
        state.pose_valid = pose_valid;
        state.state = pose_valid ? 1 : 3;
        state.confidence = pose_valid ? 1.0 : 0.0;
        state.reason = "acceptance";
        state_pub_->publish(state);
    }

    void publish_goal(const std::string& frame, double x) {
        geometry_msgs::msg::PoseStamped goal;
        goal.header.frame_id = frame;
        goal.header.stamp = now();
        goal.pose.position.x = x;
        goal.pose.orientation.w = 1.0;
        goal_pub_->publish(goal);
    }

    double last_speed() const {
        return last_speed_;
    }
    steady_clock::time_point last_cmd_time() const {
        return last_cmd_time_;
    }
    steady_clock::time_point last_move_time() const {
        return last_move_time_;
    }
    int error_status() const {
        return error_status_;
    }

  private:
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
    rclcpp::Publisher<diesel_localization_ros::msg::LocalizationState>::SharedPtr state_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr status_sub_;
    double last_speed_{0.0};
    steady_clock::time_point last_cmd_time_{};
    steady_clock::time_point last_move_time_{};
    int error_status_{0};
};

/// 跑一段时间：按 50 Hz 喂 odom 与定位健康，同时让 executor 转。
class Pump {
  public:
    Pump(FakeWorld& world, rclcpp::executors::SingleThreadedExecutor& exec)
        : world_(world), exec_(exec) {
    }

    void run(double seconds, bool odom_on = true, bool pose_valid = true) {
        const auto end = steady_clock::now() + std::chrono::duration<double>(seconds);
        auto next_tick = steady_clock::now();
        while (steady_clock::now() < end) {
            if (odom_on) {
                world_.publish_odom();
                world_.publish_state(pose_valid);
            }
            exec_.spin_some();
            next_tick += milliseconds(20);
            std::this_thread::sleep_until(next_tick);
        }
    }

  private:
    FakeWorld& world_;
    rclcpp::executors::SingleThreadedExecutor& exec_;
};

} // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    auto nav = std::make_shared<diesel::nav::NavNode>();
    auto world = std::make_shared<FakeWorld>();
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(nav);
    exec.add_node(world);
    Pump pump(*world, exec);

    world->publish_map();
    pump.run(1.0);

    // B：frame_id 错的目标必须被拒，且不产生运动。
    world->publish_goal("odom", 5.0);
    pump.run(0.8);
    check(world->last_speed() <= 1e-3, "B frame_id=odom 的目标被拒（没有运动）",
          "speed=" + std::to_string(world->last_speed()));

    // C：map 系目标被接受 → 出非零速度。
    world->publish_goal("map", 2.0);
    pump.run(1.5);
    check(world->last_speed() > 1e-3, "C frame_id=map 的目标被接受并产生运动",
          "speed=" + std::to_string(world->last_speed()));

    // A：断 odom，量到归零的时间。
    const int status_before = world->error_status();
    const auto stop_at = steady_clock::now();
    double zero_after = -1.0;
    const auto deadline = steady_clock::now() + std::chrono::milliseconds(2000);
    while (steady_clock::now() < deadline) {
        exec.spin_some();
        if (steady_clock::now() - stop_at > milliseconds(50) && world->last_speed() <= 1e-3) {
            zero_after =
                duration_cast<milliseconds>(world->last_cmd_time() - stop_at).count() / 1000.0;
            break;
        }
        std::this_thread::sleep_for(milliseconds(5));
    }
    check(zero_after >= 0.0 && zero_after <= 0.30, "A 断 odom 后 ≤300 ms 速度归零",
          "实测 " + std::to_string(static_cast<int>(zero_after * 1000)) + " ms");
    pump.run(0.4, false);
    check(world->error_status() > status_before, "A 有'位姿失效'上报（nav/status ERROR）",
          "新增 " + std::to_string(world->error_status() - status_before) + " 条");

    // 恢复：odom 回来后应重新出速度。
    pump.run(1.2);
    check(world->last_speed() > 1e-3, "  恢复 odom 后重新出速度");

    // D：pose_valid=false 停车并上报，恢复后重新动。
    const int status_before_d = world->error_status();
    const auto invalid_at = steady_clock::now();
    double zero_after_d = -1.0;
    const auto deadline_d = steady_clock::now() + std::chrono::milliseconds(2000);
    while (steady_clock::now() < deadline_d) {
        world->publish_odom();
        world->publish_state(false);
        exec.spin_some();
        if (steady_clock::now() - invalid_at > milliseconds(50) && world->last_speed() <= 1e-3) {
            zero_after_d =
                duration_cast<milliseconds>(world->last_cmd_time() - invalid_at).count() / 1000.0;
            break;
        }
        std::this_thread::sleep_for(milliseconds(20));
    }
    check(zero_after_d >= 0.0 && zero_after_d <= 0.30, "D pose_valid=false 后 ≤300 ms 归零",
          "实测 " + std::to_string(static_cast<int>(zero_after_d * 1000)) + " ms");
    pump.run(0.4);
    check(world->error_status() > status_before_d, "D pose_valid=false 有上报",
          "新增 " + std::to_string(world->error_status() - status_before_d) + " 条");

    pump.run(1.2);
    check(world->last_speed() > 1e-3, "D pose_valid=true 后恢复控制");

    exec.remove_node(nav);
    exec.remove_node(world);
    rclcpp::shutdown();

    std::printf("\n%s\n", g_failures == 0 ? "结果：全部通过" : "结果：有未通过项");
    return g_failures == 0 ? 0 : 1;
}