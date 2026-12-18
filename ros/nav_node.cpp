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
//   map        nav_msgs/OccupancyGrid       （transient_local，晚到的节点也能拿到）
//   odom       nav_msgs/Odometry            （取位姿；TF 以后再说）
//   goal_pose  geometry_msgs/PoseStamped    （RViz 的 "2D Goal Pose" 默认话题）
// 发布：
//   cmd_vel    geometry_msgs/Twist
//
// 参数：
//   params_file   通用参数 YAML（同 config/shared.yaml）
//   robot_file    车种覆盖 YAML（同 config/rmul_2027.yaml）
//   regions_file  区域表（隧道）；空表示不用
//   control_rate  控制周期（Hz），默认 20；**必须 ≥ 2 Hz**（安全阀最多检查 0.50 s 的运动，
//                 周期更长的那段没人检查；启动时会拒绝 < 2 Hz 的配置）
//
// 设计取舍：位姿直接吃 odom，不做 TF 树——定位模块（diesel_localization）还没接，
// 先保证「地图 + 位姿 + 目标 → 速度指令」这条最小闭环。接定位时只换这一处。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

#include "diesel/nav/costmap.hpp"
#include "diesel/nav/nav_engine.hpp"
#include "diesel/nav/params.hpp"
#include "diesel/nav/regions.hpp"

namespace diesel {
namespace nav {

class NavNode : public rclcpp::Node {
  public:
    NavNode() : rclcpp::Node("diesel_navigation") {
        params_file_ = declare_parameter<std::string>("params_file", "");
        robot_file_ = declare_parameter<std::string>("robot_file", "");
        regions_file_ = declare_parameter<std::string>("regions_file", "");
        path_topic_ = declare_parameter<std::string>("path_topic", "");
        const double rate = declare_parameter<double>("control_rate", 20.0);
        // 速度指令在下一拍之前一直有效，而安全阀一次最多检查 kSafetyCheckHorizonS 秒的运动：
        // 周期比这个窗口长，多出来的那段就没人看过（2026-12-15 review P0：1 Hz 时 0.876 s
        // 压上墙）。 与其悄悄限 dt 让配置「看起来支持」，不如直接拒绝。
        std::string rate_error;
        if (!validate_control_rate(rate, &rate_error)) {
            RCLCPP_FATAL(get_logger(), "%s", rate_error.c_str());
            throw std::runtime_error(rate_error);
        }
        period_s_ = 1.0 / rate;

        // 参数：命令行给了 YAML 就以文件为准，否则用编译期默认值。
        NavParams loaded{};
        std::string error;
        bool ok = true;
        if (!params_file_.empty()) {
            ok = load_params(params_file_, robot_file_, &loaded, &error);
        } else if (!robot_file_.empty()) {
            ok = load_params_file(robot_file_, &loaded, &error);
        }
        if (!ok) {
            RCLCPP_FATAL(get_logger(), "参数加载失败：%s", error.c_str());
            throw std::runtime_error(error);
        }
        engine_ = std::make_unique<NavEngine>(loaded.astar, loaded.pursuit);
        engine_->options() = loaded.engine;

        if (!regions_file_.empty()) {
            std::vector<RectRegion> regions;
            if (!load_regions_file(regions_file_, &regions, &error)) {
                RCLCPP_FATAL(get_logger(), "区域表加载失败：%s", error.c_str());
                throw std::runtime_error(error);
            }
            engine_->set_preferred_regions(regions);
            RCLCPP_INFO(get_logger(), "区域表：%zu 块（隧道标为偏好）", regions.size());
        }
        RCLCPP_INFO(get_logger(), "车体半径 %.2f m，限速 %.2f m/s", loaded.engine.robot_radius,
                    loaded.pursuit.max_linear);

        cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);

        // 外部路径模式（2026-12-02）：有 path_topic 就不自己规划，只跟别人的线。
        if (!path_topic_.empty()) {
            const auto path_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
            path_sub_ = create_subscription<nav_msgs::msg::Path>(
                path_topic_, path_qos,
                [this](nav_msgs::msg::Path::SharedPtr msg) { on_external_path(*msg); });
            external_mode_ = true;
            RCLCPP_INFO(get_logger(), "外部路径模式：订阅 %s（本节点不自己规划）",
                        path_topic_.c_str());
        }

        // 地图用 transient_local：晚启动的节点也能拿到上一张。
        const auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
        map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
            "map", map_qos, [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg) { on_map(*msg); });
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "odom", 10, [this](nav_msgs::msg::Odometry::SharedPtr msg) { on_odom(*msg); });
        goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            "goal_pose", 1,
            [this](geometry_msgs::msg::PoseStamped::SharedPtr msg) { on_goal(*msg); });

        const auto period = std::chrono::duration<double>(period_s_);
        timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(period),
                                   [this]() { on_timer(); });
    }

  private:
    /// 占据栅格 → 代价图：-1 未知、>=65 视为墙（阈值与 nav2 的默认一致）。
    void on_map(const nav_msgs::msg::OccupancyGrid& msg) {
        const auto& info = msg.info;
        std::string error;
        if (!map_.init(static_cast<int>(info.width), static_cast<int>(info.height), info.resolution,
                       Vec2{info.origin.position.x, info.origin.position.y}, &error)) {
            RCLCPP_ERROR(get_logger(), "地图初始化失败：%s", error.c_str());
            return;
        }
        std::vector<uint8_t> values(static_cast<size_t>(info.width) *
                                    static_cast<size_t>(info.height));
        for (int y = 0; y < static_cast<int>(info.height); ++y) {
            for (int x = 0; x < static_cast<int>(info.width); ++x) {
                const int8_t value = msg.data[static_cast<size_t>(y) * info.width + x];
                uint8_t cost = kCostFree;
                if (value < 0) {
                    cost = kCostUnknown;
                } else if (value >= 65) {
                    cost = kCostLethal;
                }
                values[static_cast<size_t>(y) * static_cast<size_t>(info.width) +
                       static_cast<size_t>(x)] = cost;
            }
        }
        // 批量写入：逐格 set_cost 每次都要复制整张图（O(N)），512×352 整图要 ~0.9 s，
        // 会把 20 Hz 控制循环堵住、上一帧 cmd_vel 超出安全阀的检查窗口
        // （2026-12-15 review 实测发布间隔 0.81–0.90 s）。
        map_.set_layer(values);
        has_map_ = true;
        RCLCPP_INFO(get_logger(), "地图就绪：%d x %d，%.3f m/格", map_.width(), map_.height(),
                    map_.resolution());
        if (!external_mode_ && has_goal_ && has_pose_) {
            replan();
        }
    }

    void on_odom(const nav_msgs::msg::Odometry& msg) {
        const auto& p = msg.pose.pose.position;
        const auto& q = msg.pose.pose.orientation;
        pose_.x = p.x;
        pose_.y = p.y;
        // yaw（绕 z 轴）
        pose_.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        has_pose_ = true;
    }

    void on_external_path(const nav_msgs::msg::Path& msg) {
        if (engine_ == nullptr || msg.poses.size() < 2) {
            return;
        }
        diesel::nav::Path path;
        path.reserve(msg.poses.size());
        for (const auto& stamped : msg.poses) {
            const auto& p = stamped.pose.position;
            const auto& q = stamped.pose.orientation;
            const double yaw =
                std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
            path.push_back(diesel::nav::Pose2{p.x, p.y, yaw});
        }
        engine_->set_external_path(path);
        has_goal_ = true; // 外部路径也算有目标，否则定时器不会发指令
        RCLCPP_INFO(get_logger(), "收到外部路径：%zu 个点 → %.2f, %.2f", path.size(), path.back().x,
                    path.back().y);
    }

    void on_goal(const geometry_msgs::msg::PoseStamped& msg) {
        if (external_mode_) {
            RCLCPP_WARN(get_logger(), "外部路径模式下忽略 /goal_pose");
            return;
        }
        goal_.pose.x = msg.pose.position.x;
        goal_.pose.y = msg.pose.position.y;
        goal_.pose.yaw = std::atan2(2.0 * (msg.pose.orientation.w * msg.pose.orientation.z +
                                           msg.pose.orientation.x * msg.pose.orientation.y),
                                    1.0 - 2.0 * (msg.pose.orientation.y * msg.pose.orientation.y +
                                                 msg.pose.orientation.z * msg.pose.orientation.z));
        has_goal_ = true;
        RCLCPP_INFO(get_logger(), "新目标：(%.2f, %.2f)", goal_.pose.x, goal_.pose.y);
        if (has_map_ && has_pose_) {
            replan();
        } else {
            RCLCPP_WARN(get_logger(), "还缺%s，先记下目标", !has_map_ ? "地图" : "位姿");
        }
    }

    void replan() {
        if (engine_ == nullptr) {
            return;
        }
        const NavError error = engine_->set_goal(map_, goal_, pose_);
        if (error != NavError::kNone) {
            RCLCPP_ERROR(get_logger(), "规划失败 err=%d", static_cast<int>(error));
            return;
        }
        RCLCPP_INFO(get_logger(), "规划成功：%zu 个路径点", engine_->path().size());
    }

    void on_timer() {
        // 实际周期必须量出来，不能写死 `kPeriod`：规划一次要 0.3–0.8 s，节点实测 200 ms
        // 才发一次（≈5 Hz），而引擎按 50 ms 推进——安全阀只检查了指令前 50 ms 的运动，
        // 后面 150 ms 完全没检查，隔离回放里 4 条路有 2 条因此压上墙
        // （2026-12-11 review P1）。
        const auto now = std::chrono::steady_clock::now();
        double dt = period_s_; // 第一拍没有"上一拍"可量，用配置周期（不是写死的 0.05）
        if (has_last_tick_) {
            const double measured = std::chrono::duration<double>(now - last_tick_).count();
            // 上限 = 安全阀的检查窗口：再长说明这一拍被规划或别的东西卡住了，
            // 本轮只按窗口检查（多出来的那段时间没有检查 —— 见下面的告警）。
            dt = std::clamp(measured, 0.01, kSafetyCheckHorizonS);
            if (measured > kSafetyCheckHorizonS) {
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 1000,
                    "控制周期实测 %.3f s 超过安全阀的检查窗口 %.2f s："
                    "这段时间里上一帧指令没有被检查过（规划/地图更新拖慢了主循环）",
                    measured, kSafetyCheckHorizonS);
            }
        }
        last_tick_ = now;
        has_last_tick_ = true;

        geometry_msgs::msg::Twist cmd{}; // 默认零速
        if (engine_ != nullptr && has_map_ && has_pose_ && has_goal_) {
            VelocityCommand command{};
            const NavError error = engine_->step(map_, pose_, dt, &command);
            cmd.linear.x = command.vx;
            cmd.linear.y = command.vy;
            cmd.angular.z = command.omega;

            if (error != NavError::kNone && engine_->status() == NavStatus::kFailed) {
                RCLCPP_ERROR(get_logger(), "导航失败 err=%d", static_cast<int>(error));
                has_goal_ = false;
                cmd = geometry_msgs::msg::Twist{};
            } else if (engine_->status() == NavStatus::kReached) {
                RCLCPP_INFO(get_logger(), "到达目标");
                has_goal_ = false;
                cmd = geometry_msgs::msg::Twist{};
            }
        }

        // 诊断：每秒一行。卡住时靠这三个数分开"引擎判压墙"和"控制器不给前进"。
        static int dbg = 0;
        if (++dbg % 20 == 0) {
            RCLCPP_INFO(get_logger(),
                        "dbg (%.2f, %.2f, %+5.0f°)  cmd(v %+.3f w %+.2f)  弧比例 %.2f", pose_.x,
                        pose_.y, pose_.yaw * 57.29578, cmd.linear.x, cmd.angular.z,
                        engine_->last_arc_factor());
        }
        cmd_pub_->publish(cmd);
    }

    /// `control_rate` 的配置周期（秒）= 1 / rate。第一拍 dt 用它；之后用实测。
    double period_s_{0.05};

    /// 上一拍的时间戳：`step()` 的 dt 用它算，不再假设定时器准。
    std::chrono::steady_clock::time_point last_tick_{};
    bool has_last_tick_{false};

    std::string params_file_;
    std::string robot_file_;
    std::string regions_file_;
    std::string path_topic_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    std::unique_ptr<NavEngine> engine_;
    Costmap map_;
    NavGoal goal_;
    Pose2 pose_{};
    bool has_map_{false};
    bool has_pose_{false};
    bool has_goal_{false};
    bool external_mode_{false};
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace nav
} // namespace diesel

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
