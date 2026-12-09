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

#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"

#if DIESEL_NAV_WITH_DIAGNOSTICS
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#endif

#if DIESEL_NAV_WITH_LOCALIZATION_ROS
#include "diesel_localization_ros/msg/dynamic_obstacle_array.hpp"
#include "diesel_localization_ros/msg/localization_state.hpp"
#endif

#include "diesel/nav/costmap.hpp"
#include "diesel/nav/nav_engine.hpp"
#include "diesel/nav/nav_guards.hpp"
#include "diesel/nav/params.hpp"
#include "diesel/nav/regions.hpp"

namespace diesel {
namespace nav {

/// 纳秒 ↔ 秒的换算，只在本文件用。
constexpr int64_t kNanosPerSecond = 1'000'000'000;

class NavNode : public rclcpp::Node {
  public:
    NavNode() : rclcpp::Node("diesel_navigation") {
        params_file_ = declare_parameter<std::string>("params_file", "");
        robot_file_ = declare_parameter<std::string>("robot_file", "");
        regions_file_ = declare_parameter<std::string>("regions_file", "");
        path_topic_ = declare_parameter<std::string>("path_topic", "");
        const double rate = declare_parameter<double>("control_rate", 20.0);
        localization_state_topic_ =
            declare_parameter<std::string>("localization_state_topic", "localization/state");
        dynamic_obstacles_topic_ =
            declare_parameter<std::string>("dynamic_obstacles_topic", "dynamic_obstacles");
        goal_guard_.configure(
            GoalGuardOptions{declare_parameter<std::string>("map_frame", "map"),
                             seconds_to_ns(declare_parameter<double>("goal_max_age", 0.5))});
        PoseGuardOptions pose_options;
        pose_options.pose_timeout_ns =
            seconds_to_ns(declare_parameter<double>("pose_timeout", 0.25));
        pose_options.health_timeout_ns =
            seconds_to_ns(declare_parameter<double>("health_timeout", 0.5));
#if DIESEL_NAV_WITH_LOCALIZATION_ROS
        // 接了定位健康就要它放行；没接（或用 stub 后端）时退化为只看 odom 新鲜度。
        pose_options.health_required = true;
#endif
        pose_guard_.configure(pose_options);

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
#if DIESEL_NAV_WITH_DIAGNOSTICS
        status_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(
            "nav/status", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
#endif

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

#if DIESEL_NAV_WITH_LOCALIZATION_ROS
        localization_sub_ = create_subscription<diesel_localization_ros::msg::LocalizationState>(
            localization_state_topic_, rclcpp::QoS(rclcpp::KeepLast(1)),
            [this](diesel_localization_ros::msg::LocalizationState::SharedPtr msg) {
                on_localization_state(*msg);
            });
        obstacle_sub_ = create_subscription<diesel_localization_ros::msg::DynamicObstacleArray>(
            dynamic_obstacles_topic_, rclcpp::QoS(rclcpp::KeepLast(1)),
            [this](diesel_localization_ros::msg::DynamicObstacleArray::SharedPtr msg) {
                on_dynamic_obstacles(*msg);
            });
        RCLCPP_INFO(get_logger(), "定位健康：订阅 %s / %s（pose_valid 是唯一放行条件）",
                    localization_state_topic_.c_str(), dynamic_obstacles_topic_.c_str());
#else
        RCLCPP_WARN(get_logger(), "未编译 localization 适配（找不到 diesel_localization_ros）："
                                  "只按 odom 新鲜度守门");
#endif

        const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, rate));
        timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(period),
                                   [this]() { on_timer(); });
    }

  private:
    /// 秒 → 纳秒。
    static int64_t seconds_to_ns(double seconds) {
        return static_cast<int64_t>(seconds * static_cast<double>(kNanosPerSecond));
    }

    /// 消息头里的时间戳（纳秒）；零时间戳返回 0，由调用方换成"现在"。
    static int64_t header_ns(const std_msgs::msg::Header& header) {
        return static_cast<int64_t>(header.stamp.sec) * kNanosPerSecond +
               static_cast<int64_t>(header.stamp.nanosec);
    }

    int64_t now_ns() const {
        return now().nanoseconds();
    }

    /// 占据栅格 → 代价图：-1 未知、>=65 视为墙（阈值与 nav2 的默认一致）。
    void on_map(const nav_msgs::msg::OccupancyGrid& msg) {
        const auto& info = msg.info;
        std::string error;
        if (!map_.init(static_cast<int>(info.width), static_cast<int>(info.height), info.resolution,
                       Vec2{info.origin.position.x, info.origin.position.y}, &error)) {
            RCLCPP_ERROR(get_logger(), "地图初始化失败：%s", error.c_str());
            return;
        }
        for (int y = 0; y < static_cast<int>(info.height); ++y) {
            for (int x = 0; x < static_cast<int>(info.width); ++x) {
                const int8_t value = msg.data[static_cast<size_t>(y) * info.width + x];
                uint8_t cost = kCostFree;
                if (value < 0) {
                    cost = kCostUnknown;
                } else if (value >= 65) {
                    cost = kCostLethal;
                }
                map_.set_cost(x, y, cost);
            }
        }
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
        int64_t stamp = header_ns(msg.header);
        if (stamp == 0) {
            // 有些回放/仿真源不带 header.stamp：按"收到即现在"处理，但要说出来。
            RCLCPP_WARN_ONCE(get_logger(), "odom 没带 header.stamp，按收到时刻计新鲜度");
            stamp = now_ns();
        }
        pose_guard_.on_odom(stamp);
        has_pose_ = true;
    }

#if DIESEL_NAV_WITH_LOCALIZATION_ROS
    /// L3 定位健康：pose_valid 是导航消费位姿的唯一放行条件（见 LocalizationState.msg 契约）。
    void on_localization_state(const diesel_localization_ros::msg::LocalizationState& msg) {
        int64_t stamp = header_ns(msg.header);
        if (stamp == 0) {
            stamp = now_ns();
        }
        pose_guard_.on_health(msg.pose_valid, stamp);
        localization_state_ = msg.state;
        confidence_ = msg.confidence;
        if (!msg.pose_valid) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "定位报告位姿不可用（state=%u, confidence=%.2f）：%s",
                                 static_cast<unsigned>(msg.state), msg.confidence,
                                 msg.reason.c_str());
        }
    }

    /// L3 动态障碍：只取几何（圆心 + 半径），不解释语义（设计 §2.1）。
    void on_dynamic_obstacles(const diesel_localization_ros::msg::DynamicObstacleArray& msg) {
        int64_t stamp = header_ns(msg.header);
        if (stamp == 0) {
            stamp = now_ns();
        }
        std::vector<DynamicObstacle> obstacles;
        obstacles.reserve(msg.obstacles.size());
        for (const auto& item : msg.obstacles) {
            // size 是外包尺寸：取较长边的一半当等效半径，退回默认 0.1 m。
            const double half = 0.5 * std::max(item.size.x, item.size.y);
            DynamicObstacle obstacle;
            obstacle.center = Vec2{item.centroid.x, item.centroid.y};
            obstacle.radius = half > 0.0 ? half : 0.1;
            obstacle.stamp_ns = stamp;
            obstacles.push_back(obstacle);
        }
        map_.stamp_obstacles(obstacles);
        obstacle_count_ = obstacles.size();
    }
#endif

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
        std::string reason;
        int64_t stamp = header_ns(msg.header);
        if (stamp == 0) {
            stamp = now_ns();
        }
        const GoalVerdict verdict =
            goal_guard_.check(msg.header.frame_id, stamp, now_ns(), &reason);
        if (verdict == GoalVerdict::kRejectFrame) {
            // 坐标系错了，整条目标都不能用：按另一张地图规划出来的线比撞墙更难查。
            RCLCPP_ERROR(get_logger(), "拒绝目标：%s", reason.c_str());
            return;
        }
        if (verdict == GoalVerdict::kRejectStale) {
            RCLCPP_WARN(get_logger(), "拒绝目标：%s", reason.c_str());
            return;
        }
        if (verdict == GoalVerdict::kAcceptUnknownStamp) {
            RCLCPP_WARN(get_logger(), "%s", reason.c_str());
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

    /// 位姿能不能用的唯一开关：超时 / pose_valid / 健康超时。
    /// 顺带把 `has_pose_` 复位（审计 §5.2：旧实现只置 true，永不复位）。
    bool pose_allowed(std::string* reason) {
        const bool allowed = pose_guard_.allow(now_ns(), reason);
        has_pose_ = allowed;
        return allowed;
    }

    /// "能用/不能用"翻转时发一条诊断，不刷屏。
    void report_health(bool allowed, const std::string& reason) {
        if (allowed == control_allowed_ && health_reported_) {
            return;
        }
        control_allowed_ = allowed;
        health_reported_ = true;
        if (allowed) {
            RCLCPP_INFO(get_logger(), "闭环控制恢复：位姿可用");
        } else {
            RCLCPP_WARN(get_logger(), "停止闭环控制：%s", reason.c_str());
        }
#if DIESEL_NAV_WITH_DIAGNOSTICS
        if (status_pub_ != nullptr) {
            diagnostic_msgs::msg::DiagnosticStatus status;
            status.name = "diesel_navigation/pose";
            status.hardware_id = "localization";
            status.level = allowed ? diagnostic_msgs::msg::DiagnosticStatus::OK
                                   : diagnostic_msgs::msg::DiagnosticStatus::ERROR;
            status.message = allowed ? "位姿可用" : reason;
            status_pub_->publish(status);
        }
#endif
    }

    void on_timer() {
        geometry_msgs::msg::Twist cmd{}; // 默认零速
        std::string reason;
        const bool allowed = pose_allowed(&reason);
        report_health(allowed, reason);

        if (allowed && engine_ != nullptr && has_map_ && has_goal_) {
            VelocityCommand command{};
            const NavError error = engine_->step(map_, pose_, kPeriod, &command);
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
        } else if (!allowed) {
            // 位姿不可用：既不能规划也不能跟踪，明确停住而不是拿旧位姿继续跑。
            cmd = geometry_msgs::msg::Twist{};
        }

        // 诊断：每秒一行。卡住时靠这三个数分开"引擎判压墙"和"控制器不给前进"。
        static int dbg = 0;
        if (++dbg % 20 == 0) {
            RCLCPP_INFO(get_logger(),
                        "dbg (%.2f, %.2f, %+5.0f°)  cmd(v %+.3f w %+.2f)  弧比例 %.2f  障碍 %zu",
                        pose_.x, pose_.y, pose_.yaw * 57.29578, cmd.linear.x, cmd.angular.z,
                        engine_->last_arc_factor(), obstacle_count_);
        }
        cmd_pub_->publish(cmd);
    }

    static constexpr double kPeriod = 0.05; ///< 与 control_rate 默认值一致（20 Hz）

    std::string params_file_;
    std::string robot_file_;
    std::string regions_file_;
    std::string path_topic_;
    std::string localization_state_topic_;
    std::string dynamic_obstacles_topic_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    std::unique_ptr<NavEngine> engine_;
    Costmap map_;
    NavGoal goal_;
    Pose2 pose_{};
    PoseGuard pose_guard_{};
    GoalGuard goal_guard_{};
    bool has_map_{false};
    bool has_pose_{false};
    bool has_goal_{false};
    bool external_mode_{false};
    bool control_allowed_{true};
    bool health_reported_{false};
    size_t obstacle_count_{0};
#if DIESEL_NAV_WITH_LOCALIZATION_ROS
    uint8_t localization_state_{0};
    double confidence_{0.0};
    rclcpp::Subscription<diesel_localization_ros::msg::LocalizationState>::SharedPtr
        localization_sub_;
    rclcpp::Subscription<diesel_localization_ros::msg::DynamicObstacleArray>::SharedPtr
        obstacle_sub_;
#endif
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
#if DIESEL_NAV_WITH_DIAGNOSTICS
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr status_pub_;
#endif
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace nav
} // namespace diesel
