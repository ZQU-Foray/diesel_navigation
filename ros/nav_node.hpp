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
//   map                 nav_msgs/OccupancyGrid       （transient_local，晚到的节点也能拿到）
//   odom                nav_msgs/Odometry            （取位姿；TF 以后再说）
//   goal_pose           geometry_msgs/PoseStamped    （RViz 的 "2D Goal Pose" 默认话题；带
//   frame/stamp 守卫） path_topic          nav_msgs/Path （可选，外部路径模式；设了就不自己规划）
//   localization/state  diesel_localization_ros/LocalizationState（可选，pose_valid 是放行条件）
//   dynamic_obstacles   diesel_localization_ros/DynamicObstacleArray（可选，动态层）
// 发布：
//   cmd_vel    geometry_msgs/Twist
//   nav/status diagnostic_msgs/DiagnosticStatus（只在"能用/不能用"翻转时发一条）
//
// 参数：
//   params_file              通用参数 YAML（同 config/shared.yaml）
//   robot_file               车种覆盖 YAML（同 config/rmul_2027.yaml）
//   regions_file             区域表（隧道）；空表示不用
//   path_topic               外部路径话题；空 = 自己规划
//   control_rate             控制周期（Hz），默认 20；**必须 2–100 Hz**
//   pose_timeout             odom 最大年龄（秒），默认 0.25
//   health_timeout           localization/state 最大年龄（秒），默认 0.5
//   goal_max_age             goal_pose 最大年龄（秒），默认 0.5
//   map_frame                目标必须在这个坐标系里，默认 "map"
//   localization_state_topic 定位健康话题，默认 "localization/state"
//   dynamic_obstacles_topic  动态障碍话题，默认 "localization/dynamic_obstacles"
//                            （diesel_localization 发布的就是这个名字，见其 README）
//
// 设计取舍：
// - 位姿仍吃 odom；`localization/state` 的 `pose_valid` 只当**放行条件**，不改数据源
//   （PR #4 四条守卫：位姿超时 / pose_valid / 目标帧 / 动态障碍）。
// - odom 与健康消息的"新鲜度"用**到达时刻 + steady_clock**（与看门狗同一时钟，避免 ROS 时钟域
//   不一致导致的误判；消息自带 stamp 只在目标守卫里做"积压/回放"检查）。
// - 看门狗跑在另一个回调组：主循环被规划/地图堵住时也能把 `cmd_vel` 归零（PR #6）。

#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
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

#include "diesel/nav/command_guard.hpp"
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
    explicit NavNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : rclcpp::Node("diesel_navigation", options) {
        params_file_ = declare_parameter<std::string>("params_file", "");
        robot_file_ = declare_parameter<std::string>("robot_file", "");
        regions_file_ = declare_parameter<std::string>("regions_file", "");
        path_topic_ = declare_parameter<std::string>("path_topic", "");
        const double rate = declare_parameter<double>("control_rate", 20.0);
        const double pose_timeout = declare_parameter<double>("pose_timeout", kPoseTimeoutS);
        const double health_timeout = declare_parameter<double>("health_timeout", 0.5);
        const double goal_max_age = declare_parameter<double>("goal_max_age", 0.5);
        if (!(pose_timeout > 0.0) || !(health_timeout > 0.0) || !(goal_max_age > 0.0)) {
            RCLCPP_FATAL(
                get_logger(),
                "pose_timeout / health_timeout / goal_max_age 必须为正（当前 %.3f / %.3f / %.3f）",
                pose_timeout, health_timeout, goal_max_age);
            throw std::runtime_error("pose/health/goal timeout must be positive");
        }
        pose_timeout_s_ = pose_timeout;
        localization_state_topic_ =
            declare_parameter<std::string>("localization_state_topic", "localization/state");
        dynamic_obstacles_topic_ = declare_parameter<std::string>("dynamic_obstacles_topic",
                                                                  "localization/dynamic_obstacles");
        goal_guard_.configure(GoalGuardOptions{declare_parameter<std::string>("map_frame", "map"),
                                               seconds_to_ns(goal_max_age)});
        PoseGuardOptions pose_options;
        pose_options.pose_timeout_ns = seconds_to_ns(pose_timeout);
        pose_options.health_timeout_ns = seconds_to_ns(health_timeout);
#if DIESEL_NAV_WITH_LOCALIZATION_ROS
        // 接了定位健康就要它放行；没接（或用 stub 后端）时退化为只看 odom 新鲜度。
        pose_options.health_required = true;
#endif
        pose_guard_.configure(pose_options);

        // 速度指令在下一拍之前一直有效，而安全阀一次最多检查 kSafetyCheckHorizonS 秒的运动：
        // 周期比这个窗口长，多出来的那段就没人看过（2026-12-15 review P0：1 Hz 时 0.876 s
        // 压上墙）。与其悄悄限 dt 让配置「看起来支持」，不如直接拒绝。
        std::string rate_error;
        if (!validate_control_rate(rate, &rate_error)) {
            RCLCPP_FATAL(get_logger(), "%s", rate_error.c_str());
            throw std::runtime_error(rate_error);
        }
        period_s_ = 1.0 / rate;
        command_guard_.configure({pose_timeout_s_, kCommandSlackS});
        // 看门狗跑在另一个回调组 / 另一个线程上：主循环被规划（0.3–0.95 s）或地图更新堵住时，
        // 它照样能把 cmd_vel 归零，保证指令不会活过安全阀检查过的窗口。
        control_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        watchdog_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        rclcpp::SubscriptionOptions control_options;
        control_options.callback_group = control_group_;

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
        // 安全阀的扫描窗口把「看门狗 deadline 后最多再等一个轮询周期」也算进去，
        // 这样「检查过的窗口」= 指令最坏存活窗口（见 kCommandSlackS / kWatchdogPollS）。
        engine_->options().safety_window_extra_s = kCommandSlackS + kWatchdogPollS;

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
                [this](nav_msgs::msg::Path::SharedPtr msg) { on_external_path(*msg); },
                control_options);
            external_mode_ = true;
            RCLCPP_INFO(get_logger(), "外部路径模式：订阅 %s（本节点不自己规划）",
                        path_topic_.c_str());
        }

        // 地图用 transient_local：晚启动的节点也能拿到上一张。
        const auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
        map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
            "map", map_qos, [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg) { on_map(*msg); },
            control_options);
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "odom", 10, [this](nav_msgs::msg::Odometry::SharedPtr msg) { on_odom(*msg); },
            control_options);
        goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            "goal_pose", 1,
            [this](geometry_msgs::msg::PoseStamped::SharedPtr msg) { on_goal(*msg); },
            control_options);

#if DIESEL_NAV_WITH_LOCALIZATION_ROS
        localization_sub_ = create_subscription<diesel_localization_ros::msg::LocalizationState>(
            localization_state_topic_, rclcpp::QoS(rclcpp::KeepLast(1)),
            [this](diesel_localization_ros::msg::LocalizationState::SharedPtr msg) {
                on_localization_state(*msg);
            },
            control_options);
        obstacle_sub_ = create_subscription<diesel_localization_ros::msg::DynamicObstacleArray>(
            dynamic_obstacles_topic_, rclcpp::QoS(rclcpp::KeepLast(1)),
            [this](diesel_localization_ros::msg::DynamicObstacleArray::SharedPtr msg) {
                on_dynamic_obstacles(*msg);
            },
            control_options);
        RCLCPP_INFO(get_logger(), "定位健康：订阅 %s / %s（pose_valid 是唯一放行条件）",
                    localization_state_topic_.c_str(), dynamic_obstacles_topic_.c_str());
#else
        RCLCPP_WARN(get_logger(), "未编译 localization 适配（找不到 diesel_localization_ros）："
                                  "只按 odom 新鲜度守门");
#endif

        const auto period = std::chrono::duration<double>(period_s_);
        timer_ = create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(period), [this]() { on_timer(); },
            control_group_);
        // 看门狗轮询：主线程被堵住时，最迟在 deadline + 一个轮询周期后归零 cmd_vel。
        watchdog_timer_ = create_wall_timer(
            std::chrono::duration<double>(kWatchdogPollS), [this]() { on_watchdog(); },
            watchdog_group_);
        // 动态障碍消息断流后的独立过期检查：消息停了也要在 500 ms 后把动态层清掉
        // （2026-12-31 review P2：以前只有收到下一条障碍消息时才会过滤过期）。
        obstacle_expiry_timer_ = create_wall_timer(
            std::chrono::duration<double>(kObstacleExpiryPollS),
            [this]() { on_obstacle_expiry_timer(); }, control_group_);
    }

    /// 最近一帧动态障碍的条数（0 = 空帧 / 还没收到）。
    /// 只读；进程内验收用它验证「不传 dynamic_obstacles_topic」时的默认话题接线。
    std::size_t dynamic_obstacle_count() const {
        return obstacle_count_;
    }

    /// 当前代价图（只读）。验收用它确认动态障碍确实盖进了代价图动态层。
    const Costmap& costmap() const {
        return map_;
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

    /// ROS 时间（仅目标守卫用：目标 stamp 是 ROS 时钟，和节点 now 同域）。
    int64_t now_ns() const {
        return now().nanoseconds();
    }

    /// 看门狗 / 主线程 / 位姿守卫共用的单调时钟，不用 ROS 时钟（`/clock` 仿真下不会冻结）。
    static int64_t steady_now_ns() {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }

    /// 占据栅格 → 代价图：-1 未知、>=65 视为墙（阈值与 nav2 的默认一致）。
    void on_map(const nav_msgs::msg::OccupancyGrid& msg) {
        const auto& info = msg.info;
        const size_t expect = static_cast<size_t>(info.width) * static_cast<size_t>(info.height);
        if (expect == 0 || msg.data.size() != expect) {
            RCLCPP_ERROR(get_logger(),
                         "地图数据长度不符：%u x %u 需要 %zu 格，收到 %zu 格，忽略这一张",
                         info.width, info.height, expect, msg.data.size());
            return; // 越界读 msg.data 会踩内存
        }
        std::vector<uint8_t> values(expect);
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
        // 与上一张完全相同（有的上游会按周期重发同一张图）：什么都不做。
        // 否则每条 /map 都在控制线程里重规划一次（0.3–0.95 s），还把控制器和接管状态清掉。
        const Vec2 origin{info.origin.position.x, info.origin.position.y};
        if (has_map_ && static_cast<int>(info.width) == last_map_w_ &&
            static_cast<int>(info.height) == last_map_h_ &&
            info.resolution == last_map_resolution_ && origin.x == last_map_origin_.x &&
            origin.y == last_map_origin_.y && values == last_map_values_) {
            return;
        }
        std::string error;
        if (!map_.init(static_cast<int>(info.width), static_cast<int>(info.height), info.resolution,
                       origin, &error)) {
            RCLCPP_ERROR(get_logger(), "地图初始化失败：%s", error.c_str());
            return;
        }
        // 批量写入：逐格 set_cost 每次都要复制整张图（O(N)），512×352 整图要 ~0.9 s，
        // 会把 20 Hz 控制循环堵住、上一帧 cmd_vel 超出安全阀的检查窗口
        // （2026-12-15 review 实测发布间隔 0.81–0.90 s）。
        map_.set_layer(values);
        last_map_w_ = static_cast<int>(info.width);
        last_map_h_ = static_cast<int>(info.height);
        last_map_resolution_ = info.resolution;
        last_map_origin_ = origin;
        last_map_values_ = values;
        has_map_ = true;
        RCLCPP_INFO(get_logger(), "地图就绪：%d x %d，%.3f m/格", map_.width(), map_.height(),
                    map_.resolution());
        // 静态图重建（init + set_layer）会丢掉动态层：把仍在有效期内的动态障碍按原始到达时刻补回来
        // （2026-12-31 review P1：以前地图一更新，未到 500 ms 的障碍也会立即消失）。
        sync_dynamic_layer(true);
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
        // 位姿新鲜度用到达时刻 + steady_clock（与 CommandGuard/看门狗同一时钟；消息 stamp 不参与，
        // 避免仿真/回放时 ROS 时钟与系统时钟域不一致导致误判）。目标 stamp 的校验在 GoalGuard 里。
        const int64_t arrival_ns = steady_now_ns();
        {
            std::lock_guard<std::mutex> lock(cmd_mutex_);
            pose_guard_.on_odom(arrival_ns);
            command_guard_.on_odom(arrival_ns);
        }
        // 目标比第一帧位姿先到：on_goal/on_map 都会因为"还缺位姿"跳过规划，这里补一次。
        // 不补的话引擎一直停在 kIdle，step() 只会回 kInvalidInput，车永远不动
        // （map 是 transient_local 只来一次，也不会再触发 on_map 的补规划）。
        const bool first_pose = !has_pose_;
        has_pose_ = true;
        if (first_pose && has_goal_ && has_map_ && !external_mode_) {
            RCLCPP_INFO(get_logger(), "位姿就绪，补做之前挂起目标的规划");
            replan();
        }
    }

#if DIESEL_NAV_WITH_LOCALIZATION_ROS
    /// L3 定位健康：pose_valid 是导航消费位姿的唯一放行条件（见 LocalizationState.msg 契约）。
    void on_localization_state(const diesel_localization_ros::msg::LocalizationState& msg) {
        {
            // 看门狗线程也会读 PoseGuard（10 ms 轮询），与主线程共用 cmd_mutex_。
            std::lock_guard<std::mutex> lock(cmd_mutex_);
            pose_guard_.on_health(msg.pose_valid, steady_now_ns());
        }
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
    /// 过期按"到达时刻 + 500 ms"（Costmap 默认 obstacle_timeout_ns_）处理；空数组回到无动态层。
    /// 输入防护（2026-12-31 review P2）：NaN/Inf 圆心或尺寸、负尺寸、圆心不在图上的一条会被丢弃；
    /// 等效半径超过上限的截断到上限（不整条丢：定位契约不对 size 作上限保证）。
    /// 最近一帧有效障碍与到达时刻记住（`dynamic_obstacles_`），静态图更新后补盖、断流时由独立定时器过期。
    void on_dynamic_obstacles(const diesel_localization_ros::msg::DynamicObstacleArray& msg) {
        const int64_t arrival_ns = steady_now_ns();
        std::vector<DynamicObstacle> obstacles;
        obstacles.reserve(msg.obstacles.size());
        size_t rejected = 0;
        const Vec2 origin = map_.origin();
        const double max_x = origin.x + static_cast<double>(map_.width()) * map_.resolution();
        const double max_y = origin.y + static_cast<double>(map_.height()) * map_.resolution();
        for (const auto& item : msg.obstacles) {
            // size 是外包尺寸：取较长边的一半当等效半径；NaN/Inf/负尺寸/过大半径在守卫里丢掉。
            DynamicObstacle obstacle;
            if (!sanitize_dynamic_obstacle(item.centroid.x, item.centroid.y, item.size.x,
                                           item.size.y, dynamic_obstacle_options_, &obstacle)) {
                ++rejected;
                continue;
            }
            // 圆心必须在图内：画不到图外，也不让它进 `world_to_grid` 的 int 转换（极大值会溢出）。
            if (map_.width() <= 0 || map_.height() <= 0 || obstacle.center.x < origin.x ||
                obstacle.center.x >= max_x || obstacle.center.y < origin.y ||
                obstacle.center.y >= max_y) {
                ++rejected;
                continue;
            }
            // 与 stamp_obstacles 的 now 同一口径（steady_clock 到达时刻）。
            obstacle.stamp_ns = arrival_ns;
            obstacles.push_back(obstacle);
        }
        map_.stamp_obstacles(obstacles, arrival_ns);
        obstacle_count_ = obstacles.size();
        dynamic_obstacles_ = obstacles;
        dynamic_obstacles_expire_ns_ = obstacles.empty() ? 0 : arrival_ns + kObstacleTimeoutNs;
        if (rejected > 0) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "丢弃 %zu 条非法动态障碍（NaN/Inf、负尺寸或圆心不在图上）",
                                 rejected);
        }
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
        // stamp=0 原样交给 GoalGuard：它返回 kAcceptUnknownStamp（警告但接受，RViz 可能不带）。
        // 不要在这里换成 now —— 那样「无时间戳」分支和那条警告就永远走不到了。
        const int64_t stamp = header_ns(msg.header);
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

    /// 位姿能不能用的唯一熔断：odom 超时 / pose_valid / 健康超时（PoseGuard）。
    /// **调用方须持有 `cmd_mutex_`**：看门狗线程（10 ms）也会判它（2026-12-31 review P1）。
    bool pose_allowed_locked(int64_t now_ns, std::string* reason) const {
        return pose_guard_.allow(now_ns, reason);
    }

    /// "能用/不能用"翻转时发一条诊断，不刷屏。调用方须持有 `cmd_mutex_`。
    void report_health_locked(bool allowed, const std::string& reason) {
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

        // 位姿守卫（PR #4）：odom 超时 / pose_valid=false / 健康超时 → 不闭环、按零速发。
        // 立即归零与翻转上报在独立看门狗里（10 ms 轮询，不受控制周期限制；2026-12-31 review P1）；
        // 这里再判一遍，只是不让主循环拿旧位姿算指令。
        std::string pose_reason;
        bool allowed = false;
        {
            std::lock_guard<std::mutex> lock(cmd_mutex_);
            allowed = pose_allowed_locked(steady_now_ns(), &pose_reason);
            report_health_locked(allowed, pose_reason);
        }
        if (!allowed && has_goal_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "位姿不可用：%s",
                                 pose_reason.c_str());
        }
        geometry_msgs::msg::Twist cmd{}; // 默认零速
        if (allowed && engine_ != nullptr && has_map_ && has_pose_ && has_goal_) {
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

        // 诊断：每 20 拍一行（20 Hz 时约 1 s
        // 一行）。卡住时靠这三个数分开"引擎判压墙"和"控制器不给前进"。
        static int dbg = 0;
        if (++dbg % 20 == 0) {
            RCLCPP_INFO(get_logger(),
                        "dbg (%.2f, %.2f, %+5.0f°)  cmd(v %+.3f w %+.2f)  弧比例 %.2f  障碍 %zu",
                        pose_.x, pose_.y, pose_.yaw * 57.29578, cmd.linear.x, cmd.angular.z,
                        engine_->last_arc_factor(), obstacle_count_);
        }
        publish_cmd(cmd, dt);
    }

    /// 指令的抖动余量（秒）：deadline = 发布时刻 + dt + 这个余量，给定时器抖动留的。
    /// 看门狗还要最多等一个轮询周期（`kWatchdogPollS`）才会发现过期 → 指令最坏活
    /// `dt + kCommandSlackS + kWatchdogPollS`；引擎的安全阀扫描窗口按这个和开
    /// （`Options::safety_window_extra_s`），检查窗口与存活窗口对齐。
    static constexpr double kCommandSlackS = 0.01;
    /// 看门狗轮询周期（秒）：deadline 过期后最多再这么久才发出零速。
    static constexpr double kWatchdogPollS = 0.01;
    /// 位姿（odom）最长允许不更新多久（秒）的默认值：250 ms 是决策侧/PR #4 `PoseGuard` 的同口径
    /// （20 Hz × 5 帧）。超了就零速，不拿冻结位姿闭环。
    static constexpr double kPoseTimeoutS = 0.25;
    /// 动态障碍断流过期检查周期（秒）：障碍寿命 500 ms，20 ms 查一次足够。
    static constexpr double kObstacleExpiryPollS = 0.02;
    /// 动态障碍寿命（ns）= Costmap 默认 `obstacle_timeout_ns_`（500 ms）。
    static constexpr int64_t kObstacleTimeoutNs = 500'000'000;

    /// 发布本拍指令，并记下"最迟什么时候必须被刷新"。
    void publish_cmd(const geometry_msgs::msg::Twist& cmd, double dt) {
        const int64_t now = steady_now_ns();
        const bool nonzero = cmd.linear.x != 0.0 || cmd.linear.y != 0.0 || cmd.angular.z != 0.0;
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        command_guard_.on_publish(now, dt, nonzero);
        cmd_pub_->publish(cmd);
    }

    /// 让代价图的动态层与「最近一帧有效障碍 + 到达时刻」对齐。只从控制回调组调用
    /// （`on_map` / `on_obstacle_expiry_timer`，两者与 `on_timer` 互斥，`map_` 不会并发写）。
    /// @param restamp 静态图刚重建（`set_layer` 丢掉了动态层）→ 有效期内的障碍要重新盖一遍；
    ///                false → 只做断流过期检查（没过期不碰代价图，免得白白涨 `content_version`）。
    void sync_dynamic_layer(bool restamp) {
        if (dynamic_obstacles_.empty()) {
            dynamic_obstacles_expire_ns_ = 0;
            return;
        }
        const int64_t now = steady_now_ns();
        if (now >= dynamic_obstacles_expire_ns_) {
            // 到期 / 消息断流：清掉动态层，忘掉这批障碍。
            dynamic_obstacles_.clear();
            dynamic_obstacles_expire_ns_ = 0;
            obstacle_count_ = 0;
            map_.stamp_obstacles({}, now);
            return;
        }
        if (restamp) {
            // 保留原始 `stamp_ns`（到达时刻）：stamp_obstacles 用 "now - stamp <= 500 ms" 判活。
            map_.stamp_obstacles(dynamic_obstacles_, now);
            obstacle_count_ = dynamic_obstacles_.size();
        }
    }

    /// 动态障碍消息断流时的独立过期检查（20 ms；2026-12-31 review P2：
    /// 以前只发一帧然后停发，超过 500 ms 障碍还在，只有显式空数组才清）。
    void on_obstacle_expiry_timer() {
        sync_dynamic_layer(false);
    }

    /// 看门狗（另一个线程，10 ms 轮询）：
    /// 1. 位姿守卫（PoseGuard）不可用（odom 超时 / pose_valid=false / 健康断流）→
    /// **立刻**归零并上报，
    ///    不等下一拍（2026-12-31 review P1：2 Hz 下原来要 461–481 ms，80 ms 短失效甚至没反应）；
    /// 2. 主循环超过 `dt + 余量` 没刷新指令 → 归零（2026-12-15 review P0）；
    /// 3. odom 断流超过 `pose_timeout` → 归零（2026-12-18 review P1）。
    void on_watchdog() {
        const int64_t now = steady_now_ns();
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        std::string pose_reason;
        const bool allowed = pose_allowed_locked(now, &pose_reason);
        report_health_locked(allowed, pose_reason);
        if (!allowed) {
            if (!pose_stop_sent_) {
                // 位姿失效立刻归零：同时清掉 CommandGuard 的 deadline / 非零标记，下面 poll
                // 不再重复报。
                geometry_msgs::msg::Twist zero{};
                command_guard_.on_publish(now, 0.0, false);
                cmd_pub_->publish(zero);
                pose_stop_sent_ = true;
                RCLCPP_WARN(get_logger(), "位姿不可用（%s）：看门狗把 cmd_vel 归零（不等控制周期）",
                            pose_reason.c_str());
            }
        } else {
            pose_stop_sent_ = false;
        }
        const CommandGuard::Trigger trigger = command_guard_.poll(now);
        if (trigger == CommandGuard::Trigger::kNone) {
            return;
        }
        geometry_msgs::msg::Twist zero{};
        cmd_pub_->publish(zero);
        if (trigger == CommandGuard::Trigger::kPoseTimeout) {
            RCLCPP_WARN(get_logger(),
                        "odom 超过 %.2f s 没更新：看门狗把 cmd_vel 归零（不等控制周期）",
                        pose_timeout_s_);
        } else {
            RCLCPP_WARN(get_logger(),
                        "主循环超过安全阀检查窗口没有刷新指令：看门狗把 cmd_vel 归零");
        }
    }

    /// `control_rate` 的配置周期（秒）= 1 / rate。第一拍 dt 用它；之后用实测。
    double period_s_{0.05};
    /// 位姿超时（秒，参数 `pose_timeout`）：PoseGuard 与 CommandGuard 同口径。
    double pose_timeout_s_{kPoseTimeoutS};

    /// 上一拍的时间戳：`step()` 的 dt 用它算，不再假设定时器准。
    std::chrono::steady_clock::time_point last_tick_{};
    bool has_last_tick_{false};

    std::string params_file_;
    std::string robot_file_;
    std::string regions_file_;
    std::string path_topic_;
    std::string localization_state_topic_;
    std::string dynamic_obstacles_topic_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    std::unique_ptr<NavEngine> engine_;
    Costmap map_;
    /// 上一张地图的指纹（宽高/分辨率/原点/像素）：内容完全相同的重发直接跳过。
    int last_map_w_{0};
    int last_map_h_{0};
    double last_map_resolution_{0.0};
    Vec2 last_map_origin_{};
    std::vector<uint8_t> last_map_values_;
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
    /// 看门狗在「位姿不可用」时是否已经发过零速（防每 10 ms 重复发）；受 `cmd_mutex_` 保护。
    bool pose_stop_sent_{false};
    size_t obstacle_count_{0};
    /// 最近一帧有效动态障碍（带到达时刻）：静态图更新后补盖 / 断流过期用。控制回调组内访问。
    std::vector<DynamicObstacle> dynamic_obstacles_;
    /// 这批动态障碍的到期时刻（steady_clock ns = 到达时刻 + kObstacleTimeoutNs）；0 = 当前没有。
    int64_t dynamic_obstacles_expire_ns_{0};
    /// 动态障碍几何的输入防护选项（默认半径 0.1 m / 半径上限 1.0 m，见 `nav_guards.hpp`）。
    DynamicObstacleOptions dynamic_obstacle_options_{};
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
    /// 控制回调（订阅 + 主定时器）与看门狗分属两个互斥组，由多线程执行器并发跑。
    rclcpp::CallbackGroup::SharedPtr control_group_;
    rclcpp::CallbackGroup::SharedPtr watchdog_group_;
    rclcpp::TimerBase::SharedPtr watchdog_timer_;
    /// 动态障碍断流过期检查（控制回调组，20 ms；2026-12-31 review P2）。
    rclcpp::TimerBase::SharedPtr obstacle_expiry_timer_;
    /// 看门狗共享状态（`CommandGuard`：最近 odom 时刻 / 指令刷新期限 / 是否非零）。
    /// 主线程与看门狗线程都会读写，统一由 `cmd_mutex_` 保护。
    std::mutex cmd_mutex_;
    CommandGuard command_guard_;
};

} // namespace nav
} // namespace diesel
