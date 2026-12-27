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
#include <mutex>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"

#include "diesel/nav/command_guard.hpp"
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
        command_guard_.configure({kPoseTimeoutS, kCommandSlackS});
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

        const auto period = std::chrono::duration<double>(period_s_);
        timer_ = create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(period), [this]() { on_timer(); },
            control_group_);
        // 看门狗轮询：主线程被堵住时，最迟在 deadline + 一个轮询周期后归零 cmd_vel。
        watchdog_timer_ = create_wall_timer(
            std::chrono::duration<double>(kWatchdogPollS), [this]() { on_watchdog(); },
            watchdog_group_);
    }

  private:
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
        {
            std::lock_guard<std::mutex> lock(cmd_mutex_);
            command_guard_.on_odom(steady_now_ns());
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

        // 位姿新鲜度：odom 断流就按零速走。否则会拿着冻结的位姿继续算指令，
        // 速率限幅还会把它推到满速（2026-12-18 独立审计 · P0）。没目标时不告警（省得待机刷屏）。
        // 真正的断流归零在看门狗里（`on_watchdog` → `CommandGuard::poll`），这里只是
        // 不让主循环再拿旧位姿算指令——只看这条会受控制周期限制（2026-12-18 review P1）。
        const int64_t now_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
        double pose_age = 0.0;
        bool pose_stale = false;
        {
            std::lock_guard<std::mutex> lock(cmd_mutex_);
            pose_age = command_guard_.pose_age_s(now_ns);
            pose_stale = has_goal_ && has_pose_ && command_guard_.pose_stale(now_ns);
        }
        if (pose_stale) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                 "odom 已经 %.2f s 没更新（上限 %.2f s）：不闭环，按零速发",
                                 pose_age, kPoseTimeoutS);
        }
        geometry_msgs::msg::Twist cmd{}; // 默认零速
        if (engine_ != nullptr && has_map_ && has_pose_ && has_goal_ && !pose_stale) {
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
                        "dbg (%.2f, %.2f, %+5.0f°)  cmd(v %+.3f w %+.2f)  弧比例 %.2f", pose_.x,
                        pose_.y, pose_.yaw * 57.29578, cmd.linear.x, cmd.angular.z,
                        engine_->last_arc_factor());
        }
        publish_cmd(cmd, dt);
    }

    /// 看门狗 / 主线程都用这个单调时钟，不用 ROS 时钟（`/clock` 仿真下不会冻结）。
    static int64_t steady_now_ns() {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }

    /// 指令的抖动余量（秒）：deadline = 发布时刻 + dt + 这个余量，给定时器抖动留的。
    /// 看门狗还要最多等一个轮询周期（`kWatchdogPollS`）才会发现过期 → 指令最坏活
    /// `dt + kCommandSlackS + kWatchdogPollS`；引擎的安全阀扫描窗口按这个和开
    /// （`Options::safety_window_extra_s`），检查窗口与存活窗口对齐。
    static constexpr double kCommandSlackS = 0.01;
    /// 看门狗轮询周期（秒）：deadline 过期后最多再这么久才发出零速。
    static constexpr double kWatchdogPollS = 0.01;
    /// 位姿（odom）最长允许不更新多久（秒）：250 ms 是决策侧/PR #4 `PoseGuard` 的同口径默认
    /// （20 Hz × 5 帧）。超了就零速，不拿冻结位姿闭环。
    static constexpr double kPoseTimeoutS = 0.25;

    /// 发布本拍指令，并记下"最迟什么时候必须被刷新"。
    void publish_cmd(const geometry_msgs::msg::Twist& cmd, double dt) {
        const int64_t now = steady_now_ns();
        const bool nonzero = cmd.linear.x != 0.0 || cmd.linear.y != 0.0 || cmd.angular.z != 0.0;
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        command_guard_.on_publish(now, dt, nonzero);
        cmd_pub_->publish(cmd);
    }

    /// 看门狗（另一个线程）：
    /// 1. 主循环超过 `dt + 余量` 没刷新指令 → 把 `cmd_vel` 归零（2026-12-15 review P0）；
    /// 2. odom 断流超过 250 ms → **立刻**归零，不等下一拍（2026-12-18 review P1：
    ///    原来断流判断只在 `on_timer` 里，最低 2 Hz 时实测 548–581 ms 才归零）。
    void on_watchdog() {
        const int64_t now = steady_now_ns();
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        const CommandGuard::Trigger trigger = command_guard_.poll(now);
        if (trigger == CommandGuard::Trigger::kNone) {
            return;
        }
        geometry_msgs::msg::Twist zero{};
        cmd_pub_->publish(zero);
        if (trigger == CommandGuard::Trigger::kPoseTimeout) {
            RCLCPP_WARN(get_logger(),
                        "odom 超过 %.2f s 没更新：看门狗把 cmd_vel 归零（不等控制周期）",
                        kPoseTimeoutS);
        } else {
            RCLCPP_WARN(get_logger(),
                        "主循环超过安全阀检查窗口没有刷新指令：看门狗把 cmd_vel 归零");
        }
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
    /// 上一张地图的指纹（宽高/分辨率/原点/像素）：内容完全相同的重发直接跳过。
    int last_map_w_{0};
    int last_map_h_{0};
    double last_map_resolution_{0.0};
    Vec2 last_map_origin_{};
    std::vector<uint8_t> last_map_values_;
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
    /// 控制回调（订阅 + 主定时器）与看门狗分属两个互斥组，由多线程执行器并发跑。
    rclcpp::CallbackGroup::SharedPtr control_group_;
    rclcpp::CallbackGroup::SharedPtr watchdog_group_;
    rclcpp::TimerBase::SharedPtr watchdog_timer_;
    /// 看门狗共享状态（`CommandGuard`：最近 odom 时刻 / 指令刷新期限 / 是否非零）。
    /// 主线程与看门狗线程都会读写，统一由 `cmd_mutex_` 保护。
    std::mutex cmd_mutex_;
    CommandGuard command_guard_;
};

} // namespace nav
} // namespace diesel

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<diesel::nav::NavNode>();
        // 两个线程：一个跑控制回调（订阅 + 主定时器），一个跑看门狗；
        // 主循环被规划等长任务堵住时，看门狗照样能把 cmd_vel 归零。
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
        executor.add_node(node);
        executor.spin();
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("diesel_navigation"), "节点启动失败：%s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
