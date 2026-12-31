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
//   D. pose_valid=false 后 ≤100 ms 归零并上报（20 Hz）；pose_valid=true 后恢复
//   E. 不传 dynamic_obstacles_topic（默认参数）：发到 localization/dynamic_obstacles 的障碍
//      能被节点收到并盖进代价图动态层（2026-12-31 review P1：默认值曾写成 dynamic_obstacles）
//   F. 动态障碍异常输入：NaN/Inf 圆心和尺寸、负尺寸、图外极端圆心都被丢弃；
//      超大尺寸截断到半径上限而不是整条丢弃（2026-12-31 review P2）
//   G. 静态地图更新后，未过期的动态障碍仍保留（2026-12-31 review P1）
//   H. 动态障碍生命周期：持续更新保活 / 显式空数组清掉 / 断流 500 ms 自动过期
//      （2026-12-31 review P2）
//   I. 2 Hz 控制频率：pose_valid=false 立即归零 + ERROR、80 ms 短失效也归零上报、恢复后重新出速度
//      （2026-12-31 review P1）
//
// 为什么放进程内：本机 WSL 的跨进程 DDS 数据面不通（discovery 能看到、消息收不到），
// 进程内共享同一个 participant，能稳定复现判据；跨进程验收另跑
// tmp/nav_acceptance.py。

#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diesel_localization_ros/msg/dynamic_obstacle.hpp"
#include "diesel_localization_ros/msg/dynamic_obstacle_array.hpp"
#include "diesel_localization_ros/msg/localization_state.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/rclcpp.hpp"

#include "diesel/nav/grid_map.hpp"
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
        // 与 diesel_localization 的实际发布名一致；用例 E 不传 dynamic_obstacles_topic。
        obstacle_pub_ = create_publisher<diesel_localization_ros::msg::DynamicObstacleArray>(
            "localization/dynamic_obstacles", 10);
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

    void publish_map(const nav_msgs::msg::OccupancyGrid& grid) {
        map_pub_->publish(grid);
    }

    void publish_odom(double x, double y) {
        nav_msgs::msg::Odometry odom;
        odom.header.frame_id = "odom";
        odom.header.stamp = now();
        odom.pose.pose.position.x = x;
        odom.pose.pose.position.y = y;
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

    void publish_goal(const std::string& frame, double x, double y) {
        geometry_msgs::msg::PoseStamped goal;
        goal.header.frame_id = frame;
        goal.header.stamp = now();
        goal.pose.position.x = x;
        goal.pose.position.y = y;
        goal.pose.orientation.w = 1.0;
        goal_pub_->publish(goal);
    }

    /// 在默认话题上原样发一帧动态障碍（不做过滤——异常输入测试用）。
    void
    publish_obstacles(const std::vector<diesel_localization_ros::msg::DynamicObstacle>& obstacles) {
        diesel_localization_ros::msg::DynamicObstacleArray array;
        array.header.frame_id = "map";
        array.header.stamp = now();
        array.obstacles = obstacles;
        obstacle_pub_->publish(array);
    }

    /// 在默认话题上发一个方形动态障碍（圆心 + 外包尺寸，和 localization 的字段一致）。
    void publish_obstacle(double x, double y, double size_x, double size_y) {
        diesel_localization_ros::msg::DynamicObstacle obstacle;
        obstacle.centroid.x = x;
        obstacle.centroid.y = y;
        obstacle.size.x = size_x;
        obstacle.size.y = size_y;
        obstacle.point_count = 1;
        obstacle.confidence = 1.0;
        obstacle.mean_residual_m = 0.0;
        publish_obstacles({obstacle});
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
    rclcpp::Publisher<diesel_localization_ros::msg::DynamicObstacleArray>::SharedPtr obstacle_pub_;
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
                world_.publish_odom(x, y);
                world_.publish_state(pose_valid);
            }
            exec_.spin_some();
            next_tick += milliseconds(20);
            std::this_thread::sleep_until(next_tick);
        }
    }

    /// 机器人在哪（喂给 odom 的位姿）。
    void set_pose(double px, double py) {
        x = px;
        y = py;
    }

  private:
    FakeWorld& world_;
    rclcpp::executors::SingleThreadedExecutor& exec_;
    double x{0.0};
    double y{0.0};
};

} // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    // 用**真图**跑：本仓 maps/rmul_2027/rmul_2027.yaml（RMUL 2027 场地，CI 里也是这张）。
    const std::string map_yaml = argc > 1 ? std::string(argv[1]) : std::string(DIESEL_NAV_MAP_YAML);
    diesel::nav::GridMap local_map;
    std::string map_error;
    if (!local_map.load_from_yaml(map_yaml, &map_error)) {
        std::printf("地图加载失败（%s）：%s\n", map_yaml.c_str(), map_error.c_str());
        return 1;
    }

    nav_msgs::msg::OccupancyGrid grid;
    grid.header.frame_id = "map";
    grid.info.resolution = local_map.resolution();
    grid.info.width = local_map.width();
    grid.info.height = local_map.height();
    grid.info.origin.position.x = local_map.origin().x;
    grid.info.origin.position.y = local_map.origin().y;
    grid.info.origin.orientation.w = 1.0;
    grid.data.resize(static_cast<size_t>(grid.info.width) * static_cast<size_t>(grid.info.height));
    const int map_w = static_cast<int>(grid.info.width);
    const int map_h = static_cast<int>(grid.info.height);
    for (int iy = 0; iy < map_h; ++iy) {
        for (int ix = 0; ix < map_w; ++ix) {
            const uint8_t cost = local_map.cost_at(ix, iy);
            const size_t index = static_cast<size_t>(iy) * static_cast<size_t>(grid.info.width) +
                                 static_cast<size_t>(ix);
            grid.data[index] = cost == diesel::nav::kCostLethal
                                   ? 100
                                   : (cost == diesel::nav::kCostUnknown ? -1 : 0);
        }
    }

    // 起点：图里第一个**带净空**的自由格（车壳 0.593 m，膨胀后贴墙会直接判"起点被压"）；
    // 终点：从起点沿 8 个方向走直线，取最远的连续自由点（保证有直连路径）。
    auto free_disc = [&local_map](double x, double y, double radius) {
        for (int k = 0; k < 16; ++k) {
            const double angle = k * M_PI / 8.0;
            for (double r = 0.05; r <= radius; r += 0.05) {
                int px = 0;
                int py = 0;
                if (!local_map.world_to_grid(
                        diesel::nav::Vec2{x + std::cos(angle) * r, y + std::sin(angle) * r}, &px,
                        &py) ||
                    local_map.cost_at(px, py) != diesel::nav::kCostFree) {
                    return false;
                }
            }
        }
        return true;
    };

    diesel::nav::Vec2 start{};
    bool have_start = false;
    for (int iy = 0; iy < map_h && !have_start; ++iy) {
        for (int ix = 0; ix < map_w && !have_start; ++ix) {
            if (local_map.cost_at(ix, iy) != diesel::nav::kCostFree) {
                continue;
            }
            diesel::nav::Vec2 cell{};
            if (!local_map.grid_to_world(ix, iy, &cell)) {
                continue;
            }
            if (free_disc(cell.x, cell.y, 0.40)) {
                start = cell;
                have_start = true;
            }
        }
    }
    if (!have_start) {
        std::printf("地图里找不到自由格\n");
        return 1;
    }
    diesel::nav::Vec2 goal = start;
    for (int direction = 0; direction < 8; ++direction) {
        const double angle = direction * M_PI / 4.0;
        diesel::nav::Vec2 candidate = start;
        for (double step = 0.1; step <= 3.0; step += 0.05) {
            const diesel::nav::Vec2 probe{start.x + std::cos(angle) * step,
                                          start.y + std::sin(angle) * step};
            int px = 0;
            int py = 0;
            if (!local_map.world_to_grid(probe, &px, &py) ||
                local_map.cost_at(px, py) != diesel::nav::kCostFree) {
                break;
            }
            candidate = probe;
        }
        if (std::hypot(candidate.x - start.x, candidate.y - start.y) >
                std::hypot(goal.x - start.x, goal.y - start.y) &&
            free_disc(candidate.x, candidate.y, 0.35)) {
            goal = candidate;
        }
    }
    std::printf("地图：%d x %d，%.3f m/格；起点 (%.2f, %.2f) → 终点 (%.2f, %.2f)\n",
                grid.info.width, grid.info.height, grid.info.resolution, start.x, start.y, goal.x,
                goal.y);

    auto nav = std::make_shared<diesel::nav::NavNode>();
    auto world = std::make_shared<FakeWorld>();
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(nav);
    exec.add_node(world);
    Pump pump(*world, exec);
    pump.set_pose(start.x, start.y);

    world->publish_map(grid);
    pump.run(1.0);

    // B：frame_id 错的目标必须被拒，且不产生运动。
    world->publish_goal("odom", goal.x, goal.y);
    pump.run(0.8);
    check(world->last_speed() <= 1e-3, "B frame_id=odom 的目标被拒（没有运动）",
          "speed=" + std::to_string(world->last_speed()));

    // C：map 系目标被接受 → 出非零速度。
    world->publish_goal("map", goal.x, goal.y);
    pump.run(2.0);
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
        world->publish_odom(start.x, start.y);
        world->publish_state(false);
        exec.spin_some();
        if (steady_clock::now() - invalid_at > milliseconds(50) && world->last_speed() <= 1e-3) {
            zero_after_d =
                duration_cast<milliseconds>(world->last_cmd_time() - invalid_at).count() / 1000.0;
            break;
        }
        std::this_thread::sleep_for(milliseconds(20));
    }
    // 2026-12-31 review P1：断位姿失效接进 10 ms 看门狗后，≤100 ms 必须归零（原 2 Hz 461–481 ms）。
    check(zero_after_d >= 0.0 && zero_after_d <= 0.10, "D 20 Hz：pose_valid=false 后 ≤100 ms 归零",
          "实测 " + std::to_string(static_cast<int>(zero_after_d * 1000)) + " ms");
    pump.run(0.4);
    check(world->error_status() > status_before_d, "D pose_valid=false 有上报",
          "新增 " + std::to_string(world->error_status() - status_before_d) + " 条");

    pump.run(1.2);
    check(world->last_speed() > 1e-3, "D pose_valid=true 后恢复控制");

    // E：默认话题接线（不传 dynamic_obstacles_topic）：障碍发在 localization/dynamic_obstacles，
    //    应被节点收到并盖进代价图动态层。放在当前车位（已知自由格）上，便于确认对应格。
    int start_ix = 0;
    int start_iy = 0;
    const bool have_start_cell = local_map.world_to_grid(start, &start_ix, &start_iy);
    world->publish_obstacle(start.x, start.y, 0.2, 0.2);
    pump.run(0.3);
    check(have_start_cell && nav->dynamic_obstacle_count() == 1,
          "E 默认话题 localization/dynamic_obstacles 收到 1 条动态障碍",
          "条数=" + std::to_string(nav->dynamic_obstacle_count()));
    check(have_start_cell && nav->costmap().dynamic_cell(start_ix, start_iy),
          "E 动态障碍盖进代价图动态层 (start cell)");

    // F：异常输入防护（2026-12-31 review P2）：NaN / Inf 圆心与尺寸、负尺寸、图外极端圆心丢弃；
    //    超大尺寸按半径上限截断（仍有效）。一帧里混 1 条合法 + 1 条超限 → 2 条都进动态层。
    const double nan_value = std::numeric_limits<double>::quiet_NaN();
    const double inf_value = std::numeric_limits<double>::infinity();
    auto make_bad = [](double x, double y, double sx, double sy) {
        diesel_localization_ros::msg::DynamicObstacle obstacle;
        obstacle.centroid.x = x;
        obstacle.centroid.y = y;
        obstacle.size.x = sx;
        obstacle.size.y = sy;
        return obstacle;
    };
    std::vector<diesel_localization_ros::msg::DynamicObstacle> mixed;
    mixed.push_back(make_bad(start.x, start.y, 0.2, 0.2));       // 合法，用来反证
    mixed.push_back(make_bad(nan_value, start.y, 0.2, 0.2));     // NaN 圆心
    mixed.push_back(make_bad(start.x, inf_value, 0.2, 0.2));     // Inf 圆心
    mixed.push_back(make_bad(start.x, start.y, nan_value, 0.2)); // NaN 尺寸
    mixed.push_back(make_bad(start.x, start.y, 0.2, inf_value)); // Inf 尺寸
    mixed.push_back(make_bad(start.x, start.y, -0.2, 0.2));      // 负尺寸
    mixed.push_back(make_bad(start.x, start.y, 1000.0, 1000.0)); // 超大尺寸 → 截断到上限（仍有效）
    mixed.push_back(make_bad(1.0e30, start.y, 0.2, 0.2));        // 图外极端圆心
    world->publish_obstacles(mixed);
    pump.run(0.3);
    check(nav->dynamic_obstacle_count() == 2,
          "F 异常动态障碍被丢弃（8 条里 2 条有效：合法 + 超限截断）",
          "条数=" + std::to_string(nav->dynamic_obstacle_count()));
    check(have_start_cell && nav->costmap().dynamic_cell(start_ix, start_iy),
          "F 合法障碍仍进入动态层（异常输入未影响它）");

    std::vector<diesel_localization_ros::msg::DynamicObstacle> bad_only;
    bad_only.push_back(make_bad(nan_value, nan_value, 0.2, 0.2));
    bad_only.push_back(make_bad(start.x, start.y, -1.0, -1.0));
    bad_only.push_back(make_bad(1.0e30, 1.0e30, 0.2, 0.2));
    world->publish_obstacles(bad_only);
    pump.run(0.3);
    check(nav->dynamic_obstacle_count() == 0 &&
              !(have_start_cell && nav->costmap().dynamic_cell(start_ix, start_iy)),
          "F 只有异常输入时动态层清空");

    // G：静态地图更新（只改一格）不能清掉未到 500 ms 的动态障碍（2026-12-31 review P1）。
    //    注意整段要在 500 ms 寿命内（0.1 + 0.1 s），否则看到的是正常过期而不是被地图更新清掉。
    world->publish_obstacle(start.x, start.y, 0.2, 0.2);
    pump.run(0.1);
    check(nav->dynamic_obstacle_count() == 1 && nav->costmap().dynamic_cell(start_ix, start_iy),
          "G 动态障碍（刚写入）在动态层");
    nav_msgs::msg::OccupancyGrid changed = grid;
    bool flipped = false;
    for (int iy = 0; iy < static_cast<int>(changed.info.height) && !flipped; ++iy) {
        for (int ix = 0; ix < static_cast<int>(changed.info.width); ++ix) {
            if (local_map.cost_at(ix, iy) != diesel::nav::kCostFree) {
                continue;
            }
            diesel::nav::Vec2 world_cell{};
            if (!local_map.grid_to_world(ix, iy, &world_cell) ||
                std::hypot(world_cell.x - start.x, world_cell.y - start.y) < 1.0) {
                continue;
            }
            changed.data[static_cast<size_t>(iy) * changed.info.width + static_cast<size_t>(ix)] =
                100;
            flipped = true;
            break;
        }
    }
    world->publish_map(changed);
    pump.run(0.1);
    check(flipped && nav->dynamic_obstacle_count() == 1 &&
              nav->costmap().dynamic_cell(start_ix, start_iy),
          "G 静态地图更新（改一格）后未过期动态障碍仍在");

    // H：动态障碍生命周期（2026-12-31 review P2）：持续更新保活 / 显式空数组清掉 / 断流自动过期。
    for (int i = 0; i < 8; ++i) {
        world->publish_obstacle(start.x, start.y, 0.2, 0.2);
        pump.run(0.1);
    }
    check(nav->dynamic_obstacle_count() == 1 && nav->costmap().dynamic_cell(start_ix, start_iy),
          "H 持续更新（每 100 ms 一帧，共 0.8 s）→ 动态障碍保活");
    world->publish_obstacles({});
    pump.run(0.1);
    check(nav->dynamic_obstacle_count() == 0 &&
              !(have_start_cell && nav->costmap().dynamic_cell(start_ix, start_iy)),
          "H 显式空数组 → 立即清掉动态层");
    world->publish_obstacle(start.x, start.y, 0.2, 0.2);
    pump.run(0.2);
    check(nav->dynamic_obstacle_count() == 1 && nav->costmap().dynamic_cell(start_ix, start_iy),
          "H 断流前：动态障碍在");
    pump.run(0.5);
    check(nav->dynamic_obstacle_count() == 0 &&
              !(have_start_cell && nav->costmap().dynamic_cell(start_ix, start_iy)),
          "H 消息断流 >500 ms → 动态层自动过期（没收到空数组也会清）");

    exec.remove_node(nav);

    // I：2 Hz 控制频率（2026-12-31 review P1）：pose_valid=false
    // 必须立即归零并上报（不等主定时器）；
    //    80 ms 短失效也要被看门狗看到；恢复后重新出速度。nav2 = 默认参数 + control_rate=2.0。
    rclcpp::NodeOptions options_2hz;
    options_2hz.parameter_overrides({rclcpp::Parameter("control_rate", 2.0)});
    auto nav2 = std::make_shared<diesel::nav::NavNode>(options_2hz);
    exec.add_node(nav2);
    world->publish_map(grid);
    pump.run(0.3);
    world->publish_goal("map", goal.x, goal.y);
    pump.run(2.5);
    check(world->last_speed() > 1e-3, "I 2 Hz 节点就绪并产生运动",
          "speed=" + std::to_string(world->last_speed()));

    const int status_before_2hz = world->error_status();
    const auto invalid_2hz = steady_clock::now();
    double zero_after_2hz = -1.0;
    const auto deadline_2hz = steady_clock::now() + milliseconds(1000);
    while (steady_clock::now() < deadline_2hz) {
        world->publish_odom(start.x, start.y);
        world->publish_state(false);
        exec.spin_some();
        if (steady_clock::now() - invalid_2hz > milliseconds(10) && world->last_speed() <= 1e-3) {
            zero_after_2hz =
                duration_cast<milliseconds>(world->last_cmd_time() - invalid_2hz).count() / 1000.0;
            break;
        }
        std::this_thread::sleep_for(milliseconds(5));
    }
    check(zero_after_2hz >= 0.0 && zero_after_2hz <= 0.15,
          "I 2 Hz：pose_valid=false 后 ≤150 ms 归零",
          "实测 " + std::to_string(static_cast<int>(zero_after_2hz * 1000)) + " ms");
    pump.run(0.3, true, false);
    check(world->error_status() > status_before_2hz, "I 2 Hz：pose_valid=false 有 ERROR 上报",
          "新增 " + std::to_string(world->error_status() - status_before_2hz) + " 条");
    pump.run(1.5);
    check(world->last_speed() > 1e-3, "I 2 Hz：pose_valid=true 后恢复控制");

    // 80 ms 短失效：2 Hz 主定时器这期间不一定有拍，看门狗也要看到（零速 + ERROR）。
    const int status_before_brief = world->error_status();
    const auto brief_at = steady_clock::now();
    bool saw_zero = false;
    double brief_ms = -1.0;
    while (steady_clock::now() - brief_at < milliseconds(80)) {
        world->publish_odom(start.x, start.y);
        world->publish_state(false);
        exec.spin_some();
        if (!saw_zero && world->last_speed() <= 1e-3) {
            saw_zero = true;
            brief_ms = duration_cast<milliseconds>(world->last_cmd_time() - brief_at).count();
        }
        std::this_thread::sleep_for(milliseconds(5));
    }
    check(saw_zero, "I 2 Hz：80 ms 短暂 pose_valid=false 期间出现零速",
          "实测 " + std::to_string(static_cast<int>(brief_ms)) + " ms");
    const auto restore_at = steady_clock::now();
    bool recovered = false;
    while (steady_clock::now() - restore_at < milliseconds(1500)) {
        world->publish_odom(start.x, start.y);
        world->publish_state(true);
        exec.spin_some();
        if (world->error_status() > status_before_brief && world->last_speed() > 1e-3) {
            recovered = true;
            break;
        }
        std::this_thread::sleep_for(milliseconds(5));
    }
    check(world->error_status() > status_before_brief, "I 2 Hz：短暂失效也上报 nav/status ERROR");
    check(recovered, "I 2 Hz：短暂失效恢复后重新出速度");

    exec.remove_node(nav2);
    exec.remove_node(world);
    rclcpp::shutdown();

    std::printf("\n%s\n", g_failures == 0 ? "结果：全部通过" : "结果：有未通过项");
    return g_failures == 0 ? 0 : 1;
}
