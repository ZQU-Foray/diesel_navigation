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

// 节点入口。类本身在 `nav_node.hpp`，这样集成测试可以直接在进程内实例化。
//
// 订阅 / 发布 / 参数、以及看门狗（控制回调与看门狗分两个线程）的说明见 `nav_node.hpp`。

#include <memory>

#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"

#include "nav_node.hpp"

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
