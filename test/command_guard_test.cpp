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

// CommandGuard（指令失效守卫）的回归测试：20 Hz / 2 Hz 下 odom 断流与恢复、
// 主循环被堵时的指令刷新超时。
//
// 2026-12-18 review P1：断流判断原来只在 `on_timer()` 里 —— 最低 2 Hz 时实测要
// 548–581 ms 才发零速（20 Hz 也要 260–280 ms）。挪进独立看门狗（10 ms 轮询）后
// 两种频率都应在「最后一帧 odom + 250 ms」后一个轮询周期内归零。

#include <cstdint>
#include <cstdio>

#include "diesel/nav/command_guard.hpp"

namespace {

int g_failures = 0;

void check(bool condition, const char* what) {
    if (!condition) {
        std::printf("FAIL: %s\n", what);
        ++g_failures;
    }
}

using diesel::nav::CommandGuard;

constexpr int64_t kMs = 1'000'000;
constexpr int64_t kPollMs = 10; // 看门狗轮询周期

} // namespace

int main() {
    // ---- 20 Hz：odom 每 50 ms 一帧、控制每 50 ms 一拍；1.0 s 后 odom 断流 ----
    {
        CommandGuard guard;
        int64_t zero_at = -1;
        CommandGuard::Trigger trigger = CommandGuard::Trigger::kNone;
        for (int64_t t = 0; t <= 1500; t += kPollMs) {
            if (t % 50 == 0) {
                if (t <= 1000) {
                    guard.on_odom(t * kMs);
                }
                guard.on_publish(t * kMs, 0.05, true); // 主循环还在拿旧位姿发指令（≤250 ms 容忍）
            }
            const CommandGuard::Trigger got = guard.poll(t * kMs);
            if (got != CommandGuard::Trigger::kNone && zero_at < 0) {
                zero_at = t;
                trigger = got;
            }
        }
        std::printf("20 Hz odom loss: zero at %lld ms after last odom\n",
                    static_cast<long long>(zero_at - 1000));
        check(trigger == CommandGuard::Trigger::kPoseTimeout, "20Hz: trigger is pose timeout");
        // 最后一帧 odom 在 1000 ms → 1250 ms 之后第一个 10 ms 轮询点（1260 ms）归零。
        check(zero_at > 1250 && zero_at <= 1260, "20Hz: zeroed within 250..260 ms");
    }

    // ---- 2 Hz：控制每 500 ms 一拍（dt=0.5）；odom 断流后不能等下一拍 ----
    {
        CommandGuard guard;
        int64_t zero_at = -1;
        CommandGuard::Trigger trigger = CommandGuard::Trigger::kNone;
        for (int64_t t = 0; t <= 1500; t += kPollMs) {
            if (t % 50 == 0 && t <= 500) {
                guard.on_odom(t * kMs);
            }
            if (t % 500 == 0) {
                guard.on_publish(t * kMs, 0.5, true);
            }
            const CommandGuard::Trigger got = guard.poll(t * kMs);
            if (got != CommandGuard::Trigger::kNone && zero_at < 0) {
                zero_at = t;
                trigger = got;
            }
        }
        std::printf("2 Hz odom loss: zero at %lld ms after last odom\n",
                    static_cast<long long>(zero_at - 500));
        check(trigger == CommandGuard::Trigger::kPoseTimeout, "2Hz: trigger is pose timeout");
        check(zero_at > 750 && zero_at <= 760, "2Hz: zeroed within 250..260 ms");
        // 旧实现要等下一拍（1000 ms）才归零 → 这里必须明显早于它
        check(zero_at < 1000, "2Hz: does not wait for the next control tick");
    }

    // ---- 2 Hz 断流后恢复：odom 回来 + 下一拍重新发指令 → 不再被看门狗归零 ----
    {
        CommandGuard guard;
        guard.configure({0.25, 0.01});
        for (int64_t t = 0; t <= 3000; t += kPollMs) {
            if (t % 50 == 0) {
                if (t <= 500 || t >= 2000) {
                    guard.on_odom(t * kMs); // 20 Hz；1.5 s 断流后 2000 ms 恢复
                }
            }
            if (t % 500 == 0) {
                guard.on_publish(t * kMs, 0.5, true);
            }
            const CommandGuard::Trigger got = guard.poll(t * kMs);
            if (t >= 2000) {
                check(got == CommandGuard::Trigger::kNone, "recovery: no zero after odom resumes");
            }
        }
        check(!guard.pose_stale(3000 * kMs), "recovery: pose_stale false after odom resumes");
    }

    // ---- 主循环被堵：odom 正常，但 5 拍没发指令 → 按 deadline + 轮询周期归零 ----
    {
        CommandGuard guard;
        int64_t zero_at = -1;
        CommandGuard::Trigger trigger = CommandGuard::Trigger::kNone;
        for (int64_t t = 0; t <= 1500; t += kPollMs) {
            if (t % 50 == 0) {
                guard.on_odom(t * kMs);
            }
            if (t <= 1000 && t % 50 == 0) {
                guard.on_publish(t * kMs, 0.05, true);
            }
            const CommandGuard::Trigger got = guard.poll(t * kMs);
            if (got != CommandGuard::Trigger::kNone && zero_at < 0) {
                zero_at = t;
                trigger = got;
            }
        }
        std::printf("command timeout: zero at %lld ms after last publish\n",
                    static_cast<long long>(zero_at - 1000));
        check(trigger == CommandGuard::Trigger::kCommandTimeout,
              "command: trigger is command timeout");
        // deadline = 1000 + 50 + 10 = 1060 ms → 1070 ms 的轮询点归零
        check(zero_at == 1070, "command: zeroed at deadline + one poll");
    }

    if (g_failures == 0) {
        std::printf("ALL TESTS PASSED\n");
        return 0;
    }
    std::printf("%d FAILURE(S)\n", g_failures);
    return 1;
}
