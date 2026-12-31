// nav_region_fuzz —— 全图随机起终点压测：撞墙 / 蹭墙 / 过洞
//
// 与 nav_fuzz 的区别（为什么另写一个）：
//   nav_fuzz 的"压墙"是拿**车心**落在致死格判的，方壳的角蹭到墙它看不见；
//   它的净空又把隧道区域排除在外，所以"洞里怎么样"根本没测。
//   这里改成：先在「区域表已放开」的图上做一张距离场，再按 593 方壳的**周长 1 cm 采样**判净空，
//   对整条轨迹（含隧道内）统计：
//     hit    车壳压上墙（净空 ≤ 0）
//     graze  蹭墙（0 < 净空 < 2 cm）
//   并按起终点是否分处隧道两侧，统计"需要过洞 / 过洞成功"。
//
// 用法：
//   nav_region_fuzz --yaml MAP.yaml --regions regions.txt --count 3000 --seed 2027
//                   [--params shared.yaml] [--robot rmul_2027.yaml] [--csv OUT]

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

#include "diesel/nav/costmap.hpp"
#include "diesel/nav/grid_map.hpp"
#include "diesel/nav/nav_engine.hpp"
#include "diesel/nav/params.hpp"
#include "diesel/nav/regions.hpp"

namespace {

constexpr double kDt = 0.05;
constexpr int kMaxSteps = 4000;
constexpr double kCarHalf = 0.593 / 2.0;
constexpr double kGraze = 0.02;      // 小于 2 cm 算蹭
constexpr double kStartClear = 0.15; // 起点要求的最小方壳净空（留出起步余地）

void usage() {
    std::printf("usage: nav_region_fuzz --yaml MAP.yaml [--regions FILE] [--count N] [--seed S]\n"
                "                       [--params YAML] [--robot YAML] [--csv OUT]\n"
                "  --count   任务数（默认 3000）\n"
                "  --seed    随机种子（默认 2027）\n");
}

/// 倒角距离变换：每个格子到最近致死格的距离（米）。致死格为 0。
std::vector<float> build_field(const diesel::nav::CostmapView& map) {
    const int w = static_cast<int>(map.width());
    const int h = static_cast<int>(map.height());
    const double res = map.resolution();
    std::vector<float> d(static_cast<size_t>(w) * h, 1e6f);
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            if (map.cost_at(x, y) == diesel::nav::kCostLethal) {
                d[static_cast<size_t>(y) * w + x] = 0.0f;
            }
        }
    }
    const float a = static_cast<float>(res);
    const float b = static_cast<float>(res * std::sqrt(2.0));
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            float& v = d[static_cast<size_t>(y) * w + x];
            if (v == 0.0f) {
                continue;
            }
            if (y > 0) {
                v = std::min(v, d[static_cast<size_t>(y - 1) * w + x] + a);
                if (x > 0) {
                    v = std::min(v, d[static_cast<size_t>(y - 1) * w + x - 1] + b);
                }
                if (x + 1 < w) {
                    v = std::min(v, d[static_cast<size_t>(y - 1) * w + x + 1] + b);
                }
            }
            if (x > 0) {
                v = std::min(v, d[static_cast<size_t>(y) * w + x - 1] + a);
            }
        }
    }
    for (int y = h - 1; y >= 0; --y) {
        for (int x = w - 1; x >= 0; --x) {
            float& v = d[static_cast<size_t>(y) * w + x];
            if (v == 0.0f) {
                continue;
            }
            if (y + 1 < h) {
                v = std::min(v, d[static_cast<size_t>(y + 1) * w + x] + a);
                if (x > 0) {
                    v = std::min(v, d[static_cast<size_t>(y + 1) * w + x - 1] + b);
                }
                if (x + 1 < w) {
                    v = std::min(v, d[static_cast<size_t>(y + 1) * w + x + 1] + b);
                }
            }
            if (x + 1 < w) {
                v = std::min(v, d[static_cast<size_t>(y) * w + x + 1] + a);
            }
        }
    }
    return d;
}

/// 593 方壳的净空：周长按 1 cm 采样查距离场，取最小值。
double square_clearance(const diesel::nav::CostmapView& map, const std::vector<float>& field,
                        double x, double y, double yaw) {
    const int w = static_cast<int>(map.width());
    const int h = static_cast<int>(map.height());
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    double best = 1e9;
    const int steps = static_cast<int>(2.0 * kCarHalf / 0.01) + 1;
    for (int i = 0; i < steps; ++i) {
        const double t = -kCarHalf + i * (2.0 * kCarHalf / (steps - 1));
        const double local[4][2] = {{t, -kCarHalf}, {t, kCarHalf}, {-kCarHalf, t}, {kCarHalf, t}};
        for (const auto& lp : local) {
            const double wx = x + lp[0] * c - lp[1] * s;
            const double wy = y + lp[0] * s + lp[1] * c;
            // 用库自己的换算：手写的 lround((w-origin)/res) 和 cost_at 的行序不一定一致，
            // 一旦镜像了就会在空地上读出 0（2026-12-08 踩过：撞点全在空地，像素 254）。
            int gx = 0;
            int gy = 0;
            if (!map.world_to_grid(diesel::nav::Vec2{wx, wy}, &gx, &gy)) {
                return -1.0;
            }
            if (gx < 0 || gx >= w || gy < 0 || gy >= h) {
                return -1.0;
            }
            best = std::min(best, static_cast<double>(field[static_cast<size_t>(gy) * w + gx]));
        }
    }
    return best;
}

} // namespace

int main(int argc, char** argv) {
    std::string yaml;
    std::string regions_path;
    std::string params_path;
    std::string robot_path;
    std::string csv_path;
    int count = 3000;
    unsigned int seed = 2027U;

    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        const bool has = (i + 1 < argc);
        if (a == "--help" || a == "-h") {
            usage();
            return 0;
        } else if (a == "--yaml" && has) {
            yaml = argv[++i];
        } else if (a == "--regions" && has) {
            regions_path = argv[++i];
        } else if (a == "--params" && has) {
            params_path = argv[++i];
        } else if (a == "--robot" && has) {
            robot_path = argv[++i];
        } else if (a == "--csv" && has) {
            csv_path = argv[++i];
        } else if (a == "--count" && has) {
            count = std::atoi(argv[++i]);
        } else if (a == "--seed" && has) {
            seed = static_cast<unsigned int>(std::atoi(argv[++i]));
        }
    }
    if (yaml.empty()) {
        usage();
        return 2;
    }

    diesel::nav::GridMap map;
    std::string error;
    if (!map.load_from_yaml(yaml, &error)) {
        std::printf("地图加载失败: %s\n", error.c_str());
        return 1;
    }

    diesel::nav::NavParams params;
    if (!params_path.empty() &&
        !diesel::nav::load_params(params_path, robot_path, &params, &error)) {
        std::printf("参数加载失败: %s\n", error.c_str());
        return 1;
    }

    std::vector<diesel::nav::RectRegion> regions;
    if (!regions_path.empty() && !diesel::nav::load_regions_file(regions_path, &regions, &error)) {
        std::printf("区域表加载失败: %s\n", error.c_str());
        return 1;
    }

    // 判净空用的图：把隧道区域放开（否则洞里永远是墙，全判蹭墙）
    diesel::nav::Costmap open;
    if (!open.init(static_cast<int>(map.width()), static_cast<int>(map.height()), map.resolution(),
                   map.origin(), &error)) {
        std::printf("代价图初始化失败: %s\n", error.c_str());
        return 1;
    }
    if (!open.set_static_layer(map, &error)) {
        std::printf("静态层失败: %s\n", error.c_str());
        return 1;
    }
    diesel::nav::apply_preferred_regions(open, map, regions);
    const std::vector<float> field = build_field(open);

    // 候选起终点：方壳放得下（净空 ≥ kStartClear）
    std::mt19937 rng(seed);
    const double res = map.resolution();
    const diesel::nav::Vec2 origin = map.origin();
    const int w = static_cast<int>(map.width());
    const int h = static_cast<int>(map.height());
    std::uniform_int_distribution<int> dx(0, w - 1);
    std::uniform_int_distribution<int> dy(0, h - 1);
    std::vector<diesel::nav::Vec2> free_cells;
    for (int gy = 0; gy < h; ++gy) {
        for (int gx = 0; gx < w; ++gx) {
            const diesel::nav::Vec2 p{origin.x + gx * res, origin.y + gy * res};
            if (square_clearance(map, field, p.x, p.y, 0.0) >= kStartClear) {
                free_cells.push_back(p);
            }
        }
    }
    if (free_cells.size() < 2) {
        std::printf("可用格子太少\n");
        return 1;
    }
    std::uniform_int_distribution<size_t> pick(0, free_cells.size() - 1);

    std::FILE* csv = csv_path.empty() ? nullptr : std::fopen(csv_path.c_str(), "w");
    // 轨迹转储：把撞墙任务的整条轨迹写出来，供画图追因
    std::string trace_path = csv_path.empty() ? std::string() : (csv_path + ".trace.csv");
    std::FILE* trace_csv = trace_path.empty() ? nullptr : std::fopen(trace_path.c_str(), "w");
    if (trace_csv != nullptr) {
        std::fprintf(trace_csv, "task,x,y,yaw,clear,hit\n");
    }
    if (csv != nullptr) {
        std::fprintf(csv, "task,reached,steps,seconds,distance,min_clear,hit_frames,graze_frames,"
                          "need_tunnel,passed_tunnel,replans,"
                          "start_clear,goal_clear,first_hit_x,first_hit_y,first_hit_yaw,"
                          "first_hit_clear,replans_at_hit,start_x,start_y,goal_x,goal_y,"
                          "gate_frames,gate_starts,gate_timeouts,gate_detected,"
                          "end_x,end_y,end_yaw,safety_clamps,margin_downgrades,error\n");
    }

    int reached = 0;
    int tasks_hit = 0;
    int tasks_graze = 0;
    long long hit_frames = 0;
    long long graze_frames = 0;
    // 撞墙热力网格：逐格统计"撞墙 / 刮蹭"次数，用来在 2D 地图上标出热点（2026-12-08）。
    std::vector<int> heat_hit(static_cast<size_t>(w) * static_cast<size_t>(h), 0);
    std::vector<int> heat_graze(static_cast<size_t>(w) * static_cast<size_t>(h), 0);
    double worst_clear = 1e9;
    int need_tunnel = 0;
    int passed_tunnel = 0;
    int gate_tasks = 0;
    int failed = 0;

    for (int task = 0; task < count; ++task) {
        const diesel::nav::Vec2 s = free_cells[pick(rng)];
        const diesel::nav::Vec2 g = free_cells[pick(rng)];
        if (std::hypot(g.x - s.x, g.y - s.y) < 1.0) {
            --task;
            continue;
        }

        diesel::nav::NavEngine engine(params.astar, params.pursuit);
        engine.options() = params.engine;
        engine.set_preferred_regions(regions);
        diesel::nav::Pose2 pose{s.x, s.y, 0.0};
        const diesel::nav::NavGoal goal{s.x, s.y, 0.0};
        diesel::nav::NavGoal nav_goal{};
        nav_goal.pose.x = g.x;
        nav_goal.pose.y = g.y;
        nav_goal.pose.yaw = 0.0;
        (void)goal;
        if (engine.set_goal(map, nav_goal, pose) != diesel::nav::NavError::kNone) {
            ++failed;
            continue;
        }

        // 要不要过洞：起终点分处某条隧道的东西两侧
        bool need = false;
        for (const auto& r : regions) {
            if (!r.force_open) {
                continue;
            }
            const bool s_west = s.x < r.x0;
            const bool g_east = g.x > r.x1;
            const bool s_east = s.x > r.x1;
            const bool g_west = g.x < r.x0;
            if ((s_west && g_east) || (s_east && g_west)) {
                need = true;
            }
        }
        if (need) {
            ++need_tunnel;
        }

        int my_hit = 0;
        int my_graze = 0;
        std::vector<std::array<double, 4>> trace;
        double min_c = 1e9;
        double distance = 0.0;
        // 每条隧道一个状态：0=还没进、1=从西侧进、2=从东侧进、3=已经穿过去
        std::vector<int> tunnel_state(regions.size(), 0);
        bool exited_far = false;
        bool gate_seen = false;
        int gate_frames = 0;
        int step = 0;
        // 第一次压墙的位置与状态（事后按它分类原因）
        double hit_x = 0.0;
        double hit_y = 0.0;
        double hit_yaw = 0.0;
        double hit_clear = 0.0;
        int hit_replans = -1;
        const double start_clear = square_clearance(map, field, s.x, s.y, 0.0);
        const double goal_clear = square_clearance(map, field, g.x, g.y, 0.0);
        for (; step < kMaxSteps; ++step) {
            diesel::nav::VelocityCommand cmd{};
            const diesel::nav::Pose2 before = pose; // 本拍积分前的位姿：穿透统计要用
            const diesel::nav::NavError err = engine.step(map, pose, kDt, &cmd);
            if (engine.gate_active()) {
                gate_seen = true;
                ++gate_frames;
            }
            if (err != diesel::nav::NavError::kNone &&
                engine.status() == diesel::nav::NavStatus::kFailed) {
                break;
            }
            const double c = square_clearance(map, field, pose.x, pose.y, pose.yaw);
            min_c = std::min(min_c, c);
            if (c <= 0.0) {
                ++my_hit;
                // 热力：把这次压墙记到它所在的格子上。
                const int hx = static_cast<int>((pose.x - map.origin().x) / res);
                const int hy = static_cast<int>((pose.y - map.origin().y) / res);
                if (hx >= 0 && hx < w && hy >= 0 && hy < h) {
                    ++heat_hit[static_cast<size_t>(hy) * static_cast<size_t>(w) +
                               static_cast<size_t>(hx)];
                }
                if (hit_replans < 0) {
                    hit_x = pose.x;
                    hit_y = pose.y;
                    hit_yaw = pose.yaw;
                    hit_clear = c;
                    hit_replans = engine.replan_count();
                }
            } else if (c < kGraze) {
                ++my_graze;
                const int hx = static_cast<int>((pose.x - map.origin().x) / res);
                const int hy = static_cast<int>((pose.y - map.origin().y) / res);
                if (hx >= 0 && hx < w && hy >= 0 && hy < h) {
                    ++heat_graze[static_cast<size_t>(hy) * static_cast<size_t>(w) +
                                 static_cast<size_t>(hx)];
                }
            }
            distance += std::hypot(cmd.vx, cmd.vy) * kDt;
            // cmd_vel 是车体系：先转再积分（2026-12-10；窄区接管会改 yaw，世界系积分会错）
            const double cy = std::cos(pose.yaw);
            const double sy = std::sin(pose.yaw);
            pose.x += (cmd.vx * cy - cmd.vy * sy) * kDt;
            pose.y += (cmd.vx * sy + cmd.vy * cy) * kDt;
            pose.yaw += cmd.omega * kDt;
            // 真穿透统计（2026-12-11 review P2）：必须**从一侧竖边进、再从另一侧竖边出**，
            // 两次跨界都要在通道 y 范围内。原来的判据是「起点在一侧、当前在另一侧」，
            // 同侧退出后从洞外绕到对面也会被记成穿洞——统计虚高。
            for (size_t ri = 0; ri < regions.size(); ++ri) {
                const auto& r = regions[ri];
                if (!r.force_open || tunnel_state[ri] >= 3) {
                    continue;
                }
                const double y_lo = std::min(r.y0, r.y1) - 0.05;
                const double y_hi = std::max(r.y0, r.y1) + 0.05;
                const double x_lo = std::min(r.x0, r.x1);
                const double x_hi = std::max(r.x0, r.x1);
                if (before.y < y_lo || before.y > y_hi || pose.y < y_lo || pose.y > y_hi) {
                    continue;
                }
                if (tunnel_state[ri] == 0) {
                    if (before.x < x_lo && pose.x >= x_lo) {
                        tunnel_state[ri] = 1; // 从西侧进
                    } else if (before.x > x_hi && pose.x <= x_hi) {
                        tunnel_state[ri] = 2; // 从东侧进
                    }
                } else if (tunnel_state[ri] == 1) {
                    if (before.x <= x_hi && pose.x > x_hi) {
                        tunnel_state[ri] = 3;
                        exited_far = true;
                    } else if (before.x >= x_lo && pose.x < x_lo) {
                        // 原路退出来了：清掉进洞状态，否则「西侧探入→退出→绕到东侧探入→退出」
                        // 会被算成一次横穿（2026-12-12 review P2）。
                        tunnel_state[ri] = 0;
                    }
                } else if (tunnel_state[ri] == 2) {
                    if (before.x >= x_lo && pose.x < x_lo) {
                        tunnel_state[ri] = 3;
                        exited_far = true;
                    } else if (before.x <= x_hi && pose.x > x_hi) {
                        tunnel_state[ri] = 0;
                    }
                }
            }
            if (my_hit >= 0 && trace_csv != nullptr) {
                trace.push_back(std::array<double, 4>{pose.x, pose.y, pose.yaw, c});
            }
            if (engine.status() == diesel::nav::NavStatus::kReached) {
                ++reached;
                break;
            }
        }

        hit_frames += my_hit;
        graze_frames += my_graze;
        if (my_hit > 0) {
            ++tasks_hit;
        }
        if (my_graze > 0) {
            ++tasks_graze;
        }
        if (exited_far) {
            ++passed_tunnel;
        }
        if (gate_seen) {
            ++gate_tasks;
        }
        if (min_c < 1e9) {
            worst_clear = std::min(worst_clear, min_c);
        }
        if (trace_csv != nullptr && my_hit > 0) {
            for (const auto& p : trace) {
                std::fprintf(trace_csv, "%d,%.4f,%.4f,%.4f,%.4f,1\n", task, p[0], p[1], p[2], p[3]);
            }
        }
        if (csv != nullptr) {
            std::fprintf(csv,
                         "%d,%d,%d,%.2f,%.2f,%.3f,%d,%d,%d,%d,%d,"
                         "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%.3f,%.3f,%.3f,%.3f,"
                         "%d,%d,%d,%d,"
                         "%.3f,%.3f,%.3f,%d,%d,%d\n",
                         task, engine.status() == diesel::nav::NavStatus::kReached ? 1 : 0, step,
                         step * kDt, distance, min_c < 1e9 ? min_c : 0.0, my_hit, my_graze,
                         need ? 1 : 0, exited_far ? 1 : 0, engine.replan_count(), start_clear,
                         goal_clear, hit_x, hit_y, hit_yaw, hit_clear,
                         hit_replans < 0 ? 0 : hit_replans, s.x, s.y, g.x, g.y, gate_frames,
                         engine.gate_start_count(), engine.gate_timeout_count(),
                         engine.gate_detected() ? 1 : 0, pose.x, pose.y, pose.yaw,
                         engine.safety_clamp_count(), engine.margin_downgrade_count(),
                         static_cast<int>(engine.last_error()));
        }
    }
    if (csv != nullptr) {
        std::fclose(csv);
    }
    if (trace_csv != nullptr) {
        std::fclose(trace_csv);
    }

    // 热力网格落盘：<csv>.heat.csv，列 x,y,hit,graze（世界坐标，米）。
    if (!csv_path.empty()) {
        const std::string heat_path = csv_path + ".heat.csv";
        if (std::FILE* heat = std::fopen(heat_path.c_str(), "w")) {
            std::fprintf(heat, "x,y,hit,graze\n");
            for (int iy = 0; iy < h; ++iy) {
                for (int ix = 0; ix < w; ++ix) {
                    const size_t idx =
                        static_cast<size_t>(iy) * static_cast<size_t>(w) + static_cast<size_t>(ix);
                    if (heat_hit[idx] == 0 && heat_graze[idx] == 0) {
                        continue;
                    }
                    std::fprintf(heat, "%.3f,%.3f,%d,%d\n",
                                 map.origin().x + (static_cast<double>(ix) + 0.5) * res,
                                 map.origin().y + (static_cast<double>(iy) + 0.5) * res,
                                 heat_hit[idx], heat_graze[idx]);
                }
            }
            std::fclose(heat);
        }
    }

    std::printf("\n任务 %d 个（种子 %u）：\n", count, seed);
    std::printf("  到达            %d (%.1f%%)\n", reached, 100.0 * reached / std::max(1, count));
    std::printf("  set_goal 失败   %d\n", failed);
    std::printf("  有撞墙的任务    %d，撞墙帧 %lld\n", tasks_hit, hit_frames);
    std::printf("  有蹭墙的任务    %d，蹭墙帧 %lld\n", tasks_graze, graze_frames);
    std::printf("  最差方壳净空    %.3f m\n", worst_clear < 1e9 ? worst_clear : 0.0);
    std::printf("  需要过洞的任务  %d，真穿过去了 %d\n", need_tunnel, passed_tunnel);
    std::printf("  窄区接管的任务  %d\n", gate_tasks);
    return 0;
}