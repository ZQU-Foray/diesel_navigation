// nav_region_fuzz 閳ユ柡鈧?閸忋劌娴橀梾蹇旀簚鐠ч绮撻悙鐟板竾濞村绱伴幘鐐差暰 / 闊厼顣?/
// 鏉╁洦绀?
//
// 娑?nav_fuzz 閻ㄥ嫬灏崚顐礄娑撹桨绮堟稊鍫濆綗閸愭瑤绔存稉顏庣礆閿?//   nav_fuzz
// 閻?閸樺顣?閺勵垱瀣?*鏉烇箑绺?*閽€钘夋躬閼峰瓨顒撮弽鐓庡灲閻ㄥ嫸绱濋弬鐟帮紦閻ㄥ嫯顫楅煫顓炲煂婢ф瑥鐣犻惇瀣╃瑝鐟欎緤绱?
//   鐎瑰啰娈戦崙鈧粚鍝勫嫉閹跺﹪姣€闁挸灏崺鐔稿笓闂勩倕婀径鏍电礉閹碘偓娴?濞茬偤鍣烽幀搴濈疄閺?閺嶈婀板▽鈩冪ゴ閵?//
//   鏉╂瑩鍣烽弨瑙勫灇閿涙艾鍘涢崷銊ｂ偓灞藉隘閸╃喕銆冨鍙夋杹瀵偓閵嗗秶娈戦崶鍙ョ瑐閸嬫矮绔村鐘虹獩缁傝婧€閿涘苯鍟€閹?593
//   閺傜懓锛撻惃?*閸涖劑鏆?1 cm 闁插洦鐗?*閸掋倕鍣ｇ粚鐚寸礉
//   鐎佃鏆ｉ弶陇寤烘潻鐧哥礄閸氼偊姣€闁挸鍞撮敍澶岀埠鐠佲槄绱?
//     hit    鏉烇箑锛撻崢瀣╃瑐婢ф瑱绱欓崙鈧粚?閳?0閿?//     graze  闊厼顣鹃敍? < 閸戔偓缁?< 2
//     cm閿?//
//     楠炶埖瀵滅挧椋庣矒閻愯妲搁崥锕€鍨庢径鍕瘈闁挷琚辨笟褝绱濈紒鐔活吀"闂団偓鐟曚浇绻冨ú?/
//     鏉╁洦绀婇幋鎰"閵?//
// 閻劍纭堕敍?//   nav_region_fuzz --yaml MAP.yaml --regions regions.txt --count 3000 --seed
// 2027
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
constexpr double kGraze = 0.02; // 鐏忓繋绨?2 cm 缁犳寮?
constexpr double kStartClear =
    0.15; // 鐠ч鍋ｇ憰浣圭湴閻ㄥ嫭娓剁亸蹇旀煙婢瑰啿鍣ｇ粚鐚寸礄閻ｆ瑥鍤挧閿嬵劄娴ｆ瑥婀撮敍?
void usage() {
    std::printf("usage: nav_region_fuzz --yaml MAP.yaml [--regions FILE] [--count N] [--seed S]\n"
                "                       [--params YAML] [--robot YAML] [--csv OUT]\n"
                "  --count   娴犺濮熼弫甯礄姒涙顓?3000閿涘　n"
                "  --seed    闂呭繑婧€缁夊秴鐡欓敍鍫ョ帛鐠?2027閿涘　n");
}

/// 閸婃帟顫楃捄婵堫瀲閸欐ɑ宕查敍姘槨娑擃亝鐗哥€涙劕鍩岄張鈧潻鎴ｅ毀濮濈粯鐗搁惃鍕獩缁備紮绱欑猾绛圭礆閵嗗倽鍤у缁樼壐娑?0閵?std::vector<float>
/// build_field(const diesel::nav::CostmapView& map) {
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
} // namespace

/// 593 閺傜懓锛撻惃鍕櫍缁岀尨绱伴崨銊╂毐閹?1 cm
/// 闁插洦鐗遍弻銉ㄧ獩缁傝婧€閿涘苯褰囬張鈧亸蹇撯偓绗衡偓?double square_clearance(const
/// diesel::nav::CostmapView& map, const std::vector<float>& field,
                        double x, double y, double yaw) {
                            const int w = static_cast<int>(map.width());
                            const int h = static_cast<int>(map.height());
                            const double c = std::cos(yaw);
                            const double s = std::sin(yaw);
                            double best = 1e9;
                            const int steps = static_cast<int>(2.0 * kCarHalf / 0.01) + 1;
                            for (int i = 0; i < steps; ++i) {
                                const double t = -kCarHalf + i * (2.0 * kCarHalf / (steps - 1));
                                const double local[4][2] = {
                                    {t, -kCarHalf}, {t, kCarHalf}, {-kCarHalf, t}, {kCarHalf, t}};
                                for (const auto& lp : local) {
                                    const double wx = x + lp[0] * c - lp[1] * s;
                                    const double wy = y + lp[0] * s + lp[1] * c;
                                    // 閻劌绨遍懛顏勭箒閻ㄥ嫭宕茬粻妤嬬窗閹靛鍟撻惃?lround((w-origin)/res)
                                    // 閸?cost_at 閻ㄥ嫯顢戞惔蹇庣瑝娑撯偓鐎规矮绔撮懛杈剧礉
                                    // 娑撯偓閺冿箓鏆呴崓蹇庣啊鐏忓彉绱伴崷銊р敄閸﹂绗傜拠璇插毉
                                    // 0閿?026-12-08
                                    // 闊晞绻冮敍姘寬閻愮懓鍙忛崷銊р敄閸﹀府绱濋崓蹇曠
                                    // 254閿涘鈧?            int gx = 0;
                                    int gy = 0;
                                    if (!map.world_to_grid(diesel::nav::Vec2{wx, wy}, &gx, &gy)) {
                                        return -1.0;
                                    }
                                    if (gx < 0 || gx >= w || gy < 0 || gy >= h) {
                                        return -1.0;
                                    }
                                    best = std::min(best,
                                                    static_cast<double>(
                                                        field[static_cast<size_t>(gy) * w + gx]));
                                }
                            }
                            return best;
                        }

                        bool in_region(const std::vector<diesel::nav::RectRegion>& regions,
                                       double x, double y) {
                            const diesel::nav::Vec2 p{x, y};
                            for (const auto& r : regions) {
                                if (r.contains(p)) {
                                    return true;
                                }
                            }
                            return false;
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
                                std::printf("閸︽澘娴橀崝鐘烘祰婢惰精瑙? %s\n", error.c_str());
                                return 1;
                            }

                            diesel::nav::NavParams params;
                            if (!params_path.empty() &&
                                !diesel::nav::load_params(params_path, robot_path, &params,
                                                          &error)) {
                                std::printf("閸欏倹鏆熼崝鐘烘祰婢惰精瑙? %s\n", error.c_str());
                                return 1;
                            }

                            std::vector<diesel::nav::RectRegion> regions;
                            if (!regions_path.empty() &&
                                !diesel::nav::load_regions_file(regions_path, &regions, &error)) {
                                std::printf("閸栧搫鐓欑悰銊ュ鏉炶棄銇戠拹? %s\n",
                                            error.c_str());
                                return 1;
                            }

                            // 閸掋倕鍣ｇ粚铏规暏閻ㄥ嫬娴橀敍姘Ω闂呇囦壕閸栧搫鐓欓弨鎯х磻閿涘牆鎯侀崚娆愮闁插本妗堟潻婊勬Ц婢ф瑱绱濋崗銊ュ灲闊厼顣鹃敍?
                            // diesel::nav::Costmap open;
                            if (!open.init(static_cast<int>(map.width()),
                                           static_cast<int>(map.height()), map.resolution(),
                                           map.origin(), &error)) {
                                std::printf(
                                    "娴狅絼鐜崶鎯у灥婵瀵叉径杈Е: %s\n",
                                    error.c_str());
                                return 1;
                            }
                            if (!open.set_static_layer(map, &error)) {
                                std::printf("闂堟瑦鈧礁鐪版径杈Е: %s\n",
                                            error.c_str());
                                return 1;
                            }
                            diesel::nav::apply_preferred_regions(open, map, regions);
                            const std::vector<float> field = build_field(open);

                            // 閸婃瑩鈧鎹ｇ紒鍫㈠仯閿涙碍鏌熸竟铏杹瀵版ぞ绗呴敍鍫濆櫍缁?閳?kStartClear閿?
                            // std::mt19937 rng(seed);
                            const double res = map.resolution();
                            const diesel::nav::Vec2 origin = map.origin();
                            const int w = static_cast<int>(map.width());
                            const int h = static_cast<int>(map.height());
                            std::uniform_int_distribution<int> dx(0, w - 1);
                            std::uniform_int_distribution<int> dy(0, h - 1);
                            std::vector<diesel::nav::Vec2> free_cells;
                            for (int gy = 0; gy < h; ++gy) {
                                for (int gx = 0; gx < w; ++gx) {
                                    const diesel::nav::Vec2 p{origin.x + gx * res,
                                                              origin.y + gy * res};
                                    if (square_clearance(map, field, p.x, p.y, 0.0) >=
                                        kStartClear) {
                                        free_cells.push_back(p);
                                    }
                                }
                            }
                            if (free_cells.size() < 2) {
                                std::printf("閸欘垳鏁ら弽鐓庣摍婢额亜鐨痋n");
                                return 1;
                            }
                            std::uniform_int_distribution<size_t> pick(0, free_cells.size() - 1);

                            // 閻戭厼濮忛崶鎾呯窗濮ｅ繋绔寸敮?閺傜懓锛撻崢瀣暰/闊厼顣?閽€钘夋躬閸濐亙绔撮弽纭风礉缁鳖垰濮炵拋鈩冩殶閿涘牅绨ㄩ崥搴ｆ暰閸ョ偓澹橀悜顓犲仯閿?
                            // std::vector<int> heat_hit(static_cast<size_t>(w) *
                            // static_cast<size_t>(h), 0);
                            std::vector<int> heat_graze(
                                static_cast<size_t>(w) * static_cast<size_t>(h), 0);

                            std::FILE* csv =
                                csv_path.empty() ? nullptr : std::fopen(csv_path.c_str(), "w");
                            // 鏉炪劏鎶楁潪顒€鍋嶉敍姘Ω閹剧偛顣炬禒璇插閻ㄥ嫭鏆ｉ弶陇寤烘潻鐟板晸閸戠儤娼甸敍灞肩返閻㈣娴樻潻钘夋礈
                            std::string trace_path =
                                csv_path.empty() ? std::string() : (csv_path + ".trace.csv");
                            std::FILE* trace_csv =
                                trace_path.empty() ? nullptr : std::fopen(trace_path.c_str(), "w");
                            if (trace_csv != nullptr) {
                                std::fprintf(trace_csv, "task,x,y,yaw,clear,hit\n");
                            }
                            if (csv != nullptr) {
                                std::fprintf(
                                    csv,
                                    "task,reached,steps,seconds,distance,min_clear,hit_frames,"
                                    "graze_frames,"
                                    "need_tunnel,passed_tunnel,replans,"
                                    "start_clear,goal_clear,first_hit_x,first_hit_y,first_hit_yaw,"
                                    "first_hit_clear,replans_at_hit,start_x,start_y,goal_x,goal_"
                                    "y\n");
                            }

                            int reached = 0;
                            int tasks_hit = 0;
                            int tasks_graze = 0;
                            long long hit_frames = 0;
                            long long graze_frames = 0;
                            double worst_clear = 1e9;
                            int need_tunnel = 0;
                            int passed_tunnel = 0;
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
                                if (engine.set_goal(map, nav_goal, pose) !=
                                    diesel::nav::NavError::kNone) {
                                    ++failed;
                                    continue;
                                }

                                // 鐟曚椒绗夌憰浣界箖濞茬儑绱扮挧椋庣矒閻愮懓鍨庢径鍕厙閺夛繝姣€闁挾娈戞稉婊嗐偪娑撱倓鏅?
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
                                bool entered_any = false;
                                bool exited_far = false;
                                int step = 0;
                                // 缁楊兛绔村▎鈥冲竾婢ф瑧娈戞担宥囩枂娑撳海濮搁幀渚婄礄娴滃鎮楅幐澶婄暊閸掑棛琚崢鐔锋礈閿?
                                // double hit_x = 0.0;
                                double hit_y = 0.0;
                                double hit_yaw = 0.0;
                                double hit_clear = 0.0;
                                int hit_replans = -1;
                                const double start_clear =
                                    square_clearance(map, field, s.x, s.y, 0.0);
                                const double goal_clear =
                                    square_clearance(map, field, g.x, g.y, 0.0);
                                for (; step < kMaxSteps; ++step) {
                                    diesel::nav::VelocityCommand cmd{};
                                    const diesel::nav::NavError err =
                                        engine.step(map, pose, kDt, &cmd);
                                    if (err != diesel::nav::NavError::kNone &&
                                        engine.status() == diesel::nav::NavStatus::kFailed) {
                                        break;
                                    }
                                    const double c =
                                        square_clearance(map, field, pose.x, pose.y, pose.yaw);
                                    min_c = std::min(min_c, c);
                                    if (c <= 0.0) {
                                        ++my_hit;
                                        {
                                            int hx = 0;
                                            int hy = 0;
                                            if (map.world_to_grid(diesel::nav::Vec2{pose.x, pose.y},
                                                                  &hx, &hy) &&
                                                hx >= 0 && hx < w && hy >= 0 && hy < h) {
                                                ++heat_hit[static_cast<size_t>(hy) * w + hx];
                                            }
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
                                        int hx = 0;
                                        int hy = 0;
                                        if (map.world_to_grid(diesel::nav::Vec2{pose.x, pose.y},
                                                              &hx, &hy) &&
                                            hx >= 0 && hx < w && hy >= 0 && hy < h) {
                                            ++heat_graze[static_cast<size_t>(hy) * w + hx];
                                        }
                                    }
                                    if (in_region(regions, pose.x, pose.y)) {
                                        entered_any = true;
                                    }
                                    if (entered_any && need) {
                                        for (const auto& r : regions) {
                                            if (!r.force_open) {
                                                continue;
                                            }
                                            if ((s.x < r.x0 && pose.x > r.x1) ||
                                                (s.x > r.x1 && pose.x < r.x0)) {
                                                exited_far = true;
                                            }
                                        }
                                    }
                                    distance += std::hypot(cmd.vx, cmd.vy) * kDt;
                                    pose.x += cmd.vx * kDt;
                                    pose.y += cmd.vy * kDt;
                                    pose.yaw += cmd.omega * kDt;
                                    if (my_hit >= 0 && trace_csv != nullptr) {
                                        trace.push_back(
                                            std::array<double, 4>{pose.x, pose.y, pose.yaw, c});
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
                                if (min_c < 1e9) {
                                    worst_clear = std::min(worst_clear, min_c);
                                }
                                if (trace_csv != nullptr && my_hit > 0) {
                                    for (const auto& p : trace) {
                                        std::fprintf(trace_csv, "%d,%.4f,%.4f,%.4f,%.4f,1\n", task,
                                                     p[0], p[1], p[2], p[3]);
                                    }
                                }
                                if (csv != nullptr) {
                                    std::fprintf(
                                        csv,
                                        "%d,%d,%d,%.2f,%.2f,%.3f,%d,%d,%d,%d,%d,"
                                        "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%.3f,%.3f,%.3f,%.3f\n",
                                        task,
                                        engine.status() == diesel::nav::NavStatus::kReached ? 1 : 0,
                                        step, step * kDt, distance, min_c < 1e9 ? min_c : 0.0,
                                        my_hit, my_graze, need ? 1 : 0, exited_far ? 1 : 0,
                                        engine.replan_count(), start_clear, goal_clear, hit_x,
                                        hit_y, hit_yaw, hit_clear,
                                        hit_replans < 0 ? 0 : hit_replans, s.x, s.y, g.x, g.y);
                                }
                            }
                            if (csv != nullptr) {
                                std::fclose(csv);
                            }
                            if (trace_csv != nullptr) {
                                std::fclose(trace_csv);
                            }
                            if (!csv_path.empty()) {
                                const std::string heat_path = csv_path + ".heat.csv";
                                if (std::FILE* hf = std::fopen(heat_path.c_str(), "w")) {
                                    std::fprintf(hf, "x,y,hit,graze\n");
                                    for (int gy = 0; gy < h; ++gy) {
                                        for (int gx = 0; gx < w; ++gx) {
                                            const size_t idx = static_cast<size_t>(gy) * w + gx;
                                            if (heat_hit[idx] == 0 && heat_graze[idx] == 0) {
                                                continue;
                                            }
                                            std::fprintf(hf, "%.3f,%.3f,%d,%d\n",
                                                         origin.x + gx * res, origin.y + gy * res,
                                                         heat_hit[idx], heat_graze[idx]);
                                        }
                                        std::fclose(hf);
                                    }
                                }

                                std::printf("\n娴犺濮?%d 娑擃亷绱欑粔宥呯摍 "
                                            "%u閿涘绱癨n",
                                            count, seed);
                                std::printf("  閸掓媽鎻?           %d (%.1f%%)\n", reached,
                                            100.0 * reached / std::max(1, count));
                                std::printf("  set_goal 婢惰精瑙?  %d\n", failed);
                                std::printf("  閺堝鎸掓晶娆戞畱娴犺濮?   "
                                            "%d閿涘本鎸掓晶娆忔姎 %lld\n",
                                            tasks_hit, hit_frames);
                                std::printf("  閺堝寮撴晶娆戞畱娴犺濮?   "
                                            "%d閿涘矁寮撴晶娆忔姎 %lld\n",
                                            tasks_graze, graze_frames);
                                std::printf("  閺堚偓瀹割喗鏌熸竟鍐插櫍缁?   %.3f m\n",
                                            worst_clear < 1e9 ? worst_clear : 0.0);
                                std::printf("  闂団偓鐟曚浇绻冨ú鐐垫畱娴犺濮? "
                                            "%d閿涘瞼婀＄粚鑳箖閸樿绨?%d\n",
                                            need_tunnel, passed_tunnel);
                                return 0;
                            }
