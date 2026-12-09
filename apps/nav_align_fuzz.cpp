// nav_align_fuzz —— 在真 PGM 上压测「两段式进窄区」控制器
//
// 用法：
//   nav_align_fuzz --map rmul_2027.pgm --regions rmul_2027.regions.txt
//                  --scenes scenes-3000.txt [--axis-y 7.45] [--line-x 2.35] [--goal-x 4.60]
//
// 几何：像素 < 200 算墙（与验收脚本同口径）；regions 里的 tunnel 会把墙上那块重新放成空地；
// 净空用倒角距离变换，车身按周长 1 cm 采样查表（0.593 m 见方）。
//
// 判据：到点 ≤ 3 cm、|航向| ≤ 3°、全程净空 ≥ 2 cm、≤ 15 s。

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "diesel/nav/gate_align.hpp"

namespace {

constexpr double kRes = 0.025;
constexpr double kOriginX = -0.4;
constexpr double kOriginY = -0.4;
constexpr int kWallPx = 200;
constexpr double kCarHalf = 0.593 / 2.0;
constexpr double kDt = 0.05;
constexpr double kTmax = 15.0;
constexpr double kGoalTol = 0.03;
constexpr double kGoalYawTol = 0.0524; // 3°
constexpr double kClearMin = 0.02;

struct Scene {
    double x;
    double y;
    double theta;
};

class MapField {
  public:
    bool LoadPgm(const std::string& path) {
        std::FILE* file = std::fopen(path.c_str(), "rb");
        if (file == nullptr) {
            return false;
        }
        char magic[3] = {0, 0, 0};
        if (std::fscanf(file, "%2s", magic) != 1 || std::strcmp(magic, "P5") != 0) {
            std::fclose(file);
            return false;
        }
        int width = 0;
        int height = 0;
        int maxval = 0;
        if (std::fscanf(file, "%d %d %d", &width, &height, &maxval) != 3 || maxval != 255) {
            std::fclose(file);
            return false;
        }
        std::fgetc(file); // 吃掉 maxval 后面的一个空白
        width_ = width;
        height_ = height;
        pixels_.resize(static_cast<size_t>(width) * static_cast<size_t>(height));
        const size_t got = std::fread(pixels_.data(), 1, pixels_.size(), file);
        std::fclose(file);
        return got == pixels_.size();
    }

    /// 把 regions 里的 tunnel 矩形放成空地（像素 255）。
    void OpenRegions(const std::string& path) {
        std::FILE* file = std::fopen(path.c_str(), "r");
        if (file == nullptr) {
            return;
        }
        char line[512];
        while (std::fgets(line, sizeof(line), file) != nullptr) {
            if (line[0] == '#' || line[0] == '\n') {
                continue;
            }
            char kind[32] = {0};
            double x0 = 0.0;
            double y0 = 0.0;
            double x1 = 0.0;
            double y1 = 0.0;
            if (std::sscanf(line, "%31s %lf %lf %lf %lf", kind, &x0, &y0, &x1, &y1) != 5) {
                continue;
            }
            if (std::strcmp(kind, "tunnel") != 0) {
                continue;
            }
            for (int row = 0; row < height_; ++row) {
                const double wy = kOriginY + (height_ - 1 - row) * kRes;
                if (wy < y0 || wy > y1) {
                    continue;
                }
                for (int col = 0; col < width_; ++col) {
                    const double wx = kOriginX + col * kRes;
                    if (wx >= x0 && wx <= x1) {
                        pixels_[static_cast<size_t>(row) * width_ + col] = 255;
                    }
                }
            }
        }
        std::fclose(file);
    }

    /// 倒角距离变换：每个像素到最近墙像素的距离（米）。墙像素为 0。
    void BuildDistance() {
        const double big = 1e6;
        dist_.assign(pixels_.size(), big);
        for (size_t i = 0; i < pixels_.size(); ++i) {
            if (pixels_[i] < kWallPx) {
                dist_[i] = 0.0;
            }
        }
        const double a = kRes;
        const double b = kRes * std::sqrt(2.0);
        for (int row = 0; row < height_; ++row) {
            for (int col = 0; col < width_; ++col) {
                double& v = At(row, col);
                if (v == 0.0) {
                    continue;
                }
                if (row > 0) {
                    v = std::min(v, At(row - 1, col) + a);
                    if (col > 0) {
                        v = std::min(v, At(row - 1, col - 1) + b);
                    }
                    if (col + 1 < width_) {
                        v = std::min(v, At(row - 1, col + 1) + b);
                    }
                }
                if (col > 0) {
                    v = std::min(v, At(row, col - 1) + a);
                }
            }
        }
        for (int row = height_ - 1; row >= 0; --row) {
            for (int col = width_ - 1; col >= 0; --col) {
                double& v = At(row, col);
                if (v == 0.0) {
                    continue;
                }
                if (row + 1 < height_) {
                    v = std::min(v, At(row + 1, col) + a);
                    if (col > 0) {
                        v = std::min(v, At(row + 1, col - 1) + b);
                    }
                    if (col + 1 < width_) {
                        v = std::min(v, At(row + 1, col + 1) + b);
                    }
                }
                if (col + 1 < width_) {
                    v = std::min(v, At(row, col + 1) + a);
                }
            }
        }
    }

    /// 车身边界到最近墙的距离（米）。≤ 0 表示压上了。
    double Clearance(double x, double y, double theta) const {
        const double c = std::cos(theta);
        const double s = std::sin(theta);
        double best = 1e6;
        const int steps = static_cast<int>(2.0 * kCarHalf / 0.01) + 1;
        for (int i = 0; i < steps; ++i) {
            const double t = -kCarHalf + i * (2.0 * kCarHalf / (steps - 1));
            const double local[4][2] = {
                {t, -kCarHalf}, {t, kCarHalf}, {-kCarHalf, t}, {kCarHalf, t}};
            for (const auto& lp : local) {
                const double wx = x + lp[0] * c - lp[1] * s;
                const double wy = y + lp[0] * s + lp[1] * c;
                const int col = static_cast<int>(std::lround((wx - kOriginX) / kRes));
                const int row =
                    static_cast<int>(std::lround((kOriginY + (height_ - 1) * kRes - wy) / kRes));
                if (row < 0 || row >= height_ || col < 0 || col >= width_) {
                    return -1.0; // 出图当作撞
                }
                best = std::min(best, At(row, col));
            }
        }
        return best;
    }

  private:
    double& At(int row, int col) {
        return dist_[static_cast<size_t>(row) * width_ + col];
    }
    double At(int row, int col) const {
        return dist_[static_cast<size_t>(row) * width_ + col];
    }

    int width_{0};
    int height_{0};
    std::vector<unsigned char> pixels_;
    std::vector<double> dist_;
};

bool LoadScenes(const std::string& path, std::vector<Scene>* out) {
    std::FILE* file = std::fopen(path.c_str(), "r");
    if (file == nullptr) {
        return false;
    }
    char line[256];
    while (std::fgets(line, sizeof(line), file) != nullptr) {
        if (line[0] == '#' || line[0] == '\n') {
            continue;
        }
        Scene scene{};
        if (std::sscanf(line, "%lf %lf %lf", &scene.x, &scene.y, &scene.theta) == 3) {
            out->push_back(scene);
        }
    }
    std::fclose(file);
    return true;
}

const char* kOutcomeHit = "hit";
const char* kOutcomeGrazed = "grazed";
const char* kOutcomeOk = "ok";
const char* kOutcomeAng = "ang";
const char* kOutcomeTimeout = "timeout";

} // namespace

int main(int argc, char** argv) {
    std::string map_path;
    std::string regions_path;
    std::string scenes_path;
    diesel::nav::GateAlignParams params;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const bool has_next = (i + 1 < argc);
        if (arg == "--map" && has_next) {
            map_path = argv[++i];
        } else if (arg == "--regions" && has_next) {
            regions_path = argv[++i];
        } else if (arg == "--scenes" && has_next) {
            scenes_path = argv[++i];
        } else if (arg == "--axis-y" && has_next) {
            params.axis_y = std::atof(argv[++i]);
        } else if (arg == "--line-x" && has_next) {
            params.line_x = std::atof(argv[++i]);
        } else if (arg == "--goal-x" && has_next) {
            params.goal_x = std::atof(argv[++i]);
        }
    }
    if (map_path.empty() || scenes_path.empty()) {
        std::fprintf(stderr, "用法：nav_align_fuzz --map <pgm> --regions <txt> --scenes <txt>\n");
        return 2;
    }

    MapField field;
    if (!field.LoadPgm(map_path)) {
        std::fprintf(stderr, "读不了地图：%s\n", map_path.c_str());
        return 2;
    }
    if (!regions_path.empty()) {
        field.OpenRegions(regions_path);
    }
    field.BuildDistance();

    std::vector<Scene> scenes;
    if (!LoadScenes(scenes_path, &scenes)) {
        std::fprintf(stderr, "读不了场景：%s\n", scenes_path.c_str());
        return 2;
    }

    int ok = 0;
    int hit = 0;
    int grazed = 0;
    int ang = 0;
    int timeout = 0;
    double sum_time = 0.0;
    double sum_clear = 0.0;
    double min_clear = 1e6;

    for (const Scene& scene : scenes) {
        diesel::nav::GateAlignController controller(params);
        diesel::nav::Pose2 pose{scene.x, scene.y, scene.theta};
        const char* outcome = kOutcomeTimeout;
        double elapsed = 0.0;
        double best_clear = 1e6;
        const int steps = static_cast<int>(kTmax / kDt);
        for (int step = 0; step < steps; ++step) {
            const double clear = field.Clearance(pose.x, pose.y, pose.yaw);
            if (clear < kClearMin) {
                outcome = (clear <= 0.0) ? kOutcomeHit : kOutcomeGrazed;
                elapsed = step * kDt;
                break;
            }
            best_clear = std::min(best_clear, clear);

            const diesel::nav::VelocityCommand cmd = controller.Update(pose, clear);
            const double mid_x = pose.x + cmd.vx * kDt * 0.5;
            const double mid_y = pose.y + cmd.vy * kDt * 0.5;
            const double mid_yaw = pose.yaw + cmd.omega * kDt * 0.5;
            if (field.Clearance(mid_x, mid_y, mid_yaw) < kClearMin) {
                outcome =
                    (field.Clearance(mid_x, mid_y, mid_yaw) <= 0.0) ? kOutcomeHit : kOutcomeGrazed;
                elapsed = step * kDt;
                break;
            }

            pose.x += cmd.vx * kDt;
            pose.y += cmd.vy * kDt;
            pose.yaw += cmd.omega * kDt;
            while (pose.yaw > 3.14159265358979323846) {
                pose.yaw -= 2.0 * 3.14159265358979323846;
            }
            while (pose.yaw <= -3.14159265358979323846) {
                pose.yaw += 2.0 * 3.14159265358979323846;
            }

            const double dx = params.goal_x - pose.x;
            const double dy = params.axis_y - pose.y;
            if (std::sqrt(dx * dx + dy * dy) <= kGoalTol) {
                if (std::fabs(pose.yaw) <= kGoalYawTol) {
                    outcome = kOutcomeOk;
                    elapsed = (step + 1) * kDt;
                    best_clear = std::min(best_clear, clear);
                } else {
                    outcome = kOutcomeAng;
                    elapsed = (step + 1) * kDt;
                }
                break;
            }
        }

        if (std::strcmp(outcome, kOutcomeOk) == 0) {
            ++ok;
            sum_time += elapsed;
            sum_clear += best_clear;
            min_clear = std::min(min_clear, best_clear);
        } else if (std::strcmp(outcome, kOutcomeHit) == 0) {
            ++hit;
        } else if (std::strcmp(outcome, kOutcomeGrazed) == 0) {
            ++grazed;
        } else if (std::strcmp(outcome, kOutcomeAng) == 0) {
            ++ang;
        } else {
            ++timeout;
        }
    }

    const int total = static_cast<int>(scenes.size());
    std::printf("场景 %d：ok=%d (%.2f%%)  hit=%d  grazed=%d  ang=%d  timeout=%d\n", total, ok,
                100.0 * ok / total, hit, grazed, ang, timeout);
    if (ok > 0) {
        std::printf("成功场次：平均耗时 %.2f s，平均净空 %.2f cm，最差 %.2f cm\n", sum_time / ok,
                    sum_clear / ok * 100.0, min_clear * 100.0);
    }
    return 0;
}