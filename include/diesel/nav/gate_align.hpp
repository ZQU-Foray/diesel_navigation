// 两段式「进窄区对准」控制器：先在对准线上把姿态摆正，再沿轴直进。
//
// 纯逻辑：不依赖 ROS、不做 IO、不认识地图。调用方每拍问一次 Update()。
//
// 输出是**世界系**（vx 沿场地 x、vy 沿场地 y）；`NavEngine` 在接管时再转成车体系
// 下发给 `cmd_vel`。这样离线压测（nav_align_fuzz）可以直接按世界系积分。
//
// 为什么是两段：
//   0.593 m 见方的车壳在 0.74 m 的槽里每侧只有 7.35 cm；航向偏 10° 就只剩 2.65 cm。
//   一条 P 律同时管「对准」和「进洞」两件事时，会把转角误差带进口子（离线压测的撞点
//   100% 落在洞口）。所以把纠偏放在还宽敞的地方做完，进洞那一段只做保持。

#ifndef DIESEL_NAV_GATE_ALIGN_HPP_
#define DIESEL_NAV_GATE_ALIGN_HPP_

#include "diesel/nav/types.hpp"

namespace diesel {
namespace nav {

struct GateAlignParams {
    // 对准段增益（位置 x、位置 y、航向）
    double k_align_x{2.876};
    double k_align_y{2.547};
    double k_align_theta{3.335};

    // 进洞段增益
    double k_enter_x{2.294};
    double k_enter_y{3.003};
    double k_enter_theta{5.213};

    // 几何：对准线、隧道轴、出口目标（场地坐标系）
    double line_x{2.35};
    double axis_y{7.45};
    double goal_x{4.60};
    /// 通道轴线朝向（弧度）：+x 方向 = 0，-x 方向 = π。
    ///
    /// 车头必须摆到这个朝向上，方壳的边才与通道平行——0.74 m 的洞、0.593 m 的车，
    /// 航向偏 10° 每侧就只剩 2.65 cm（2026-12-08 实测）。反向穿洞时置 π。
    double axis_yaw{0.0};

    // 切段容差
    double align_x_tol{0.05};
    double align_y_tol{0.025};
    double align_yaw_tol{0.0611}; // 3.5°

    // 限幅
    double max_linear{1.0};  // m/s
    double max_angular{1.5}; // rad/s

    // 贴墙降速：净空低于 ramp_ref 时按比例压指令（0 表示关闭）
    double ramp_ref{0.12};
    double ramp_floor{0.15};
};

enum class GateAlignPhase { kAlign = 0, kEnter = 1 };

class GateAlignController {
  public:
    GateAlignController() = default;
    explicit GateAlignController(const GateAlignParams& params) : params_(params) {
    }

    void set_params(const GateAlignParams& params) {
        params_ = params;
    }
    const GateAlignParams& params() const {
        return params_;
    }

    void Reset() {
        phase_ = GateAlignPhase::kAlign;
    }

    GateAlignPhase phase() const {
        return phase_;
    }

    /// 算一拍指令。
    /// @param pose 当前位姿（场地坐标系）
    /// @param clearance 当前车壳净空（米）；没有地图信息时传一个大数
    VelocityCommand Update(const Pose2& pose, double clearance);

    /// 是否已经进入第二段（进洞）。
    bool entering() const {
        return phase_ == GateAlignPhase::kEnter;
    }

  private:
    GateAlignParams params_{};
    GateAlignPhase phase_ = GateAlignPhase::kAlign;
};

} // namespace nav
} // namespace diesel

#endif // DIESEL_NAV_GATE_ALIGN_HPP_