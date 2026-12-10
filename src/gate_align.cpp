#include "diesel/nav/gate_align.hpp"

#include <algorithm>
#include <cmath>

namespace diesel {
namespace nav {
namespace {

constexpr double kPi = 3.14159265358979323846;

/// 把角度折到 (-pi, pi]。
double WrapAngle(double angle) {
    while (angle > kPi) {
        angle -= 2.0 * kPi;
    }
    while (angle <= -kPi) {
        angle += 2.0 * kPi;
    }
    return angle;
}

double Clamp(double value, double limit) {
    return std::max(-limit, std::min(limit, value));
}

} // namespace

VelocityCommand GateAlignController::Update(const Pose2& pose, double clearance) {
    const GateAlignParams& p = params_;

    const double yaw_error = WrapAngle(p.axis_yaw - pose.yaw);
    double target_x = p.line_x;
    if (phase_ == GateAlignPhase::kAlign) {
        const bool near_line = std::fabs(p.line_x - pose.x) <= p.align_x_tol;
        const bool on_axis = std::fabs(p.axis_y - pose.y) <= p.align_y_tol;
        const bool straight = std::fabs(yaw_error) <= p.align_yaw_tol;
        if (near_line && on_axis && straight) {
            phase_ = GateAlignPhase::kEnter;
            target_x = p.goal_x;
        }
    } else {
        target_x = p.goal_x;
    }

    const bool entering = phase_ == GateAlignPhase::kEnter;
    const double kx = entering ? p.k_enter_x : p.k_align_x;
    const double ky = entering ? p.k_enter_y : p.k_align_y;
    const double kt = entering ? p.k_enter_theta : p.k_align_theta;

    VelocityCommand cmd;
    cmd.vx = Clamp(kx * (target_x - pose.x), p.max_linear);
    cmd.vy = Clamp(ky * (p.axis_y - pose.y), p.max_linear);
    cmd.omega = Clamp(kt * yaw_error, p.max_angular);

    // 贴墙降速：净空越小，指令整体按比例压下来。ramp_ref <= 0 时关闭。
    if (p.ramp_ref > 0.0) {
        const double scale = std::max(p.ramp_floor, std::min(1.0, clearance / p.ramp_ref));
        cmd.vx *= scale;
        cmd.vy *= scale;
        cmd.omega *= scale;
    }
    return cmd;
}

} // namespace nav
} // namespace diesel