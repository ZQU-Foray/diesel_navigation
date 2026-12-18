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

#ifndef DIESEL__NAV__NAV_ENGINE_HPP_
#define DIESEL__NAV__NAV_ENGINE_HPP_

#include "diesel/nav/astar_planner.hpp"
#include "diesel/nav/costmap.hpp"
#include "diesel/nav/costmap_view.hpp"
#include "diesel/nav/gate_align.hpp"
#include "diesel/nav/pursuit_controller.hpp"
#include "diesel/nav/regions.hpp"
#include "diesel/nav/types.hpp"

namespace diesel {
namespace nav {

/// 导航引擎：把「规划 → 跟踪 → 判到达 → 必要时重规划」串成一条主循环。
///
/// 这一层**不依赖 ROS**，也不碰话题、时钟、日志——外面喂位姿和 `dt`，它吐速度指令。
/// ROS 适配层（后续）只做话题转换，调 `set_goal()` 与 `step()` 即可。
///
/// 状态流转：`kIdle` → `kPlanning` → `kFollowing` → `kReached` / `kFailed`。
/// 中途偏离路径或停滞过久会重新规划，次数用尽则 `kFailed` + `kProgressStalled`。
class NavEngine {
  public:
    /// 重规划与停滞判定参数。
    struct Options {
        /// 车体半径（米，含余量）：规划与安全自检都按它留余量。
        /// 2027 哨兵**实测车体 593 × 593 × 243 mm**：半宽 296.5 mm、外接半径 419 mm。
        /// 默认取 **0.32**（半宽 + 约 23 mm 余量）——比它小就等于让车贴着墙走；
        /// 取到 0.42（外接圆，能原地转）时 0.8 m 宽的隧道就过不去了。
        double robot_radius{0.32};
        /// 车身方块的**实测半宽**（米）：碰撞预演按它判（593 mm 车 → 0.2965）。
        ///
        /// **不要拿 `robot_radius` 顶**：那是圆盘口径（半宽 + 约 23 mm 余量）。方壳在 45° 时
        /// 角点在 0.2965×√2 = 0.419 m，用 0.32 算就是 0.4525 m——多出来的 3.4 cm 会把
        /// 规划线本来留的余量吃光，车会"明明线能过、却一动也不动"（2026-12-02 实测）。
        double footprint_half_width{0.2965};
        /// 方壳**额外余量**（米）：判碰撞时按 `footprint_half_width + footprint_margin` 当车。
        ///
        /// 为什么需要：方壳校验只判"不重叠"，路径于是贴着墙皮走；控制器还有 1~2 cm 的
        /// 跟踪误差，过拐角时方壳的角就压上去了。留 2 cm 余量实测把"压墙帧"从 898 降到 407
        /// （300 组随机任务），到达率只掉 0.7 个百分点（2026-12-08）。
        ///
        /// 上限受隧道限制：0.74 m 的洞，车 0.593，每侧余量 7.35 cm——
        /// 余量超过 ~4 cm 就会把隧道判成过不去。
        double footprint_margin{0.0};
        /// 优先使用的**更大方壳余量**（米）：先按它规划，找不到路再退回 `footprint_margin`。
        ///
        /// 为什么：3 cm 只够"不重叠"，路径会贴着凸角走（实测只剩 2–3 cm），而纯追踪在弯道的
        /// 跟踪误差 4–12 cm，于是过角时方壳角蹭上去（1000 组 413 帧）。
        /// 5 cm 能把压墙帧压到 150，但会关掉一些本来能过的窄路（少 23 个到达）；
        /// 两段式取了折中：能宽就宽，宽不过去再退回 3 cm。
        /// 0 或 ≤ `footprint_margin` 表示关闭该策略（默认关，`shared.yaml` 里打开）。
        double footprint_margin_strict{0.0};
        /// 窄档要被选中，必须比宽档**短多少米**（`footprint_margin_strict` 的第二半）。
        ///
        /// 为什么需要：原来的兜底条件是「宽档**规划失败**才退窄档」，于是宽档只要绕得出去
        /// （哪怕绕全场）就永不退让。2026-12-10 仿真：同一条 0.74 m 的洞，起点差 2 cm，
        /// 宽档从「10 点直穿」变成「85 点绕行」，绕行途中沿墙磨 14 s、err=5 失败。
        /// 现在两档都算：窄档明显更短才选它；差得不多仍选宽档（多留 2 cm 给跟踪误差）。
        /// 0.5 m 的依据：绕行 vs 直穿差的是米级，而普通拐弯的取舍在几十厘米内——
        /// 取 0.5 m 只会把「真绕远了」的挑出来，不会因为走线微调来回换。
        double margin_prefer_gain{0.5};
        /// 膨胀层的**外半径与内半径之比**：规划图按 `radius` 内切、外到 `radius * span` 衰减。
        ///
        /// 只留 1.2 时，"贵"的只有贴着致死带那 0.064 m（0.32 → 0.384）——A\* 于是贴着安全线拉直线，
        /// 看着就是"蹭角尖"；控制器再切角，实际净空还会更小。
        /// 拉宽到 3.0（外半径 0.96 m）等于告诉规划器"离墙越远越便宜"，路线会自己走到走廊中线；
        /// 2026-11-10 实测（半径 0.25 的旧口径下）角尖净空 0.166 → 0.250 m。
        /// 这是**可选**的舒适项，调大代价是窄道更不愿意走。
        double inflation_span{1.2};
        /// 车离路径超过这个距离才重规划（米）。太小会抖，太大会贴着旧路径死走。
        double deviation_replan_dist{0.50};
        /// 单次任务里最多重规划几次。
        int max_replans{3};
        /// 判停滞的时间窗（秒）：这么久里离目标没有推进，就算卡住。
        double stall_window_s{2.0};
        /// 判停滞的最小推进量（米）。
        double stall_progress_m{0.05};
        /// 安全自检往前看多久（秒）：按当前指令推演这段路程，看会不会撞上去。
        double preview_time_s{0.15};
        /// 撞上去就按这个比例减速（爬行），还不行为零速并重规划。
        double creep_scale{0.25};
        /// 沿指令弧做车身碰撞预演的时间长度（秒）。0 = 退回旧的「单点 + 圆盘」检查。
        ///
        /// 0.6 s 的依据：0.9 m/s 下能提前看见 0.54 m，比「投影 0.15 s（0.13 m）」多出四倍
        /// 刹车距离；再长会把"远处还早着的拐角"也算成阻塞，车会无谓地停。
        double collision_horizon_s{0.6};
        /// 碰撞预演的时间步长（秒）：0.1 s 足够，再小只是多算。
        double collision_step_s{0.1};
        /// 窄区接管（2026-12-10）：路径要穿隧道时，在洞口前接过来做两段式对准，再直进。
        ///
        /// 为什么需要：0.74 m 的洞、0.593 m 的车，车在洞里转不了身（对角 0.839 m）。
        /// 普通 A\* + 纯追踪会斜着切进洞口——规划能过、执行过不去，实测 72 个失败任务
        /// 全是 `err=5`（recovery_exhausted），且都在「必须穿柱子」的那一类。
        /// 关掉 = 旧行为（普通 A\* + 纯追踪），用于 A/B。
        bool gate_align{false};
        /// 离对准线多远内开始接管（米）。太远会抢掉正常跟线，太近来不及摆正。
        double gate_trigger_dist{0.80};
        /// 对准线放在洞口前多远（米）。留 0.65 m：从 1 m/s 刹停约 0.2 m，再加摆正余量。
        double gate_approach_dist{0.65};
        /// 出洞目标放在出口后多远（米）：要整车过线，也要给出口后的转弯留空间。
        /// 0.6 m 时实测：刚过出口就交回，车会在出口侧墙角蹭上方壳（4 个任务卡 8 s）。
        double gate_exit_dist{1.00};
        /// 接管最长持续（秒）。超时交回普通控制，避免在洞口卡死后无法重规划。
        double gate_timeout_s{8.0};
        /// 允许接管的初始横向偏离（米）。偏离更大说明还没走到洞口正面，先让普通控制拉回来。
        double gate_max_lateral{0.60};
        /// 输出端硬安全阀（2026-12-10）：指令出手前，按**本周期 dt** 再扫一遍方壳（1 cm 一步），
        /// 这一周期真会压上墙就把速度按「能安全走的比例」削掉。
        ///
        /// 为什么 `arc_free_factor` 不够：它按 `collision_step_s`（0.1 s）采样，1.5 m/s 下两点
        /// 相隔 15 cm，而实际蹭墙窗口只有 1 帧（20 ms、2–3 cm）——凸角的净空在两次采样**之间**
        /// 凹下去，采样点全落在自由侧，于是"预演说没事、执行照样蹭"。
        /// 2026-12-10 实测：1000 组里 149 个任务各蹭 1 帧，全是这种情况。
        /// 关掉 = 旧行为，用于 A/B。
        bool safety_filter{true};
        /// 安全阀要求的方壳余量（米）。**这是"擦"与"撞"的分界**：
        ///
        /// 0（只判"格心进方壳"）挡不住压测口径的蹭墙——压测按"方壳周长落进致死格"判 hit，
        /// 而致死格有 5 cm 宽，格心还在方壳外 2 cm 时周长已经进格了。
        /// 2026-12-10 实测（1000 组前 318 组）：余量 0 时压墙帧 53 → 61，等于没修。
        /// 取 3 cm = 半个致死格（2.5 cm）+ 1 cm 采样余量，与规划余量同源。
        /// 车实际已经贴得比这更近时，安全阀按**当前能保持的那一档**退让（见 `safety_clamp`），
        /// 否则一进缝里就永远判死、原地罚站。
        double safety_margin{0.03};
        /// 安全阀**扫描窗口**比本拍 `dt` 多出来的部分（秒），给"指令最迟什么时候失效"的余量。
        ///
        /// 谁在用：`nav_node` 的看门狗在「最近一次发布 + dt + 10 ms」发零速（10 ms 抖动余量），
        /// 而轮询周期本身再最多晚 10 ms 才检查到 → 指令最坏能活 `dt + 20 ms`。
        /// 节点把这个 0.02 传进来，安全阀按 `dt + 0.02` 扫，检查窗口才真的覆盖指令的存活窗口
        /// （2026-12-18 独立审计指出：原来只按 dt 扫，最坏差 20 ms）。
        /// 默认 0：不改变库/压测的既有行为（压测直接调 step，不经节点看门狗）。
        double safety_window_extra_s{0.0};
        /// 到点判定的朝向容差（弧度），只在 `NavGoal::require_heading` 为真时用。
        double heading_tolerance{0.05};
    };

    NavEngine() = default;
    NavEngine(const AstarParams& planner_params, const PursuitParams& controller_params);

    /// 外部路径模式（2026-12-02）：直接跟一条已经算好的路径，不走自己的规划。
    ///
    /// 用途：把「规划」交给更擅长的东西（例如 nav2 的 SmacPlanner，按方壳 + SE2 搜），
    /// 本引擎只负责「跟线 + 判到达 + 偏离/停滞处理」。终点取路径最后一点。
    /// @param path 至少两个点；少于两个点直接忽略
    void set_external_path(const Path& path);

    /// 设目标并立刻规划一次。
    /// @return 规划成功返回 `kNone`；失败返回原因，此时状态为 `kFailed`。
    NavError set_goal(const CostmapView& map, const NavGoal& goal, const Pose2& pose);

    /// 推进一个控制周期。
    /// @param out 非空；写本周期速度指令。到达或失败时写零速度。
    NavError step(const CostmapView& map, const Pose2& pose, double dt, VelocityCommand* out);

    NavStatus status() const {
        return status_;
    }
    const Path& path() const {
        return path_;
    }
    NavGoal goal() const {
        return goal_;
    }
    int replan_count() const {
        return replans_;
    }
    NavError last_error() const {
        return last_error_;
    }
    /// 区域表：把「栅格图看不出、但人知道能过」的通道（隧道）标成偏好。
    /// 引擎会在安全层**膨胀之后**再把区域刷回来，否则膨胀会把隧道口糊死。
    void set_preferred_regions(const std::vector<RectRegion>& regions) {
        preferred_regions_ = regions;
        // 区域变了 = 派生图（`safe_`）过期。**别拿版本号 0 当哨兵**：
        // 按接口约定 `content_version() == 0` 是合法返回值（"无版本信息"），
        // 那样 `safe_version_` 被清成 0 之后永远等于地图版本、永远不会重建
        // （2026-12-15 review P0）。用独立的 `safe_invalid_`。
        safe_invalid_ = true;
        // 正在进行的窄区接管也要作废：区域撤了还按旧的对准轴线走，
        // 车会继续往墙里开直到接管超时（review 实测握手期间撤销重叠 24 帧）。
        if (gate_active_) {
            gate_active_ = false;
            controller_.reset();
        }
        gate_abandoned_ = false;
    }
    const std::vector<RectRegion>& preferred_regions() const {
        return preferred_regions_;
    }
    Options& options() {
        return options_;
    }

    /// 最近一帧「弧预演」给出的速度比例（1 = 完全安全，0 = 一动就压墙）。诊断用。
    double last_arc_factor() const {
        return last_arc_factor_;
    }
    /// 本周期是否由窄区接管（诊断 / 压测用）。
    bool gate_active() const {
        return gate_active_;
    }
    /// 本任务里是否检测到「路径要横穿隧道」（诊断用；与是否真的接管无关）。
    bool gate_detected() const {
        return gate_detected_;
    }
    /// 本任务里窄区接管启动过几次。
    int gate_start_count() const {
        return gate_starts_;
    }
    /// 本任务里窄区接管因超时交回普通控制的次数。
    int gate_timeout_count() const {
        return gate_timeouts_;
    }
    /// 本任务里输出安全阀削过几帧指令（诊断用：0 说明预演已经够细，不需要它兜底）。
    int safety_clamp_count() const {
        return safety_clamps_;
    }
    /// 本任务里「宽档找到了路、但窄档明显更短所以选了窄档」的次数（诊断用）。
    int margin_downgrade_count() const {
        return margin_downgrades_;
    }
    /// 本任务里「斜航向兜底」触发几次：按起始航向的路绕开了洞，改按边方向重规划（诊断用）。
    int gate_oblique_retry_count() const {
        return gate_oblique_retries_;
    }
    const Options& options() const {
        return options_;
    }
    /// 回到初始状态（路径清空、控制器归零、计数归零）。
    void reset();

  private:
    /// 规划一次，带"起点在膨胀层里"的兜底：清掉车周围一圈再试一次。
    /// 车已经贴墙时，规划器会把自己的格子当障碍，不兜底就永远发不出去。
    NavError plan_once(const CostmapView& map, const Pose2& pose, const Pose2& goal, Path* out);

    /// 重新规划；成功则更新 `path_` 并回到 `kFollowing`。
    NavError replan(const CostmapView& map, const Pose2& pose);

    /// `step()` 的本体。`step()` 在外面记下这一拍真正发出去的指令（到点收速要用）。
    NavError step_impl(const CostmapView& map, const Pose2& pose, double dt, VelocityCommand* out);

    /// 窄区入口对齐（2026-12-02）：接近隧道口时先把车头摆正，再往里开。
    ///
    /// 差速车只有行进中的弧线转弯可用，而 A\* 给的线常从墙角直插洞口：车带着 20° 的歪
    /// 进隧道，方壳的角一路磨墙（实测 31~47 帧压墙、最深插进 1.6 cm）。这里在离入口
    /// 2.5 m 内、航向差 > 15° 时只转不走，θ ≤ 5° 再正常跟。只对差速底盘生效。
    /// @return true 表示本周期已被它接管
    bool align_before_narrow(const Pose2& pose, VelocityCommand* out);

    /// 窄区接管：路径要穿 `force_open` 区域时，在洞口前对准并直进。
    ///
    /// 触发条件（全部满足）：接管开关打开、车还没进洞、路径确实横穿该洞、
    /// 车在对准线附近（`gate_trigger_dist`）、横向偏离不超过 `gate_max_lateral`。
    /// 接管期间跳过偏离/停滞判定；整车过出口后交回普通控制。
    /// @return true 表示本周期由它接管（`out` 已写好）
    bool gate_control(const CostmapView& map, const Pose2& pose, double dt, VelocityCommand* out);

    /// 在路径上找第一个「要横穿」的隧道口（按路径顺序，且还没被车走过）。
    /// @param entry_x 入口侧 x（+x 方向是 x0，-x 方向是 x1）
    /// @param exit_x  出口侧 x
    /// @param axis_y  通道轴线 y（矩形中心）
    /// @param dir     穿越方向：+1 = +x，-1 = -x
    bool find_gate(const Pose2& pose, double* entry_x, double* exit_x, double* axis_y,
                   double* dir) const;

    /// 把外部地图拷一份，按 `inflate_radius` 膨胀成"安全层"：规划与自检都在它上面做。
    ///
    /// @param inflate_radius 圆盘膨胀半径（米）。**启用方壳校验时必须传 0**：
    ///        方壳自己就是碰撞判据，再叠加圆盘等于双重计（0.82 m 隧道会被算成
    ///        需要 0.62 m 净空，直接判死——2026-12-07 实测：左上→右下从 12.6 m 绕成 19.0 m）。
    void build_safe_map(const CostmapView& map, double inflate_radius);

    /// 把 `center` 周围 `radius` 内**被膨胀层盖住**的格子清成自由（起点/终点兜底用）。
    /// @param source 原图：原图上就是致死/未知的格子**不清**——否则会在薄墙上打出洞，
    ///               规划出的路径直接穿墙（2026-11-07 实测 33 条路径里 13 条穿墙）。
    static void clear_disc(Costmap& map, const CostmapView& source, const Vec2& center,
                           double radius);

    /// 某点附近的最小净空（米）：扫半径内的小窗口，O((2r/res)^2)，够便宜。
    double local_clearance(const CostmapView& map, const Vec2& point) const;

    /// 远离最近障碍的方向（单位向量）；四周都没有障碍时返回 {0,0}。
    Vec2 escape_direction(const CostmapView& map, const Vec2& point) const;

    /// 从 `a` 到 `b` 这一段（按格子采样）是否没有致死/未知格。
    bool segment_clear(const CostmapView& map, const Vec2& a, const Vec2& b) const;

    /// 这个位姿下，车身方块压到障碍了吗（9 点采样：四角 + 四边中点 + 中心）。
    /// 半宽取 `options_.robot_radius`（0.32 ≥ 实测半宽 0.2965，含 2 cm 余量）。
    bool footprint_blocked(const CostmapView& map, const Pose2& pose) const;

    /// 同上，但方壳余量由调用方指定（不让它读 `active_footprint_margin_`）。
    /// @param margin 额外余量（米）。**0 = 只判"真压上"**，用于输出安全阀。
    bool footprint_blocked(const CostmapView& map, const Pose2& pose, double margin) const;

    /// 按 (vx, omega) 从 pose 推演，返回**这一帧能安全走多远**（占 `collision_horizon_s` 的比例）。
    ///
    /// 1.0 = 整段弧都安全；0.0 = 一动就压墙（此时该停下让恢复行为接管）。
    /// 用比例而不是"几档速度"，是因为离散档会让车在 0.9 倍和 0.5 倍之间反复跳。
    /// @note 只按前向 vx 推演；横向分量见 `arc_free_factor_full`（窄区接管专用）。
    double arc_free_factor(const CostmapView& map, const Pose2& pose,
                           const VelocityCommand& cmd) const;

    /// 三轴预演（vx + vy + omega）：窄区接管专用。
    ///
    /// 为什么接管要用它：接管常需要「先横移对准轴线」，而 `arc_free_factor` 只算前向，
    /// 会把横向修正一票否决——2026-12-10 实测 127 个任务因此卡在洞口前 0.88 m、反复超时。
    /// 普通跟线仍用前向版：开环预测横向分量会在弯道把「本来能拐过去的角」误判成撞墙。
    double arc_free_factor_full(const CostmapView& map, const Pose2& pose,
                                const VelocityCommand& cmd) const;

    /// 本周期（`dt`）内按 1 cm 空间步长扫掠方壳，返回**能安全走完的比例**（0~1）。
    ///
    /// 与 `arc_free_factor` 的分工：那个是"远处要不要提前减速"，采样粗、看 0.6 s；
    /// 这个是"这一帧到底会不会压上"，采样细、只看 `dt`。前者防撞墙，后者防蹭角。
    /// @param margin 方壳余量（米）。0 = 只判"真压上"；`safety_margin` = 按"擦"的口径判。
    double swept_free_fraction(const CostmapView& map, const Pose2& pose, double dt,
                               const VelocityCommand& cmd, double margin) const;

    /// 输出端安全阀：把 `cmd` 削到本周期不会压上墙。`step()` 的**每一个出口**都要过它。
    void safety_clamp(const CostmapView& map, const Pose2& pose, double dt, VelocityCommand* cmd);

    /// 车到路径的最短距离（用于偏离判定）。
    double distance_to_path(const Pose2& pose) const;

    /// 是否已满足到达条件。
    bool reached(const Pose2& pose) const;

    AstarPlanner planner_{};
    PursuitController controller_{};
    /// 构造时给的参数：`reset()` 要还回这一份，而不是编译期默认值。
    AstarParams planner_params_{};
    PursuitParams controller_params_{};
    Options options_{};
    /// 按车体半径膨胀过的地图副本：规划与安全自检都用它，不用外部原图。
    Costmap safe_{};
    /// 人标的偏好区域（隧道）：每张派生图膨胀之后都要重新刷一遍。
    std::vector<RectRegion> preferred_regions_{};
    NavGoal goal_{};
    Path path_{};
    NavStatus status_{NavStatus::kIdle};
    NavError last_error_{NavError::kNone};
    int replans_{0};
    /// 停滞判定的基准：上次记录推进时的目标距离与时间累计。
    double best_goal_distance_{0.0};
    double stall_timer_s_{0.0};
    bool has_baseline_{false};
    /// 外部路径模式：只跟外面给的线，不自己重规划（停滞/偏离都不换规划器）。
    bool external_mode_{false};
    /// 最近一帧弧预演的比例（诊断用，不参与控制）。
    double last_arc_factor_{1.0};
    /// 上一拍真正发出去的指令（`step()` 出口处记录）。
    /// 到点判定用它决定能不能立刻清零：上一拍还在快跑就直接归零等于单帧阶跃、
    /// 违反 `max_accel` 契约（审计 PC-3 只修了控制器内部，引擎这一层绕过它）。
    VelocityCommand last_out_{};
    /// 窄区接管状态：只在「洞口前」这一段激活，过出口就交回普通控制。
    GateAlignController gate_{};
    GateAlignParams gate_params_{};
    bool gate_active_{false};
    double gate_timer_s_{0.0};
    double gate_entry_x_{0.0};
    double gate_exit_x_{0.0};
    double gate_axis_y_{0.0};
    double gate_dir_{1.0};
    /// 诊断计数：本任务内是否检测到隧道、启动/超时次数。
    bool gate_detected_{false};
    int gate_starts_{0};
    int gate_timeouts_{0};
    /// 本任务里该隧道已放弃（超时一次就不再反复重触发，交给普通控制换路/失败）。
    bool gate_abandoned_{false};
    /// 当前生效的方壳余量：先试 `footprint_margin_strict`，规划失败再退回 `footprint_margin`。
    /// 预演与执行都用它，保证与规划同一把尺子。
    double active_footprint_margin_{0.0};
    /// `safe_` 是根据哪一版地图建的（`CostmapView::content_version()`）。
    /// 只比宽高会漏掉「同尺寸、内容变了」的更新；只看 `stamp_ns()` 会漏掉就地 `set_cost()` 写入
    /// （2026-12-11 / 12-12 两次 review 的 P0）。
    /// 版本号 **0 = "没有版本信息"**（接口约定）：`step()` 见到 0 一律重建安全图，
    /// 不能拿它跟 `safe_version_` 比——0 == 0 会让安全图永远停在第一版。
    uint64_t safe_version_{0};
    /// `safe_` **必须重建**（区域表改了 / reset 之后）。和版本号分开：
    /// `content_version() == 0` 是接口允许的合法值（"无版本信息"），不能当"失效"用。
    bool safe_invalid_{true};
    /// 诊断计数：输出安全阀削过几帧（含削到零速）。
    int safety_clamps_{0};
    /// 诊断计数：宽档能走、但窄档明显更短而降档的次数。
    int margin_downgrades_{0};
    /// 诊断计数：斜航向兜底触发了几次（按起始航向的路绕开了洞，改按边方向重规划）。
    int gate_oblique_retries_{0};
};

} // namespace nav
} // namespace diesel

#endif // DIESEL__NAV__NAV_ENGINE_HPP_
