# 开发计划

## 任务列表

### 寻路框架（M0–M6，设计见 `docs/nav_architecture.md`）

- [x] **M0 设计**：契约、代价图分层、语义层、通行档案、验收矩阵
- [x] **M1a 接口**：`types.hpp` / `costmap_view.hpp` / `planner.hpp` / `controller.hpp`（header-only，零警告；已按评审修正契约）
- [x] **M1b 地图**：`GridMap`（PGM P5/P2 + YAML 元数据 + 三态代价 + world↔grid），独立测试全绿
- [x] **M2 代价图**：静态层 + 禁行层（多边形）+ 膨胀层（倒角距离变换，半径由 `min_passable_width` 推出）+ 动态层占格
- [x] **M3 全局寻路**：A\*（8 邻接、禁斜穿犄角）+ 视线捷径化 + 失败原因分类；支持**偏好代价**（隧道优先）
- [x] **M4 局部控制**：纯追踪（全向）+ 曲率降速 + 到点降速 + 幅值/变化率限幅
- [x] **M4.5 引擎（2026-11-07）**：`NavEngine` 把「规划 → 跟踪 → 判到达 → 偏离/停滞重规划」串成主循环；
  安全层膨胀 + 方壳预演/输出安全阀、起终点兜底、安全自检；`nav_demo`、`nav_trace` 两个工具；
  2027 真图资产 `maps/rmul_2027/`；压测 105 组随机 + 94 组贴墙起始，全部到达、0 帧压致死格
- [ ] **M5 恢复与状态机**：清图 → 旋转 → 后退 → 重规划 → 上报。
  **部分已内建**：偏离/停滞重规划、「先退再跟」都在 `NavEngine` 里；**独立的恢复状态机尚未做**
- [x] **M4.6 窄区接管（2026-12-10）**：`GateAlignController` 接进 `NavEngine`（`engine.gate_align`）。
  路径横穿 `force_open` 区域时，在洞口前 0.65 m 的对准线接管：先摆正、再沿轴直进，整车过出口 1.0 m 后交回。
  反向穿洞取离车头最近的 0/π（方壳对称，不原地转 180°）；接管期间跳过偏离/停滞判定，8 s 超时兜底。
  A/B 数字见 `decision.md`。
- [x] **M4.7 输出端硬安全阀（2026-12-10）**：指令出手前按**本周期 dt** 用 1 cm 步长扫一遍方壳，
  会蹭就把速度按能走的比例削掉；削到零时**拆分量**沿墙平动，不原地罚站（`engine.safety_filter`）。
  根因：`arc_free_factor` 每 0.1 s 采一次样（1.5 m/s 下 15 cm），而蹭墙窗口只有 1 帧（2–3 cm）。
  1000 组同种子：压墙帧 154 → **0**，到达 1000 → 1000，平均耗时 4.73 → 4.74 s，过洞 237/237。
- [ ] **M5 准入闸**：进洞前判出口是否被占（走廊占用 / 出口空间 / 轴对齐），等 L3 动态障碍数据。
- [ ] **M6 端到端**：2027 3V3 地图上跑通「补给区 → 中央控制区」、路径可视化。
  **离线压测已做**（随机起终点全到达、前后对比图见 `docs/figures/`）；
  **轨迹出图已做**（`nav_plot`，2026-11-10）；但**任务级端到端（按区域起终点跑完整任务）仍未做**
- [x] **2027-01-01 电控联调（哨兵下位机暂不用 `chassis_wz`）**：`rmul_2027.yaml` 关
      窄区对准（`engine.gate_align: false`）、显式关到点对朝向（`pursuit.align_heading_at_goal: false`）、
      平移限速对齐下位机 0.5 m/s（`pursuit.max_linear: 0.5`，限的是合速度模长）。
      全向纯追踪本身不输出 ω，关掉两项后 nav 的 ω 恒为 0；接上 `chassis_wz` 后再开回并复测。
      `params_test` / `nav_engine_test` 用新配置重跑通过。见 `decision.md` 2027-01-01。

- [x] **ROS 2 适配层（2026-11-10）**：`ros/nav_node.cpp`（**可选构建**：找不到 rclcpp 就跳过，
      核心库仍只依赖标准库）。订阅 `map` / `odom` / `goal_pose`，发布 `cmd_vel`；
      Ubuntu 22.04 + Humble 上 `colcon build` 通过，喂地图+位姿+目标的集成冒烟 **PASS**。
      未接 TF / `diesel_localization`（现在直接吃 `odom`）。

### 原基线清理（承接 fork 分支）

- [ ] 清理 fork：删除 terrain_analysis 等已定删除项
- [x] 把导航参数抽出为 `shared.yaml` + `<robot>.yaml` 两级（2026-11-10：
      `config/shared.yaml` + `config/rmul_2027.yaml`，`params` 模块 + `params_test`，两个工具都能 `--params/--robot`）
- [ ] 接 `diesel_localization` 的位姿与地图（替代当前直连）
- [ ] 接 `diesel_vision` 的动态障碍（替代自建障碍源）
- [ ] 拆出 `diesel_robots` 装配根，本仓只留算法

## 当前 Agent State

`NAV_ENGINE_DONE + ROS_NODE + GATE_ALIGN` —— 框架、引擎、参数、区域表、诊断与出图工具都落地；
窄区两段式已接进 `NavEngine`（2026-12-10，1000 组到达 76.7% → 100%、压墙帧 818 → 154）；
输出端硬安全阀同日落地，压墙帧 **154 → 0**（到达与耗时不变）；
ROS 2 适配层（`ros/nav_node.cpp`，可选构建）也通了：VM 里 `colcon build` 过、喂地图+位姿+目标的集成测试 PASS。
剩下的是 **TF / 定位接线、M5 独立恢复状态机与准入闸、M6 任务级端到端、实机验证**。

> 2026-11-10：文档与代码对齐；同日加参数模块、区域表、出图工具、拐角缩前视、ROS 节点。

## Before Snapshot

commit hash:   （本次提交；引擎侧见 `c323eb1`）
branch:        feat/nav-skeleton
modified files: 2026-11-10 仅文档（`README.md`、`plan.md`、`tree.md`、`decision.md`）
risk level:    L1（纯文档，无代码改动）

## 模糊点与待确认项

- **2027 赛季不允许机间通信**（已落进设计与决策）：本仓不假设共享状态，
  动态障碍只按几何消费；敌我识别属 `diesel_vision`，本仓不参与。
  仍需队里定：**三台车抢同一条走廊**时如何赛前分工（YAML 写死）
- **隧道尺寸已核（2026-11-10）**：通道净宽约 0.82 m、穿过的高地墙厚约 0.44 m、净高 250 mm；
  **高地坡道坡度、工作台高度**仍未查到。
- **车体尺寸已给（2026-11-10）**：哨兵 **593 × 593 × 243 mm** → 半宽 296.5 mm、外接半径 419 mm。
  `robot_radius` 取 **0.32 m**（半宽 + 余量）；标定参数（最大速度、最大爬坡角）仍待实测。
  **注意**：车高 243 mm 对隧道净高 250 mm 只剩 7 mm，实车量超了就得把隧道从区域表删掉。
- 地图资产已有场地栅格图（`maps/rmul_2027/`），但**区域表与语义层（坡道 / 高地 / 台阶边沿 / 补给区）尚未标注**
- 本仓接口尚未冻结，任务清单为**方向性**的，落地顺序以 `foray_docs/algorithm_structure.md` §9 演进阶段为准
- 依赖的自研仓尚未建齐，跨仓任务需等对方 `README.md` 明确接口后再启动

## Vector Backend Status

Backend: Markdown
Status:  ready
Environment: 仓库内 Markdown 文档（无外部向量后端）
Index: 本仓 `README.md` / `tree.md` / `decision.md`
Initialization: 2026-02-19
Commit: （首次提交）

## Acceptance Criteria

- [x] 本仓能独立 `colcon build`——2026-11-07 CI 的 `build-ros2` 作业里，
      `colcon build` / `colcon test` 都是真跑过（不是 skipped），四个检查全绿
- [x] CI 绿灯（2026-11-02：「All checks have passed」，4 个检查）
- [x] 每个新增模块带独立可执行测试（`grid_map_test` / `costmap_test` / `astar_planner_test` /
      `pursuit_controller_test` / `nav_engine_test` / `types_test`）
- [ ] PR #1 合入：**只差有人 Approve 与实机验证**（代码不再改动）

## 2026-12-09 · 集成审计的导航侧四条守卫（已落地，待评审）

对应 `ZQU-Foray` Discussion #15 的 §1.3 P-2 / §5.2 / §5.4：

- [x] `nav_guards.{hpp,cpp}`：`PoseGuard`（odom 超时 + `pose_valid` + 健康超时）、`GoalGuard`（帧名 + 时间戳）
- [x] `nav_node` 接 `localization/state` 与 `dynamic_obstacles`，翻转时发 `nav/status`
- [x] `nav_node` 的类抽到 `ros/nav_node.hpp`，进程内集成验收 `nav_node_acceptance_test` 8/8 通过
- [x] `test/nav_guards_test.cpp`：12 组断言，进 `ctest`
- [x] 顺手修掉 `apps/nav_region_fuzz.cpp` 在 `ef9d88c` 里的整文件乱码（`heat_hit` 被注释掉，分支上编不过）
- [ ] `NavigateToGoal` Action：等 `diesel_interfaces` 冻结契约（不在本仓可解范围）

### 复验（2026-12-09，从零构建，不复用旧二进制）

| 判据 | 结果 |
|---|---|
| 位姿超时 + `has_pose_` 复位 | ✅ 进程内 243 ms / 仿真 47 ms 归零 |
| `pose_valid=false` 停 | ✅ 60 ms / 47 ms 归零 + 1 条上报 |
| 目标帧校验 | ✅ `frame_id="odom"` 目标 0 运动 |
| 目标时间戳校验 | ✅ 10 s 前的目标被拒；同点换新鲜戳即动（1.771 m/s） |
| 失效上报 `nav/status` | ✅ 每个场景各 1 条 ERROR |
| 动态障碍接入 | ✅ 自造一帧 0.6 m 障碍 → 日志 `障碍 1`、速度 1.771→0.423（上游 L3 仍待真雷达） |
| 压测工具乱码修复 | ✅ 从零编译通过；20 任务，热力 CSV 54 行 |
| `ctest` | ✅ 10/10 |

验收脚本：`ros/sim_acceptance.py`、`ros/verify_extra.py`（跑法见 README）。

### 2026-12-31 并入 `feat/gate-wire`（PR #6）

- [x] `fix/integration-guards`（PR #4）合入 `feat/gate-wire`：解 6 处冲突（costmap 取 #6 新版；
  `nav_node` 统一为 `nav_node.hpp` 类 + `nav_node.cpp` 入口，保留看门狗 / 外部路径 / 动态 dt 并叠加守卫；
  CMake / README / tree / decision 合并）
- [x] 复验：纯 CMake `ctest` 12/12；ROS + 定位包 `ctest` 13/13（`nav_node_acceptance_test` 8 条全 PASS）；
  CI 模式（无定位包）0 警告编译、`ctest` 12/12
- [x] 验收：错帧目标 0 运动；断 odom 240–248 ms 归零 + 1 条 ERROR；`pose_valid=false` 40–60 ms 归零
  + 1 条 ERROR；恢复后重新出速度
- [x] 压测 seed 2027 ×1000：1000/1000 到达、撞墙 / 蹭墙 0 帧、最差方壳净空 0.025 m、steps 90771、
  replans 0（与并入前 #6 基线逐项一致）
- [x] 2026-12-31 review P1（hxsdds）：`dynamic_obstacles_topic` 默认值改 `localization/dynamic_obstacles`
  （与 `diesel_localization` 一致）；`nav_node_acceptance_test` 新增用例 E（不传 topic 参数）→ 收到 1 条并进动态层；
  旧默认值下 E 两条 FAIL（反向确认）
- [x] 复验：ROS + 定位包 `ctest` 13/13（acceptance 7.82 s）；CI 模式（无定位包）0 警告、12/12；纯 CMake 12/12
- [x] 2026-12-31 review P2：动态障碍 `centroid` / `size` 输入防护——核心 `sanitize_dynamic_obstacle`
  （NaN/Inf、负尺寸丢弃；半径上限 1.0 m）+ 节点圆心在图内检查；`nav_guards_test` 单测 +
  `nav_node_acceptance_test` 用例 F（异常输入）→ 纯 CMake 12/12、ROS + 定位包 13/13、CI 模式 12/12
- [x] 2026-12-31 第二轮 review P1：`pose_valid=false` 接进独立看门狗（10 ms）→ 立即零速 + ERROR；
  验收 I：2 Hz 持续失效 16 ms、80 ms 短失效 16 ms、恢复后重新出速度；20 Hz 断言 ≤100 ms（实测 61 ms）
- [x] 2026-12-31 第二轮 review P1：静态地图更新后按原始到达时刻补盖未过期动态障碍（`sync_dynamic_layer(true)`）；验收 G
- [x] 2026-12-31 第二轮 review P2：动态障碍断流 500 ms 自动过期（20 ms 独立定时器）；验收 H（持续更新 / 空数组 / 断流）
- [x] 2026-12-31 第二轮 review P2：半径超 1 m 由整条丢弃改为截断到上限（接口契约不保证 size 上限）；单测 + 验收 F 更新
- [x] 复验：纯 CMake 12/12；ROS + 定位包 13/13（acceptance 15.11 s）；CI 模式 0 警告、12/12
- [ ] hxsdds 复审通过、合入 `dev`
