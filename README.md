# diesel_navigation

> **L4** · owner 角色：导航

静态地图规划 + 动态障碍规避 + 全向控制器
> 注：2027 哨兵的**实车底盘是四个全向轮**（2026-12-08 主人确认）；本仓的"全向"是设计口径，
> 历史实测数字也都是全向口径。2026-11-28 曾按"仿真实测"判定哨兵为差速——那是仿真车按差速
> 搭出来的假结论，已在 `config/rmul_2027.yaml` 更正。

基于机内预置地图规划，**不用在线 SLAM**。

---

## 现状：框架 + 引擎已落地（2026-11-07）

本仓当前交付的是**寻路框架 + 导航引擎**：公共接口、核心模块、把「规划→跟踪→判到达→重规划」
串起来的主循环，以及两个命令行工具和 2027 赛季真实场地图。全部**不依赖 ROS**，可独立构建与测试。

| 模块 | 内容 | 测试 |
|---|---|---|
| `include/diesel/nav/types.hpp` | 几何、阵营、**兵种（`UnitKind`）**、能力档案、目标、状态、错误码、路径、指令 | `types_test` |
| `include/diesel/nav/costmap_view.hpp` | 代价图只读快照 + 代价编码（偏好 / 自由 / 膨胀 / 未知 / 致死） | — |
| `include/diesel/nav/planner.hpp` | 全局规划器接口 + `PlanningOptions`（预算） | — |
| `include/diesel/nav/controller.hpp` | 局部控制器接口（到达判定不在控制器内） | — |
| `src/grid_map.cpp` | PGM（P5/P2）+ YAML 元数据 → 栅格；world↔grid | `grid_map_test` |
| `src/costmap.cpp` | 静态 / 禁行 / 膨胀 / 动态 四层代价图 | `costmap_test` |
| `src/astar_planner.cpp` | A\*（8 邻接、禁斜穿犄角、视线捷径化、偏好代价） | `astar_planner_test` |
| `src/pursuit_controller.cpp` | 纯追踪（全向、曲率与到点降速、幅值与变化率限幅） | `pursuit_controller_test` |
| `src/nav_engine.cpp` | **主循环**：规划 → 跟踪 → 判到达 → 偏离/停滞重规划；安全层膨胀 + 方壳预演/输出安全阀、起终点兜底、安全自检；**窄区接管**（2026-12-10：路径横穿隧道时交给 `GateAlignController` 对准 + 直进） | `nav_engine_test` |
| `include/diesel/nav/gate_align.hpp` + `src/gate_align.cpp` | **两段式进窄区对准**：先在对准线上摆正，再沿轴直进；反向穿洞取离车头最近的 0/π（方壳对称，不原地转 180°） | `gate_align_test` |
| `include/diesel/nav/params.hpp` + `src/params.cpp` | **参数出代码**：扁平 YAML 两级覆盖（`shared` → `<robot>`），未知键与越界值直接报错 | `params_test` |
| `include/diesel/nav/regions.hpp` + `src/regions.cpp` | **区域表**：把「图上画成墙、但人能过」的隧道补回代价图（`tunnel` 可覆盖墙，`preferred` 不行） | `regions_test` |
| `apps/nav_demo.cpp` | 4 m × 3 m 人造带墙图上跑通「规划→跟踪→到达」；也可读真实 PGM | — |
| `apps/nav_trace.cpp` | 逐帧诊断：位姿/指令/净空/状态，可导 CSV、可只看卡住段 | — |
| `apps/nav_plot.cpp` | 把 `nav_trace` 的 CSV 画到地图上，输出 PPM：单条按速度染色，多条按顺序配色（`--csv` 可给多次） | — |
| `apps/nav_fuzz.cpp` | **随机压测**：固定种子撒 N 组起终点，统计到达率 / 压墙帧 / 里程 / 最小净空；PR 里的数字靠它复现 | — |
| `ros/nav_node.{hpp,cpp}` | **ROS 2 适配层**（可选构建）：`map`+`odom`+`goal_pose` → `cmd_vel`；核心库仍不依赖 ROS | 见下文「ROS 2 适配层」 |
| `maps/rmul_2027/` | 2027 3V3 场地图（512 × 352、0.025 m/格） | — |

**未实现（后续）**：

- **准入闸（出口占用判据）**——窄区接管现在只做几何对准与直进，进洞前不判出口是否被动态障碍占住（等 L3 真数据）；
- **独立恢复状态机（M5 完整形态）**——重规划与「先退再跟」已内建在 `NavEngine` 里，但没有独立的恢复行为层；
- **端到端任务（M6）**：补给区 → 中央控制区的完整路线与可视化；
- **ROS 上游接线**：TF / `diesel_localization` 的位姿（现在节点直接吃 `odom`）、`diesel_vision` 的动态障碍、`diesel_robots` 的装配根；
- **地图语义层与区域表**（坡道 / 高地 / 台阶边沿 / 补给区）尚未标注（隧道已标）；
- **fork 基线清理**（删 `terrain_analysis`、接 `diesel_localization` / `diesel_vision` / `diesel_robots`）。

### 2026-11-07 引擎落地（NavEngine + 真图压测）

- **两级膨胀**：规划与安全自检用「按车体半径膨胀过的图」，让路径自己走中间；早期另建过一张更窄的
  **护栏图**（0.6 × 半径），用作「刹车/自检」的短余量——**2026-12-15 已删**：方壳预演后来改用安全层
  （`safe_`），那张图每步都建、但没有任何地方读它（实测占 1000 组压测墙钟约一半，删掉后结果逐字节一致）。
- **起终点兜底**：`clear_disc()` 清掉车 / 终点周围一圈被膨胀盖住的格子；但**原图上是墙或未知的格子绝不清**
  （清了会在薄墙上打洞——实测 33 条路径里 13 条穿墙）。
- **原点必须继承**：安全图沿用原图 `origin()` 与分辨率；宽高 / 分辨率 / 原点不一致（或内容版本变了）
  就按新图重建（此前写死 `(0,0)`，整张障碍布局偏了 0.4 m；2026-12-13 起原点挪了也会重建）。
- **恢复**：偏离超阈值 / 停滞超时重规划，次数用尽才失败；前方被判死时朝「净空变大」的方向退一小步，
  先退再跟。
- **边界防护**：`dt ≤ 0`、NaN 位姿一律 `kInvalidInput` —— 上游一帧坏数据不许被判成「到了」。
- **验证**：2027 真图 105 组随机任务 + 94 组贴墙起始，**全部到达、0 帧压在致死格**；
  `docs/figures/nav-before-after.png` 是同一任务的前后轨迹与到达数演进（47 → 57 → 64 → 93 → 103 → 105）。

**2026-11-04 按代码审计修正**（审计由队友做，34 条）：

- 控制器前视点改为**从车在路径上的位置起算**——此前前视点固定从路径起点算，20 m 直线只能走到 1.365 m 就来回撞；
- 到点停车走**变化率限幅**，不再一帧从 2.5 m/s 跌到 0；
- 代价图 `inflate()` **幂等**（此前每调一次可通行区缩一圈）；
- 平滑阶段也守 `deadline_ns` 预算；
- PGM 的 `maxval` 参与归一化；坏文件先校验长度再分配；
- A\* 输出路径补**中间点朝向**；`1.02` 平滑余量落成有出处的常量；
- `cost_scaling` 方向修正（越大衰减越快）；未知格参与距离变换；
- 动态障碍支持**过期**（`set_obstacle_timeout_ns`）；亚格宽度的禁行带不再漏；
- 补 `omega` 与到点朝向对齐（`PursuitParams::align_heading_at_goal`，默认关闭）。

## 快速开始

本仓只依赖标准库与 CMake，**不需要 ROS**：

```bash
cmake -S . -B ~/.cache/diesel-navigation-build -DCMAKE_BUILD_TYPE=Release
cmake --build ~/.cache/diesel-navigation-build -j"$(nproc)"
ctest --test-dir ~/.cache/diesel-navigation-build --output-on-failure
```

> 本仓位于 SMB 共享盘时构建目录必须放本地盘（共享盘不支持符号链接）。

在 ROS 2 工作空间中也可以 `colcon build`（`package.xml` 为 `build_type=cmake`），但核心库不依赖 ROS。

### 跑一遍

```bash
# 演示：内置地图（4 m × 3 m，中间一堵墙留一个 1.4 m 的口）
<build>/nav_demo

# 读真实地图
<build>/nav_demo --yaml maps/rmul_2027/rmul_2027.yaml --goal-x 6.6 --goal-y 0.5

# 逐帧诊断：改控制环之前先看数据，别只看红绿
<build>/nav_trace --yaml maps/rmul_2027/rmul_2027.yaml --sx 1.9 --sy 5.1 --gx 6.6 --gy 0.5
<build>/nav_trace --yaml maps/rmul_2027/rmul_2027.yaml --sx 1.9 --sy 5.1 --gx 6.6 --gy 0.5 --csv trace.csv

# 把这一趟画成图：蓝=慢、红=快，绿点起点、红点终点（PPM，--scale 放大）
<build>/nav_plot --yaml maps/rmul_2027/rmul_2027.yaml --csv trace.csv --out trace.ppm --scale 2

# 随机压测（固定种子 = 可复现；退出码非 0 表示有任务没到达）
<build>/nav_fuzz --yaml maps/rmul_2027/rmul_2027.yaml --count 100 --seed 2027 \
                --params config/shared.yaml --robot config/rmul_2027.yaml \
                --regions config/rmul_2027.regions.txt --csv fuzz.csv
```

> `<build>` 指上面 `cmake --build` 用的那个构建目录，例如 `~/.cache/diesel-navigation-build`。

### 参数

参数**不再写死在代码里**（2026-11-10 起）：先读 `config/shared.yaml`（本仓通用），再叠加
`config/<robot>.yaml`（车种 / 赛季覆盖，只写不一样的那几条）。

```bash
<build>/nav_demo  --params config/shared.yaml --robot config/rmul_2027.yaml
<build>/nav_trace --yaml maps/rmul_2027/rmul_2027.yaml --sx 1.9 --sy 5.1 --gx 6.6 --gy 0.5 \
                  --params config/shared.yaml --robot config/rmul_2027.yaml
```

- 格式刻意保持**扁平**（`key: value`，`#` 起注释），不依赖第三方 YAML 库；
- **键名写错、数值不合法都会报错并指到「文件:行」**——静默忽略的代价是「调了半天，发现改的是另一个名字」；
- 每个键的默认值与来历（哪些是**待实测**的借用值）都写在 `config/shared.yaml` 的注释里。

> **升级注意（2026-12-15）**：`engine.guard_ratio_max` 与 `engine.guard_floor_ratio` 已删除
> （「护栏图」在 2026-12-15 删掉了：方壳预演早就改用安全层，那张图每步都建、没人读）。
> 从旧版拷来的 `shared.yaml` 如果还留着这两行，加载会因**未知键**直接报错退出——删掉即可。
>
> **升级注意（2026-12-27）**：`engine.preview_time_s` 与 `engine.creep_scale` 已删除——它们是
> 「安全自检 / 撞了按比例爬行」的旧字段，早被 `arc_free_factor` + `safety_margin` 取代，代码里
> 从来没人读（2026-12-27 对照开源自查时发现是死配置）。旧配置还留着这两行同样会**未知键**报错，删掉即可。
> 删掉之后 `ctest` 与 `nav_demo` 行为与之前一致（60 组随机任务逐字节一致）。

### 区域表（隧道）

2027 场地有两条隧道，PGM 把它们画成实心黑柱（图中量到的墙厚约 0.44 m）——**图上看着就是墙**，
再按车体半径一膨胀，连柱子两侧的空地也糊成致死，路就彻底断了。

隧道真实尺寸（2026-11-10 核对）：**通道净宽约 0.82 m、穿过的高地墙厚约 0.44 m、净高 250 mm**；
哨兵车体 **593 × 593 × 243 mm** —— 宽度够（两侧各 103 mm），**高度只剩 7 mm**（这条软件管不了，
要实车量；超过 250 mm 就必须把隧道从区域表里删掉，不能骗车）。

这一层信息只能由人来标，写在 `config/rmul_2027.regions.txt`：

```
tunnel    3.00 7.05 4.00 7.87     # 上隧道：可覆盖原图上的「墙」
tunnel    8.00 0.12 9.00 0.95     # 下隧道
preferred ...                     # 只想「更想走」、不许覆盖墙的区域
```

```bash
<build>/nav_trace ... --regions config/rmul_2027.regions.txt
```

- `tunnel` 是**人的显式决定**：允许把原图上的致死格打开（未知格永远不打开）；
- 区域要**沿通道轴各放宽约 0.3 m**，否则隧道口仍被膨胀带封死（实测：只标柱子本身，路线一点不变）；
- 实测效果：横穿全图同一任务，**18.10 → 14.48 m**、9.5 → 7.1 s。

### ROS 2 适配层（可选）

`ros/nav_node.hpp` 里的 `NavNode` 把 `NavEngine` 包成一个节点（`ros/nav_node.cpp` 是入口）。**核心库仍然不依赖 ROS**：CMake 里
`find_package(rclcpp QUIET)` 找不到就整个目标跳过，纯 CMake 构建照常可用。

| 方向 | 话题 | 类型 |
|---|---|---|
| 订阅 | `map` | `nav_msgs/OccupancyGrid`（`transient_local`，晚启动也能拿到） |
| 订阅 | `odom` | `nav_msgs/Odometry`（取位姿；**暂不接 TF 树**——定位模块还没接） |
| 订阅 | `goal_pose` | `geometry_msgs/PoseStamped`（RViz 的 2D Goal Pose） |
| 订阅 | `localization/state` | `diesel_localization_ros/LocalizationState`（**`pose_valid` 是放行条件**，见下） |
| 订阅 | `localization/dynamic_obstacles` | `diesel_localization_ros/DynamicObstacleArray`（进代价图动态层） |
| 发布 | `cmd_vel` | `geometry_msgs/Twist`（`vx`/`vy`/`omega`） |
| 发布 | `nav/status` | `diagnostic_msgs/DiagnosticStatus`（只在"能用/不能用"翻转时一条） |

参数：`params_file`、`robot_file`、`regions_file`、`path_topic`、`control_rate`（默认 20 Hz），以及
`pose_timeout`（0.25 s）、`health_timeout`（0.5 s）、`goal_max_age`（0.5 s）、`map_frame`（`map`）、
`localization_state_topic`（默认 `localization/state`）、`dynamic_obstacles_topic`（默认 `localization/dynamic_obstacles`）。
这两个默认值就是 `diesel_localization` 发布的话题名（相对名）；与定位节点放在同一命名空间（如 `/diesel/sentry`）即可直接收到，不需要 remap。
**`control_rate` 必须在 2–100 Hz**：输出安全阀一次最多检查 0.50 s 的运动（`ros/nav_node.hpp` 里 `dt` 的上限），
而一条速度指令在下一拍之前一直有效。周期比这个窗口长，多出来的那段就没人看过——
2026-12-15 review 实测 1 Hz 时车在 0.876 s 压上侧墙（22 帧接触）。节点会在启动时拒绝范围外的值
（`< 2 Hz`：周期超过检查窗口；`> 100 Hz`：量到的周期会被 `dt` 下限 0.01 s 拉长）。
**看门狗**：主线程被规划（0.3–0.95 s）等同步任务堵住时，独立线程上的看门狗会在
`deadline = 发布时刻 + dt + 10 ms`（10 ms 抖动余量）之后、最多再等一个 10 ms 轮询周期，
把 `cmd_vel` 归零——即指令最坏活 `dt + 20 ms`。传给引擎的安全阀扫描窗口也是
`dt + 20 ms`（`Options::safety_window_extra_s`），所以「检查过的窗口」和「指令存活窗口」对齐。
主循环被拖慢到超过 0.50 s 时仍会打 `WARN` 记录这一拍。
**位姿新鲜度**：`odom` 超过 **250 ms** 没更新（PR #4 `PoseGuard` 同口径）就不再闭环，按零速发
（拿冻结位姿继续算会把车推到满速再撞）。**断流归零在独立看门狗里（10 ms 轮询）**，不受控制周期限制：
2026-12-18 review P1 实测旧版（判断在 `on_timer`）2 Hz 要 548–581 ms、20 Hz 要 260–280 ms 才归零，
现在两种频率都在 250 ms 后的一个轮询周期内（回归用例 `command_guard_test`：20 Hz / 2 Hz 均为 260 ms）。
`odom` 恢复后自动继续。
**定位健康失效也走同一看门狗**：`pose_valid=false`、健康消息断流（`health_timeout`）与 `odom` 超时共用
`PoseGuard`，看门狗每 10 ms 判一次 → 不等控制周期，归零并翻一条 `nav/status` ERROR（2 Hz 实测 16 ms）；
持续 80 ms 的短暂失效也会被看到（`nav_node_acceptance_test` 用例 I）。
**四条守卫**（对应 2026-12-08 集成审计 §5.2/§5.4；逻辑在核心库可单测）：

1. **位姿超时**：最后一帧 `odom` 超过 `pose_timeout`（默认 250 ms，与决策侧同口径）→ 停，不再拿旧位姿闭环；
   独立看门狗在 250 ms 后的一个轮询周期内把 `cmd_vel` 归零（见上）。odom 新鲜度按**到达时刻 + `steady_clock`**
   判定，消息自带 stamp 不参与，避免 ROS 时钟域不一致导致误判；
2. **`pose_valid`**：`localization/state` 的 `pose_valid=false` → **立刻**停（看门狗 10 ms 轮询内，不等控制周期），
   并按“定位失效”发一条 `nav/status` ERROR；
   健康消息本身超过 `health_timeout` 也按不可用处理（把“失去消息”和“消息说没事”分开）；
3. **目标帧**：`goal_pose.header.frame_id` 必须是 `map_frame`，空帧同样拒绝（错帧的线等于另一张地图的线）；
   `stamp` 非零且超过 `goal_max_age` 也拒绝（积压/回放的目标）；`stamp=0` 只警告不拒（RViz 可能不带）；
4. **动态障碍**：`localization/dynamic_obstacles` 按圆刷进代价图动态层（只取几何，不解释语义）；空数组表示“这一帧没有”。
   寿命 500 ms（`Costmap` 默认 `obstacle_timeout_ns_`）：有独立 20 ms 过期检查，**消息断流也会清**（不依赖下一条消息）；
   静态地图更新后，仍没过期的障碍按**原始到达时刻**补盖回动态层。畸形输入（NaN/Inf 的圆心或尺寸、负尺寸、
   圆心不在图上）丢弃；**等效半径超过 1 m 截断到 1 m**（不整条丢；`sanitize_dynamic_obstacle`，可单测）。

找不到 `diesel_localization_ros` 时节点仍能编（只降级成“只看 odom 新鲜度”），编译输出里会写明用了哪套。
**目标早于位姿**：`goal_pose` 先到、`odom` 后到也没关系——第一帧位姿到达时会补做挂起目标的规划。
**到点收速**：进入 `xy_tolerance` 时若上一拍还在以高于 `max_accel*dt` 的速度跑，先按一步限幅把速度
收下来（方向不变、过安全阀），速度降到一步之内再报到达——不会一帧从 0.375 m/s 直接清零。

```bash
source /opt/ros/humble/setup.bash && colcon build
./install/diesel_navigation/lib/diesel_navigation/nav_node \
  --ros-args -p params_file:=$PWD/config/shared.yaml \
             -p robot_file:=$PWD/config/rmul_2027.yaml \
             -p regions_file:=$PWD/config/rmul_2027.regions.txt
```

2026-11-10 在 Ubuntu 22.04 + Humble 上验证：`colcon build` 过；喂一张 4×3 m 带墙的地图 +
固定位姿 + 目标后，节点规划出 6 个路径点、`cmd_vel` 达到 2.5 m/s 限速（20 Hz，120 帧）。

那个冒烟测试就在 `ros/smoke_nav_node.py`（rclpy，手动跑，不进 CI）：

```bash
python3 ros/smoke_nav_node.py     # 5 秒内收到 |v| > 0.1 m/s 即 PASS
```

> **还没接的**：TF 树（位姿仍直接吃 `odom`，定位的 `pose` 只当放行条件）、
> `diesel_vision` 的语义标签、参数动态重配。这些等上游接口定了再接，不然接口会返工。

### 仿真验收脚本（手动跑，先起 `navigation_sim.launch.py`）

```bash
export NAV_WS_SETUP=~/ws/install/setup.bash    # 仿真所在工作区，默认就是它
export NAV_NODE_BIN=install/diesel_navigation/lib/diesel_navigation/nav_node
python3 ros/sim_acceptance.py   # A 断 odom / B 错帧 / C 正帧 / D pose_valid
python3 ros/verify_extra.py     # ② 过期目标被拒、④ 动态障碍真的进代价图
```

> 本机踩过的坑：这台 WSL 上 Fast DDS 的**数据面**不通（discovery 能看到端点、消息收不到），
> 换 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` 才通；两个脚本里已经内置这个环境变量。

## 依赖

| 类型 | 依赖 |
|---|---|
| **自研仓** | 上游：`diesel_interfaces`（X2）、`diesel_platform`（L1/L2）、`diesel_localization`（L3） |
| **第三方** | CMake ≥ 3.16、C++17 |

## 接口

> 本仓当前对外是 **C++ 库**，不是 ROS 节点；ROS 适配层后续加入。

| 头文件 | 命名空间 | 公共类型 / 函数 | 契约 |
|---|---|---|---|
| `diesel/nav/types.hpp` | `diesel::nav` | `Vec2` `Pose2` `Side` **`UnitKind`** `Capability` `TraversalProfile` `NavGoal` `NavStatus` `NavError` `Path` `DynamicObstacle` `VelocityCommand` | 失败必须带原因；动态障碍只按几何消费，**不做敌我识别**；兵种只换数值、不改接口 |
| `diesel/nav/costmap_view.hpp` | `diesel::nav` | `CostmapView` | 只读快照；代价**数值越小越划算**；`data()/stride()` 供热路径直接寻址 |
| `diesel/nav/planner.hpp` | `diesel::nav` | `GlobalPlanner` `PlanningOptions` | 纯函数式；代价必须当**边权重**用；必须遵守预算，不许阻塞 |
| `diesel/nav/controller.hpp` | `diesel::nav` | `LocalController` | 有状态；输出前必须限幅；**到达判定由状态机负责** |

## 纪律

- **只做寻路**：敌我识别归 `diesel_vision`，定位与地图归 `diesel_localization`，机间通信本赛季不允许；
- **激光只参与定位**，不进代价图、不做地形分析；
- 不用在线 SLAM；地图是离线资产，随赛季版本化；
- 动态障碍只按几何消费，**不解释语义**；
- **兵种接口预留**：`Capability::kind` 已有哨兵 / 步兵 / 重装三个取值，但本仓**只消费哨兵**的数值；步兵与重装只是把数值换成它们的，接口不变（2026-11-02，评审意见）；
- 依赖方向见 `.diesel-layer`；本仓不得依赖 `diesel_robots`。

## 上下游

| 方向 | 对象 |
|---|---|
| **上游**（本仓依赖谁） | `diesel_interfaces` · `diesel_platform` · `diesel_localization` |
| **下游**（谁依赖本仓） | `diesel_robots` · `diesel_ws` |

## 设计文档

- [寻路框架设计](docs/nav_architecture.md)——职责边界、代价图分层、语义层、通行档案、验收矩阵
- 决策记录见 [decision.md](decision.md)；计划与进度见 [plan.md](plan.md)

## 参考

- [算法结构](https://github.com/ZQU-Foray/foray_docs/blob/main/algorithm_structure.md)
- [仓库结构](https://github.com/ZQU-Foray/foray_docs/blob/main/repository_structure.md)
- [组织贡献指南](https://github.com/ZQU-Foray/.github/blob/main/CONTRIBUTING.md)
