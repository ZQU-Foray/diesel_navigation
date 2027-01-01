# 关键工程决策日志

> 记录 fork patch、换版本、**破坏性接口变更**、架构取舍。
> 格式见 `foray_docs/repository_structure.md` §7.2。

---

## Decision

Date: 2026-02-19

Context: 本仓从 0 初始化。需要确定它在整体架构中的位置与依赖边界。

Decision: 本仓定位为 **L4** 层，owner 角色为「导航」，
依赖层级 X2、L1、L2、L3、L4。

Reason:
- 切分判据 C1–C6 见 `foray_docs/repository_structure.md` §1
- 粒度结论：**一个仓 = 一个团队角色 + 一个变更率档位**
- 基于机内预置地图规划，**不用在线 SLAM**

Alternatives:
- 并入相邻仓（减少仓库数量，但违反团队边界或变更率差异）

Rejected:
- 按 ROS 2 package 粒度切仓 —— 会导致版本矩阵地狱
- 按分层机械切仓 —— 会切断团队边界（Conway）

---

## Decision

Date: 2026-10-27

Context: 寻路框架落地，需要先定全局规划器。参考基线 `fork` 分支用
`nav2_theta_star_planner/ThetaStarPlanner`。

Decision: **第一版用 A\*（8 邻接、禁止斜穿犄角、视线捷径化），θ\* 作为候选不默认启用。**

Reason:
- 2027 赛季 3V3 战场 12000 × 8000 mm（规则手册 P.22），0.05 m/格仅 240 × 160 格，
  A\* 搜索空间小，可测、可复现；
- θ\* 的收益是省掉折线平滑；本场地尺度下收益不明确，先不做；
- A\* 的失败原因（图外起点 / 致死目标 / 空间耗尽）更容易分类上报。

Alternatives:
- 直接上 θ\*：少一层平滑，但与基线实现绑定更紧，且没有实测收益支撑
- NavFn / Smac：取决于 Na2 插件生态，与本仓"不依赖 ROS 才能测"冲突

Rejected:
- 沿用 Nav2 的 planner server 形态 —— 核心算法要能脱 ROS 单测

---

## Decision

Date: 2026-10-27

Context: 2027 赛季场地含高地（高 400 mm，两级台阶）、隧道、以及"一方补给区相对对方
是补给禁区"的规则（规则手册 P.25 图 3-8、P.26 图 3-7）。

Decision: 代价图不做单一静态版本，而是**按「阵营 × 兵种能力」生成视图**
（`TraversalProfile`），由 YAML 提供，本仓只消费。

Reason:
- 禁区是相对阵营的，同一张地图红蓝两侧可通行域不同；
- **2027 队伍决定：哨兵不考虑上高地** ⇒ 哨兵视图里高地是硬障碍，
  中央高地把战场切成两条走廊，这是哨兵寻路的主要拓扑特征；
- 兵种差异放 YAML，符合「新增兵种只加配置不重编译」的复用判据。

Alternatives:
- 每个兵种各存一张地图：地图重复、易漂移，赛季改图要改多份

Rejected:
- 在代码里 `if (robot == sentry)` 判断兵种 —— 兵种差异不得进算法层

---

## Decision

Date: 2026-10-27

Context: 基线栈用 `terrain_analysis` / `terrain_analysis_ext` 在线判断可通行地形，
而本仓已定删除这两项，并规定激光只用于定位。

Decision: **用地图资产里的静态语义层（坡道 / 高地 / 台阶边沿 / 禁行区）替代在线地形分析。**

Reason:
- 删除地形分析后，"能不能上高地、能不能下台阶"没人判断了，必须前置到地图；
- 地图是随赛季版本化的离线资产，标注一次即可复用，且可单测、可回放；
- 代价是地图变更需重标——可接受，因为地图本来就不是实时数据。

Alternatives:
- 保留 terrain_analysis：违反"激光只定位"的纪律
- 靠视觉判断地形：`diesel_vision` 不做地形，且引入新的失效面

Rejected:
- 让规划器"试探性"通行 —— 单败淘汰赛制下不可接受

---

## Decision

Date: 2026-10-27

Context: 参考基线局部代价图挂了 `pb_nav2_plugins` 的 `IntensityVoxelLayer`
（用激光强度生成障碍层），与组织算法结构冲突。

Decision: **不引入 intensity 体素层；动态障碍只来自 `diesel_vision` 的 `WorldSnapshot`。**
（2026-12-17 旧视觉契约退役后：动态障碍改由**定位**的 `DynamicObstacleArray` /
`localization/dynamic_obstacles` 提供，见文末 2026-12-19 记录。）

Reason:
- `foray_docs/algorithm_structure.md` §1.4 明确：激光不参与避障/地形/代价地图；
- 动态障碍需要区分敌我，激光强度既无标号也无语义；
- 单点故障：激光已承担定位，不应再承担避障。

Alternatives:
- 保留激光障碍层做兜底：与纪律冲突，且调试时难以判断谁的错

Rejected:
- 把激光点云转 laser scan 再进代价图 —— 属于已定删除项

---

## Decision

Date: 2026-10-27

Context: **2027 赛季不允许机间通信。** 而 `foray_docs/algorithm_structure.md` §1.5
的"区分敌我"方案是「队友广播自身位姿 − 己方 = 敌方」，§2.5 的分布式协同也以通信为前提。

Decision: 本仓**不假设任何机间共享状态**，也**不承担敌我识别**：
动态障碍只按几何消费（位置 / 外接半径 / 时间戳），是敌是友不归本仓判断；
多车分工只允许写进赛前 YAML（隐式协同），不做运行时协商与让路请求。

Reason:
- 没有通信就没有可信的队友位姿，本仓无法从动态物体集合里"减掉己方"；
- 敌我识别归属 `diesel_vision`，导航只负责"往哪儿走、怎么绕"；
  本仓一旦解释语义，上游检测的失效就会直接变成规划的失效，职责边界也随之模糊；
- 若假设"它会动开"而留窄间隙，一旦对方不动就撞——单败淘汰下不可接受；
- 完全离线化后，本仓可回放、可单测，不依赖其它车的在线状态，也不依赖上游检测质量。

Alternatives:
- 消费上游的敌我标签并按标签调整避让：超出本仓职责，且标签抖动会污染规划；
  若日后确需，应由决策层显式下发"更宽的避让要求"，本仓仍不解释语义
- 赛前固定区域分工（选此路）：零通信成本，代价是灵活性

Rejected:
- 假装有通信、留隐患接口 —— 会让上层误以为能协商
- 依赖裁判系统或云端的间接通信 —— 时延与可用性不可控
- 在本仓里做敌我分类（无论来自通信还是视觉）—— 职责边界模糊，
  且把上游模块的失效变成规划层的失效

---

## Decision

Date: 2026-10-28

Context: 队内要求：**优先走隧道**。而 A* 的默认行为只认"最短"，不会偏向某条固定路线。

Decision: 在代价图里加一档**偏好代价**（`kCostPreferred`），A* 用 `prefer_weight` 折算成小于 1 的
行走权重；**偏好只影响代价，不改变可通行性**，且捷径化必须按代价判断是否可跳。

Reason:
- "优先"是软约束：隧道封了、或者绕得太离谱，还是要能走别的路——所以不能做成硬禁行；
- 偏好权重小于 1 会破坏启发式的可采纳性，因此启发式按最小权重缩放；
- 捷径化如果只看"通不通"，会把绕隧道的结果抄成直穿，偏好等于白设——这条在测试里被抓到过。

Alternatives:
- 把隧道设成"唯一通路"（硬禁行其他路）：太脆，隧道一旦不可用就无解
- 在决策层给隧道发目标点、分两段规划：可行，但把路线知识泄漏到上层

Rejected:
- 用负数或负代价表达偏好 —— 破坏 A* 的单调性

---

## Decision

Date: 2026-10-28

Context: 主人评审接口，提了五条：代价编码与语义矛盾、快照无版本时间戳但错误码里引用了"版本不匹配"、
到达判定归属不清、`plan()` 无预算、`cost_at()` 逐格虚函数进热路径。

Decision: 五条全改，接口作破坏性调整（本仓尚未发布，允许）。

Reason / 改动明细:
1. **代价编码统一为"数值越小越划算"**：`kCostPreferred = 0`、`kCostFree = 1`，膨胀带 2..252 不变。
   同时把"必须把代价当边权重、不得二值化"写进 `GlobalPlanner` 契约。
2. **`CostmapView::stamp_ns()`**：快照自带版本时间戳，`kInvalidInput` 的"版本不匹配"才有判断依据。
3. **到达判定归状态机**：控制器只管跟路径，新增 `stop_tolerance()` 并明确它**不产生 `kReached`**。
4. **`PlanningOptions{max_expansions, deadline_ns}`**：预算进签名，超预算必须返回 `kNoPath` 且不许阻塞。
5. **`data()` / `stride()`**：热路径可直接寻址；返回 `nullptr` 表示退化为 `cost_at()`。

Alternatives:
- 只在文档里写"实现自行遵守预算"：不可验证，等于没写
- 保持 `free = 0` 靠特判绕过：读的人一定会绊跤（就是这次的起因）

Rejected:
- 把到达判定塞进控制器：控制器拿不到 `NavGoal`，会逼着实现各自造一套容差

---

## Decision

Date: 2026-11-02

Context: PR #1 的评审（RyanZhangK）提了两条：**保留不同兵种的接口**
（队内计划让半自动步兵与重装复用本仓的规划器），以及 **CI 没有全部通过**。

Decision:

1. **兵种接口预留**：`types.hpp` 增加 `enum class UnitKind { kSentinel, kInfantry, kHeavy }`，
   `Capability` 增加 `kind`（默认 `kSentinel`）。本期**只消费哨兵**的数值；
   步兵 / 重装只用于证明「同一套接口换数值就够」，不实现它们的策略。
2. **`.clang-format` 入库**：从组织风格拷入仓库根目录（4 空格、`PointerAlignment: Left`、
   列宽 100），并把全部源码按它重排。`lint-c` 失败的原因是仓库缺这个文件，
   clang-format 会回退到 LLVM 默认（2 空格 + 右对齐指针），把手写代码全部判成违规。

Reason:
- 评审关心的是「将来要不要改接口」，不是「现在要不要做步兵」——所以只加字段、不加行为。
- 长期红灯会让人习惯性忽略 CI（CI 模板注释里也写了这条），必须在本次 PR 内修掉。

Alternatives:
- 等真要接步兵时再加 `kind`：届时上游已按「哨兵专用结构体」接线，改动面更大。
- 在 CI 里塞 `-style=...` 或删掉 `lint-c`：等于绕过契约，不采纳。

Rejected:
- 把 `UnitKind` 做成策略基类 / 工厂：本期没有任何按兵种分叉的行为，属于超前抽象

---

## Decision

Date: 2026-11-04

Context: 队友对 PR #1 贴了一份代码审计（19 KB，34 条：1 个 blocker、4 个 high、14 个 medium、
15 个 low）。结论是「编译得过、测试全绿、但核心回路没接通」：控制器 20 m 直线只走到 1.365 m
就开始来回撞；`inflate()` 每调一次可通行区缩一圈；到点一帧从 2.5 m/s 跌到 0。

Decision: **34 条全改，公共接口保持不变**；每条修复都先补一条「去掉修复就会红」的回归测试。

Reason / 改动明细（关键几条）：

1. **前视点从「车在路径上的位置」起算**——此前固定从路径起点算，等于让车追一个永远越来越远的目标。
2. **停车走变化率限幅**，不再一帧把速度打到零（契约写 0.3 m/s²，实现是瞬时）。
3. **`inflate()` 幂等**：维护「膨胀前快照」，层写入先还原再写——否则每清一次圈就把整张图的膨胀抹掉。
4. **平滑阶段也守 `deadline_ns`**：预算不是只给搜索用的。
5. **`cost_scaling` 方向修正**（越大衰减越快）；**未知格参与距离变换**，否则贴边界的路和穿中央一样便宜。
6. **动态障碍会过期**（`set_obstacle_timeout_ns`，默认 500 ms）——此前 `stamp_ns` 从没被读过。
7. **PGM `maxval` 参与归一化**；坏文件先算数据量再分配，不许先 `assign` 再校验。
8. **A\* 路径补中间点朝向**；`1.02` 平滑余量落成有出处的常量。

Alternatives:
- 只改 blocker 与 high、把 medium/low 挂着：审计里 medium 过半是「文档与实现不符」，留着就是下一轮的口径混乱

Rejected:
- 让审计方来改：别人的眼睛只能指出问题，改与验证得自己做，否则「能改的都改了」和「验过了」还是会混成一句

---

## Decision

Date: 2026-11-07

Context: 框架只有零件——规划器、控制器各测各的，没有一层把它们串起来；
拿真图跑，路径穿墙、车压致死格、贴墙起步原地罚站。

Decision: 新增 **`NavEngine` 主循环**（不依赖 ROS），并在它内部定下四条硬规矩：

1. **两级膨胀**：规划与安全自检用「按车体半径膨胀过的图」（让路径自己走中间）；
   刹车另用更窄的**护栏图**（0.6 × 半径，贴墙时按实际净空自适应，下限 0.4 × 半径）。
2. **起终点兜底不拆墙**：`clear_disc()` 只撤销膨胀，原图上就是致死/未知的格子绝不清。
3. **原点必须继承**：安全图沿用原图 `origin()`；派生图与原图原点不一致时**直接拒绝规划**。
4. **先造眼睛再改控制环**：`nav_trace` 逐帧打印位姿/指令/净空/状态（可导 CSV）先落地，
   之后才允许动控制算法。

Reason:
- 纯追踪会切角：路径贴着墙走就蹭上去（实测离墙最近 7 mm、4 帧压致死格）；
- 安全图原点写死 `(0,0)`，而真图是 `(-0.4, -0.4)`——整张障碍布局偏 0.4 m，40 条路径里 13 条穿墙；
- 起点离墙 0.12 m 而护栏半径 0.15 m 时，车一出生就站在「禁区」，任何动作都被判死；
  修法是让护栏跟着实际净空退，不是让车硬闯；
- 两次「改完只知道红绿、不知道为什么」的教训（弧线前投、DWB 采样）证明：没有观测手段就动控制环，
  等于瞎改——两条都回滚了。

Alternatives:
- 把恢复行为做成独立状态机（nav2 的 recoveries）：本期先把「退一步、重规划」塞进引擎，够用且可测；
  完整状态机留给 M5
- 用 `set_cost()` 清起终点周围：它的语义是层写入，会还原快照，整张图膨胀随之失效（实测 614 帧压致死格），
  因此新增 `force_cost()`

Rejected:
- 在测试里回避非零原点：「所有测试图 origin 都是 (0,0)」正是这个 bug 藏了一整晚的原因；
  现在必须有非零原点的回归用例
- 靠调小/调大车体半径来掩盖失败：实测 0.35 → 0.25 只把压墙从 619 帧降到 517 帧，
  **失败主因是控制器切角，不是半径**

结果：105 组随机任务 + 94 组贴墙起始全部到达，0 帧压在致死格；重规划次数 95 → 4。

---

## Decision

Date: 2026-11-10

Context: 参数（车体半径、限速、容差、重规划次数……）此前全部写死在结构体默认值里。
实车一上去必然要调，而每次调都要改代码、等 CI、再上车一次；`plan.md` 里「参数抽出两级」一直挂着。

Decision: **参数出代码，两级覆盖**——`config/shared.yaml`（本仓通用）→ `config/<robot>.yaml`
（车种 / 赛季覆盖，只写不一样的那几条）；解析器自己写（不引第三方 YAML 库），格式刻意保持扁平
（`key: value` + `#` 注释）。**未知键、坏数值、越界值一律报错，并指到「文件:行」。**

Reason:
- 调参是实车阶段最高频的动作，参数必须能改而不重编译；
- 「不引第三方库」是本仓纪律（CMakeLists 与 `.diesel-layer` 都写着只依赖标准库），
  而这里要的全部能力就是「一行一个键值」——引一个 YAML 库属于为了 5% 的功能扛 100% 的依赖；
- **静默忽略未知键是最贵的错误**：改了 `robot_radiu`，程序照跑，人却去找算法的错。
  所以宁可在启动时崩，也不要「看起来一切正常」；
- 校验放在读入时（半径为正、`creep_scale ∈ (0,1]`、`curvature_max > curvature_min`），
  而不是指望实车上「撞了才知道」。

Alternatives:
- 用环境变量：容器/CI 里方便，但一次只能一条、没有注释、没有单位说明，调参时没人读得懂；
- 引 `yaml-cpp`：功能全，但与「只依赖标准库」冲突，且真实需求只有扁平键值；
- 把参数塞进命令行：一长串 `--robot-radius 0.25 --max-linear 2.5 …`，命令没人记得住、也没法版本化。

Rejected:
- 未知键只打警告：警告在滚动日志里等于没有，最后一定是「改了没生效」；
- 默认值全部写进 YAML、代码里不留默认：本地跑测试时没有配置文件就起不来，
  且单测要拖着仓库路径——保留编译期默认值，文件只做覆盖。

配套：`config/shared.yaml` 里每个键都写了来历，**标「待实测」的就是还没在车上量过的借用值**
（车体半径 0.25、限速 2.5、加速度 6.0）。

---

## Decision

Date: 2026-11-10

Context: `nav_trace` 只会打数和导 CSV；「车这一趟到底怎么走的、在哪儿蹭的墙」要靠人脑在几百行里拼。
调参、review、PR 的效果展示都需要一张图。

Decision: 新增 `nav_plot`：读 `nav_trace` 的 CSV + 地图，输出 **PPM（P6）**，
轨迹按速度染色，起点绿、终点红。

Reason:
- **图是给眼睛的**：数字能说明「到没到」，图能说明「他怎么绕的、在哪儿慢下来」；
- **不引 PNG 编码库**：本仓只依赖标准库，而 PPM 是「几行头 + 裸 RGB」，任何脚本 / 看图工具都能转；
  为了省一次转换去引 zlib/libpng，属于本末倒置；
- 输出文件（`trace.ppm`）不入库：图是证据，不是资产——要进 PR 的图有 `docs/figures/` 的先例。

Alternatives:
- 把 CSV 丢给 matplotlib / gnuplot：调参的人手上要装 Python 环境，本仓 CI 也不装；
- 在 C++ 里手写 PNG（自带 zlib 压缩）：能省一次转换，但要自己实现 CRC 与 DEFLATE，风险大于收益。

Rejected:
- 让 `nav_trace` 自己顺便出图：诊断与出图混在一个工具里，改任一个都牵连另一个；
- 用 ASCII 艺术画在终端里：512 × 352 的场地图缩到 80 列之后，什么也看不清。

---

## Decision

Date: 2026-11-10

Context: 横穿全图那一趟（左上 (0.39, 7.16) → 右下 (11.64, 0.81)，12.92 m 直线）跑通了，
但**全程最小净空只有 0.11 m**，而车体半径是 0.25 m。根因是 2026-11-07 定的「护栏半径自适应」：
为了救「起点本来贴着墙」的场景，下限压到了 0.4 × 半径（0.10 m）。规划余量对了，刹车余量没有。

Decision: **护栏下限从 0.4 提到 0.6（× 车体半径，即 0.15 m，与上限重合）**，
并把上下限都提成参数（`engine.guard_ratio_max` / `engine.guard_floor_ratio`），不再写死。

Reason（同一张图、同一批任务实测）：
- 横穿全图：最小净空 **0.11 → 0.16 m**，仍然到达；代价是路程 17.42 → 17.75 m、用时 9.35 → 9.50 s；
- 随机 30 组起终点：两版都 **30/30** 到达，没有牺牲通过率；
- 贴墙起步（净空 0.121 m）：两版都能出发——11-07 那个「原地罚站」的坑没有被踩回来。
  也就是说，「护栏退让」在 0.15 m 这个量级上仍然够用，不必退到 0.10 m。

Alternatives:
- 保持 0.4，只把规划的 `robot_radius` 调大：规划余量原本就是对的，问题在刹车自检那一层，改了不解决；
- 把护栏做成固定 0.15 m、删掉自适应分支：看着更简单，但贴墙起步会退回 11-07 的原地罚站，
  而且把「将来更窄的车」的可能性堵死了。

Rejected:
- 靠调小 `robot_radius` 换取更贴墙的路线：那是拿安全换好看，方向反了；
- 只在文档里提醒「实车注意」：提醒不是护栏。

参数化之后，这条就成了**可回退的取舍**：真遇到 0.12 m 都过不去的窄口，把 `guard_floor_ratio` 调回 0.4 即可，
不必改代码。

---

## Decision

Date: 2026-11-10

Context: 横穿全图那条路线一直是「绕着两块高地走」，18.10 m。可 2027 场地**有两条隧道**，
在高地底下真的能穿过去；而 PGM 把高地画成实心黑块，按 0.25 m 半径一膨胀，
连柱子两侧各 0.25 m 的空地也糊成致死——路彻底断了。设计早就写了「用地图静态语义层替代
在线地形分析」，但语义层一直没人标，所以 `prefer_weight` 这套机制在实图上是空转的。

Decision: 加一层**区域表**（`config/rmul_2027.regions.txt` + `regions` 模块），两种类型：

1. `tunnel`：**允许覆盖原图上的致死格**——这是人的显式决定（「这里看着是墙，其实能过」）；
2. `preferred`：本来就能走，只是更想走（不许覆盖墙）；
3. **未知格永远不打开**：没有测绘数据的地方，不许靠区域表猜。

引擎在**膨胀之后**把区域刷成 `kCostPreferred`（安全层与护栏层都要刷），否则膨胀会把隧道口重新糊上。

Reason:
- 语义层的本质就是「人知道、图不知道」；把它做成可以覆盖致死格，才说得出「这里有隧道」；
- 但覆盖必须**显式**（`tunnel` 才允许），否则写错一行就会把车放进实心里，而且现场看不出来；
- 实测（同一任务、同一张图）：18.10 → **14.48 m**，9.5 → **7.1 s**，路线改为从右下那条隧道穿过。

Alternatives:
- 在 PGM 里把隧道涂白：等于篡改原始测绘数据，以后没人分得清「图上空」是实测还是人补的；
- 把隧道做成硬禁行、由上层分两段导航：把路线知识泄漏到上层，且隧道封了就没有替代方案。

Rejected:
- 只标柱子本身：**实测完全无效**——柱子两侧的膨胀带仍然把它们封死，路线一点不变；
  必须沿通道轴各放宽约 0.3 m，把两侧被糊住的空地一起标上（这条写进了 README 与区域表注释）。
- 让区域表也能打开未知格：未知是「没数据」，不是「没障碍」，猜错就是撞墙。

---

## Decision

Date: 2026-11-10（**更正：车体尺寸**）

Context: 此前所有规划余量都建立在「车体半径 0.25 m」这个**借用来的**默认值上（对齐开源配置）。
主人给出 2027 哨兵实测尺寸后，这个假设是错的。

Decision: **车体按 593 × 593 × 243 mm 计**：
- 内切半径（半宽）**296.5 mm**、外接半径 **419 mm**；
- `robot_radius` 默认取 **0.32 m**（半宽 + 约 23 mm 余量），`config/shared.yaml` 与
  `config/rmul_2027.yaml` 同步；
- **隧道标注要配套**：通道净宽约 0.82 m、穿墙厚约 0.44 m、净高 250 mm；车宽 593 mm →
  两侧各剩约 103 mm；车高 243 mm → **只剩 7 mm**。

Reason（十组任务重跑）：
- 0.25 → 88.69 m（10/10）；**0.32 → 89.37 m（10/10）**；0.35 → 108.05 m（10/10）；
  0.42（外接圆）→ **9/10**：外接圆直径 0.84 m 过不了 0.8 m 宽的隧道。
- 也就是说：**通路能力的分界在 0.4 m 半径附近**，而 0.32 既安全（≥ 半宽）又不牺牲隧道。

Alternatives:
- 用外接半径 0.42 m：转弯不蹭，但隧道直接过不去，等于放弃捷径；
- 保持 0.25 m：路线更好看，但**比车体半宽还小 4.6 cm**，实车必然蹭墙——那是拿安全换好看。

Rejected:
- 只在文档里写「以实测为准」而不改默认值：代码默认值才是实车真正用的那个；
- 让区域表的隧道按 0.42 m 也算可通行：等于宣称「车能穿墙」，是最坏的一类谎。

影响：此前按 0.25 m 口径记下的净空数字（0.11 / 0.166 m 等）**只作为历史对照**；
新增数字一律按 0.32 m 口径，或写明「半径按 0.25 的旧口径」。

---

## Decision

Date: 2026-11-10

Context: 实机验证的前置是「车上能跑」——`NavEngine` 目前是个库，没有节点、话题、参数，`diesel_robots`
装配根拿不到任何东西。但本仓的纪律是「核心算法只依赖标准库、能脱 ROS 单测」，不能为了上车把它变成 ROS 包。

Decision: **适配层独立成一个可选目标**（`ros/nav_node.cpp`）：
CMake 里 `find_package(rclcpp QUIET)`，**找不到就整块跳过**，纯 CMake 构建与 8 个测试不受影响。
节点接口取最小闭环：`map`（OccupancyGrid，`transient_local`）+ `odom` + `goal_pose` → `cmd_vel`；
参数（`params_file` / `robot_file` / `regions_file` / `control_rate`）直接复用已有的负载层。

Reason:
- **库保持纯净**：CI 的两套构建（纯 CMake、`colcon build`）都能过；没有 ROS 的同学仍能跑全部测试；
- 话题选 `odom` 而不是 TF：`diesel_localization` 还没接，先保证「地图+位姿+目标→速度」这条链路；
  接定位时只换这一处，不动引擎；
- 地图用 `transient_local`：车上节点可能比地图服务晚起，锁存能让它补上上一张图（否则要等下一次发布）。

Alternatives:
- 把整个仓改成 ament_cmake 包：核心库会被迫依赖 rclcpp，单测也跑不动了——与本仓的立身之本冲突；
- 直接上 nav2 插件（`nav2_core::Controller`）：绑定 Nav2 生态，与「不用 ROS 也能测」冲突，且调度权要交出去。

Rejected:
- 在节点里做 TF 树 / 坐标系变换：定位模块未定，现在写等于把别人的坑先踩一遍；
- 把参数解析写第二遍：`params` / `regions` 已经就位，重复实现只会分叉。

验证（2026-11-10，Ubuntu 22.04 + Humble）：`colcon build` 通过；集成冒烟（rclpy 发 4×3 m 带墙地图 +
固定位姿 + 目标）→ 节点规划出 6 个路径点、`cmd_vel` 达到 2.5 m/s 限速、20 Hz 共 120 帧，判定 **PASS**。

## 2026-12-07 规划边校验带朝向：把「方壳」这把尺子搬进 A*

Context: 仿真侧 350 组样例里负余量 17 个、14 个挤在左上走廊最窄处 (2.5, 7.4)。
离线复现找到根因：**规划用圆盘（`robot_radius` 0.32）、执行用方壳（`footprint_blocked`）**，
两把尺子对不上——规划敢走 45° 斜穿窄口（0.32），执行按 593 方壳判「第一步就撞」
（45° 角点在 0.2965×√2 = 0.419），于是重规划三次、`kRecoveryExhausted`。
实测：标准路线基线 7.71 m 里 **22/159 点负余量、最差 −0.068 m**，穿窄口那条 6.35 m 里
**16/130 点负余量**。这说明「规划对了不等于过得去」，而且是几何口径问题，不是参数问题。

Decision:
- `AstarParams` 新增 `footprint_half_width`（**0 = 关闭**，保留 A/B 对比能力）；
- A\* 每条边按「当前格 → 邻格」的方向做一次**旋转方壳校验**（`footprint_free`），
  口径与 `NavEngine::footprint_blocked` 逐行一致：AABB 内逐格判格心是否落在方壳里，含半格容差；
- **视线捷径化后逐段按该段方向复检**——长捷径的朝向可能和原折线不同，只判格心会把斜穿放过去；
- **起步放宽 0.15 m**：贴墙停车时起点一圈按方壳全是死的，头 6 格不判，够把车挪出来；
- `NavEngine::plan_once` 每次把 `Options::footprint_half_width` 灌进规划器，
  保证规划与执行永远同一把尺子。

Reason:
- 圆盘口径在「轴对齐能过、斜着过不去」的窄口上**必然**自相矛盾：它既不能表达 0.2965 的轴对齐余量，
  也不能表达 0.419 的斜向占用；
- 带朝向判是**唯一**能同时表达「窄口只许摆正进」和「开阔地随便斜走」的做法；
- 不改膨胀半径：把 `robot_radius` 提到 0.419 会让 0.82 m 走廊（0.419×2 = 0.838）直接判死——
  代码里 `Options::robot_radius` 的注释早就写了这一条，本次只是把结论落到代码。

验证（2026-12-07，`nav2_both` 地图 0.025 m/格，8 组随机起终点，593 方壳逐点校验）：

| | 基线（圆盘） | 新（方壳 + 起步放宽） |
|---|---|---|
| 规划成功 | 8/8 | 5/8 |
| 负余量点合计 | **116** | **4** |
| 最差余量 | −0.369 m | −0.069 m（集中在同一组） |
| 路线长度 | 3.84–11.14 m | 4.53–12.52 m（不再抄墙角，故变长） |

另 3 组是**主动拒绝**：2 组终点本身放不下 593 方壳（离墙 0.05 / 0.09 m）、1 组起点离墙 0.075 m。
也就是说：不再是「算得出来但过不去」，而是「过不去就不给线」。

未做（下一步，按优先级）：
- 终点放不下时返回 `kGoalInLethal` 并给出「就近退让 N cm」（对应 plan.md 的终点可行性检查）；
- `build_safe_map` 里的 `clear_disc` 会把墙挖洞——那 4 个负余量点就出在这里，
  应改成「只清非真墙格」，否则起步/终点附近的清盘会把墙判成自由。
## 2026-12-08 · 哨兵是全向轮（推翻 11-28 的差速结论）

**结论**：2027 哨兵的实车底盘是**四个全向轮**，主人当天当面确认。`config/rmul_2027.yaml` 里
`pursuit.differential_drive` 从 `true` 改回 `false`，`pursuit.rotate_to_heading` 一并关掉
（原地转向是差速车专用，全向车多转一次反而会把方壳转宽）。

**为什么之前判错**：2026-11-28 用仿真做实验，看到控制器发出的 `linear.y` 被整段丢弃、
车贴着北墙卡死，于是反推"哨兵是差速"。真相是**仿真里的车按差速搭的**——仿真缺一个自由度，
就"证明"了一个不存在的事实。教训：**仿真模型的运动学必须照着实车实物搭**，否则所有依赖
侧向自由度的结论都会偏悲观。

**代价**：同一批 105 组随机任务，差速口径只到 2 组，全向口径到 73 组。这不是调参差距，是自由度。

## 2026-12-08 · 方壳余量 3 cm（不是 0，也不是 4）

**结论**：`engine.footprint_margin = 0.03`。方壳判定与规划都按 `半宽 0.2965 + 0.03` 当车。

**为什么需要**：方壳校验只判"不重叠"，路径于是贴着墙皮走；控制器还有 1~2 cm 的跟踪误差，
过凸角时方壳的角（对角 0.419 m）就压上去。300 组随机任务的压墙帧：0 → 898，3 cm → 275。

**为什么不是 4 cm**：4 cm 能把压墙帧压到 170，但 0.74 m 的隧道每侧只剩 3.35 cm，
而定位误差还没测过；同时到达率 78.0% → 75.0%。取 3 cm 留 1 cm 给定位。

## 2026-12-10 · 窄区接线：GateAlign 接进 NavEngine

**Context**：PR #5 把两段式对准做出来了，但 `GateAlignController` 只被离线压测用
（`grep GateAlign src/nav_engine.cpp` 为空）——实跑窄区仍是普通 A\* + 纯追踪。
数据：300 组随机任务到达 **78.0% / 275 帧压墙**；1000 组到达 76.7%，72 个失败全是 `err=5`，
都在「必须穿柱子」的任务上。**规划能过、执行过不去。**

**Decision**：

- `NavEngine` 增窄区接管：路径横穿 `force_open` 区域时，在洞口前 `gate_approach_dist`（0.65 m）
  的对准线接管，`GateAlignController` 先摆正、再沿轴直进；整车过出口 `gate_exit_dist`（1.0 m）
  后交回普通控制。
- 接管期间**跳过偏离/停滞判定**（对准时本来就不推进离目标），`gate_timeout_s`（8 s）超时兜底；
  过出口后重置控制器与停滞基准，避免拿接管前的进度续算。
- 几何从区域表推：entry/exit = 区域 x 边界、`axis_y` = 区域 y 中心，不写死单条隧道；
  只支持**沿 x** 的通道（2027 两条都是）。
- `GateAlignParams::axis_yaw` 支持任意轴线朝向；反向穿洞**不强制转 180°**——方壳是正方形，
  朝 0 与朝 π 占用相同，取离当前航向最近的那个，少一次窄道里的原地转身。
- 新参数：`engine.gate_align` / `gate_trigger_dist` / `gate_approach_dist` / `gate_exit_dist` /
  `gate_timeout_s` / `gate_max_lateral`。`shared.yaml` 默认关，`rmul_2027.yaml` 打开。
- 预演分两套：普通跟线仍只按前向（算上 `vy` 后 300 组到达 68.7%、压墙 8，车被提前停死，
  不是更安全）；窄区接管改用**三轴预演**（vx+vy+omega），见下面的诊断。
- A\* 方壳校验改用**当前航向**（`AstarParams::footprint_yaw`，`NavEngine` 每次规划前灌 `pose.yaw`）：
  全向控制器平时不转车头，按边方向判会给出「斜着摆才过得去」的线，执行时按原 yaw 走就卡在凸角。
- **两段式方壳余量**：先按 `footprint_margin_strict`（5 cm）规划，找不到路退回 3 cm；
  执行/预演按规划用的那一档。若 5 cm 档连续 1 s 没向目标推进（柱角来回蹭），
  自动退回 3 cm 再走——699 这种「贴角切内圈」的不会触发，西侧来回蹭的会触发。

**验证**（种子 2027、同一份代码、同一张图、1000 组；`ctest` 9/9）：

| 配置 | 到达 | 压墙任务 / 帧 | 真过洞 | 接管任务 |
|---|---|---|---|---|
| `gate_align: false` | **808（80.8%）** | 142 / **147** | 45 | 0 |
| `gate_align: true` | **1000（100.0%）** | 149 / **154** | 237 | 237 |

净增 **192 个到达、0 个丢失**；压墙帧 147 → 154（+7，基本持平），压墙任务 +7。
新增用例：`nav_engine_test` 的「接近隧道接管 + 仍到达」、`gate_align_test` 的两条反向穿洞。

**下午的诊断与修法**：给压测加 per-task 诊断列（是否检测到洞、接管启动/超时次数、终点）后，
149 个失败里 **127 个是「接管反复超时」**——每个任务启动 25 次、超时 24 次，车停在洞口前
0.88 m、净空 0.05 m。根因：接管需要先横移 0.26 m 对轴线，而预演只算前向，把横向修正
一票否决（`vy` 被 `factor = 0` 归零）→ 死锁。修三处：

1. 接管用三轴预演（`arc_free_factor_full`）；
2. 被挡时先试「只横移」、再试「只转向」，都行才前进；
3. 超时一次就放弃该任务（不再反复重触发）。

修后**接管超时 0**，但还剩 22 个失败全在 (2.0, 2.9)：路径点 (2.263,2.713) 只有在车转成 -43°
时才不碰柱角，而控制器 yaw 恒 0——**规划与执行的方壳朝向对不上**。改成按当前航向后，
22 个里 21 个直接到达；最后 1 个（task 699，非隧道任务）仍卡在同一个角。

**柱角的最后一层**：253 个撞墙任务、413 帧，首次撞墙全部 `yaw = 0`、净空 0，集中在四个凸角
（(4.75,2.70) 153 帧、(7.24,5.26) 122、(9.77,5.29) 84、(2.20,2.71) 54）。根因不是碰撞判据错，
而是**路径只留 2–3 cm、纯追踪在弯道的跟踪误差 4–12 cm**。两条路都试过：

1. 单用 5 cm 余量：压墙帧 413 → 150，但柱角把车冻住，24 个任务失败（到达 97.6%）；
2. 5 cm 优先、规划失败退回 3 cm，执行卡 1 s 自动退回 3 cm：**到达 100%、压墙 154 帧**。

诊断图：`work/rm/docs/figures/nav-gate-heat-stuck-2026-12-10.png`（红=压墙热力，蓝=需过洞但未到达的终点）。
接管前 上/下隧道 1.5 m 内卡住 **108 / 98**，接管后 **0 / 0**；压墙热点降到
49 / 65 / 20 / 10 帧（四个凸角）。

**两次调参留痕**：

1. `gate_exit_dist` 0.6 → 1.0。0.6 时（300 组探索）4 个任务在出口侧墙角卡满 8 s、压墙 1074 帧；
   1.0 后 321 帧。刚过线就交回，车立刻转弯，方壳角扫到出口角；多走 0.4 m 才有转弯空间。
2. 反向穿洞**不再强制朝 π**：方壳正方形，朝 0 与朝 π 占用相同，取离当前航向最近的那个。
   强制 π 时（1000 组）到达 851 但压墙 1036（一个任务在洞口转 180° 磨了 8 s）；
   取最近朝向后 846 / **784**（修预演前；修预演后 973 / 818；改方壳航向后 999 / 413；
两段式余量后 1000 / 154）。

**未做**：准入闸的出口占用判据（要等 L3 动态障碍）；沿 y 的通道；多洞预选；实车验证。

## 2026-12-10 · 输出端硬安全阀：蹭墙 154 帧 → 0

**Context**：窄区接线后 1000 组已经 100% 到达，但仍有 149 个任务各蹭墙 1 帧（合计 154 帧，
20 ms、2–3 cm），热点集中在四个凸角。压测口径是"593 方壳的周长（1 cm 采样）落进致死格"，
所以这 154 帧是**真接触**，不是计数噪声。

**根因（不是碰撞判据错，是采样间隔错）**：`arc_free_factor` 每 `collision_step_s`（0.1 s）采一次样，
1.5 m/s 下两点相隔 **15 cm**；而蹭墙窗口只有 **2–3 cm**（车过凸角时，净空在两次采样**之间**凹到 0）。
采样点全落在自由侧，于是"预演说没事、执行照样蹭"——`footprint_blocked` 本身没问题，
问题在它被喂了间距过大的位姿序列。

**Decision**：在 `NavEngine::step()` 的**每一个出口**（普通跟线、窄区接管、摆正、脱困）之后加
`safety_clamp`：

- 按**本周期 dt** 用 **1 cm** 空间步长扫掠方壳（不是 0.6 s 的前瞻），会蹭就按"能安全走的比例"削速度；
- 半宽用 `footprint_half_width + safety_margin`（3 cm = 半个致死格 2.5 + 1 cm 采样），
  与规划余量同源——余量 0 时只判"格心进方壳"，挡不住压测口径的蹭墙（实测 53 → 61 帧，等于没修）；
- **不原地罚站**：余量按"当前位姿能保持的那一档"退让（`footprint_blocked(map, pose, m)` 逐档降到 0），
  已经贴进 3 cm 时只剩"别再靠近"这一条，沿墙平动照走；
- 削到 0 时**拆分量**：先试 `(vx, 0, ω)`、`(0, vy, ω)`、再试减半——沿墙那个分量本来就能走，
  只砍会压墙的那个。直接置零会让车停在角上等停滞重规划，反复冻结
  （单测 `gap: reaches through the gap` 就是这么挂的，第一版 8 方向探测还会左右横跳）。
- 新参数：`engine.safety_filter`（默认开）、`engine.safety_margin`（0.03），可关掉做 A/B。

**验证**（同一份代码/地图、1000 组、`gate_align: true`、`ctest` 9/9；两个种子各跑一遍）：

| 种子 | `safety_filter` | 到达 | 压墙任务 / 帧 | 方壳最小净空 | 平均耗时 | 重规划 | 接管超时 |
|---|---|---|---|---|---|---|---|
| 2027 | false | 1000（100%） | 149 / **154** | 0.000 m | 4.729 s | 17 | 0 |
| 2027 | true | 1000（100%） | **0 / 0** | **0.025 m** | 4.744 s | 17 | 0 |
| 2028 | false | 1000（100%） | 168 / **173** | 0.000 m | 4.603 s | 22 | 0 |
| 2028 | true | 1000（100%） | **0 / 0** | **0.025 m** | 4.616 s | 22 | 0 |

代价：**+0.3% 平均耗时**（种子 2027 +15 ms/任务，2028 +13 ms）；安全阀削过 695 / 743 帧，
**没有一帧削到零速**；重规划次数、接管超时都不变，过洞 237/237 与 203/203 不变。
单测加强了：`gap` 用例现在按 593 mm 方壳逐帧判重叠（原来只看车心格子）。

**仿真验证（2026-12-10 晚，Gazebo + 定位 + 本仓 `nav_node`）**：4 次任务全部到达
（含一次穿隧道 `(4.71,7.42) → (2.60,7.45)`，7.5 s、10 点直穿），方壳最小净空 **0.050 m**、
接触帧 **0**。**这层在仿真里既没被证伪也没被证实**——那几条路压根没走到 3 cm 以内
（2.5 cm 的图上恰好 2 格），所以「不擦墙」的证据仍然只有离线 1000 组 A/B；
仿真证明的是**整栈能跑、加这层不掉链子**。

> **口径更正（2026-12-10 19:15）**：上面那几个仿真净空数字**不能当厘米级结论**。
> 实测定位估计与 Gazebo 真值差 **7.5–8.9 cm**（稳定偏置，静止抖动仅 0.6 cm；
> 复位本身是准的、真值差 < 1 mm）。隧道每侧只有 7.35 cm 余量，**定位误差比余量还大**，
> 仿真里的「净空 0.05 m / 0 帧接触」和误差同量级。仿真的用途从此限定为
> 「整栈连不连、到不到」；厘米级净空只认离线压测。详见 `work/rm/docs/仿真与验收.md` §2。
>
> **偏置的成因（同日 20:20 收口，三点 × 两朝向 × 3 次重复）**：
>
> | 点 | `yaw=0` | 同朝向离散 | `yaw=180°` | 同朝向离散 | 两朝向差 |
> |---|---|---|---|---|---|
> | `(11.0,1.5)` 边角 | 0.8/4.9/10.5 cm | 5.7 cm | 24/43/36 cm | 11.1 cm | 32.2 cm |
> | `(6.5,3.0)` 中场 | 5.7/8.4/8.7 cm | 2.5 cm | 3.8/3.4/4.3 cm | 2.9 cm | 9.0 cm |
> | `(6.5,6.0)` 中场 | 0.2/2.7/0.3 cm | 1.9 cm | 7.4/2.9/13.0 cm | 5.9 cm | 7.7 cm |
>
> 三点上「两朝向差」都大于同朝向离散 ⇒ **朝向效应是真的**；**静态重复性 2–11 cm 随位置变**；
> 43 cm 是边角个例，但最轻的点也有 7.7 cm 朝向差，**已经超过隧道每侧的 7.35 cm 余量**。
> 另有实测：车静止不动 25 s，误差在 2.5–14.8 cm 之间游走（不是收敛过程）；单次采样不可信。
>
> 结论：**仿真既判不了「过不过得去」，也判不了「擦没擦墙」**；厘米级只认离线压测。
>
> 另：扫描中把车摆进高地会让 `localization_node` **段错误退出**（exit -11，
> `pcl::GICP: Number or points in cloud (19) is less than k_correspondences_ (20)`），
> 之后整场静默失去定位。上游 bug，见 `work/rm/docs/仿真与验收.md` §2。

**仿真顺手暴露的另一个坑（不属于本决策，另开 issue）**：两段式余量的兜底条件是「**规划失败**」，
不是「**绕太远**」。同一段穿洞任务起点差 2 cm，5 cm 档就从「10 点直穿」变成「85 点绕全场」，
绕行途中沿墙磨 14 s、`err=5`。修法：两档都规划、按路径长度选。

**未做 / 坑**：

- 这层只管"本周期不压上"，不是不变量证明：位姿跳变（重定位跳、被推）仍会把车送进墙里；
  真不变量要在驱动层做（电流/力矩/接触检测），不在本仓。
- 余量 3 cm 是按 5 cm 栅格推的；换 2.5 cm 栅格后应重算（半个格 + 1 cm）。
- 实车还有定位误差与轮子打滑，安全阀用的是"相信自己位姿"，实车要留比 3 cm 更多的余量。

## 2026-12-10 晚 · 两段式余量改成「按路径长度选」（防御性，**未证实**）

**Context**：仿真的某一次穿洞任务里，`footprint_margin_strict`（5 cm）找到了一条 85 点的绕行路线，
车沿墙磨 14 s 后 `err=5`；同一段路换个起点就是 10 点直穿。第一反应是「兜底条件写错了」——
原实现只在**宽档规划失败**时退回窄档，宽档"绕得出去"就永不退让。

**Decision**：`plan_once` 两档都算（宽档先算）；宽档比直线还长 `1.5×` 且超过 `margin_prefer_gain`
（0.5 m）时才算一次窄档，窄档再短 0.5 m 以上就选窄档并把 `active_footprint_margin_` 切过去。
门槛的存在理由：A\* 带方壳边校验在这张图上单次 0.3–0.8 s，无条件算两遍会把 1000 组压测的
墙钟从 0.45 s/任务拉到 0.67 s/任务（实测），而绝大多数任务根本用不上第二次规划。
新参数 `engine.margin_prefer_gain`；新诊断 `NavEngine::margin_downgrade_count()`。

**验证与自我否定**（种子 2027/2028 各 1000 组、`ctest` 9/9）：

| 指标 | 改前 | 改后 |
|---|---|---|
| 到达 | 1000 / 1000 | **1000 / 1000** |
| 压墙帧 | 0 | **0** |
| 平均耗时（仿真秒） | 4.744 / 4.616 | 4.74 / 4.61 |
| 墙钟（300 组×2，无仿真负载） | 0.45 s/任务 | 0.453 s/任务 |
| 降档次数 | — | **1 / 2000 任务** |

**结论：这个「悬崖」没复现，改动不解释那次失败。**

1. 洞口前 9×9 个位姿（x 4.40–4.80、y 7.25–7.65，步长 5 cm）离线跑两档：**81/81 都在
   「宽档不超过直线 + 0.5 m」**，一次都没绕远；
2. 那次 85 点绕行的真正原因最可能是**复位没对准**：请求 `(4.69, 7.41)`，定位报 `(4.74, 7.32)`
   —— 9 cm 偏差让车壳从第 0 帧就压在隧道南侧墙带里，净空恒为 0，怎么规划都救不回来；
3. 从干净起点 `(5.40, 7.45)` 跑，新旧两版都是 4 个路径点、都到达（净空 0.075 vs 0.025 m）。

**所以留着的理由是「兜底条件写对了 + 代价为零」，不是「修好了某个 bug」。**
真要修的是仿真复位流程：`sim_reset.py` 之后必须核对实际位姿，差 > 5 cm 就重做。

## 2026-12-15 · 删掉「护栏图」：每步都建、但没有任何人读

**Context**：自查（review 之后）发现 `guard_` 只在 `build_guard_map()` 里写、全仓没有任何地方读它——
方壳碰撞预演在 2026-12-07 就改用 `safe_` 了（区域表只作用在派生图上，原始图里隧道还是黑墙），
护栏层从此成了死代码。它每步（20 Hz）都要拷一遍静态层 + 跑一遍距离变换 + 再刷区域。

**Decision**：删掉 `NavEngine::guard_`、`build_guard_map()`、每步那次调用，以及
`Options::guard_ratio_max` / `guard_floor_ratio` 两个参数（`params.cpp` 与 `config/shared.yaml` 同步删）。
`engine.safety_filter` / `safety_margin` / 方壳预演都不动。

**验证**（60 组随机任务，种子 2027）：删前 CSV md5 `146d4f03e63fcb0502b924ca523ce383`，
删后同 md5（逐任务一致）；墙钟 **30.95 s → 14.3–15.9 s**（约一半）。`ctest` 10/10；ASan+UBSan 也过。

**为什么不是「重新接回护栏层」**：当前方壳预演 + 安全阀（3 cm 余量、逐 1 cm 采样）已经 0 帧压墙；
护栏层的设计意图（更窄的刹车余量）已由 `safety_margin` 与 `safety_clamp` 的「按当前净空退让」覆盖。
真要更保守的刹车余量，改 `safety_margin` 即可，不需要再多一张图。

## 2026-12-15 晚 · review 第 5 轮：控制周期下限、区域失效标志、动态层交叉写

**Context**：`hxsdds` 对 `e25cad7` 的续测又提了 2×P0 + 1×P1 + 1×P2。

1. **P0 控制周期**：节点接受 `control_rate=1.0`（周期 1 s），`on_timer` 却把 `dt` 限在 0.50 s——
   安全阀只检查了前 0.50 s 的运动，1 Hz 时 0.876 s 压上侧墙（22 帧接触）。
2. **P0 区域撤销**：`set_preferred_regions({})` 后，`content_version()==0` 的地图视图沿用旧放行图
   （7 帧重叠，接管期间撤销 24 帧）；`safe_version_=0` 的哨兵和合法版本 0 撞上了。
3. **P1 动态层交叉写**：`force_cost()` 填的图盖章后插一次 `set_cost()` / `inflate()` / `fill_polygon()`，
   旧动态格清不掉（层写入开头的 `restore_base()` 是空操作，障碍被 `save_base()` 烤进基线）。
4. **P2**：删掉的 `engine.guard_ratio_max` / `guard_floor_ratio` 要写进升级说明（旧配置会因未知键退出）。

**Decision**：

- 控制周期下限 **2 Hz**（`kSafetyCheckHorizonS = 0.50 s`、`kMinControlRateHz = 1/0.50`，定义在 `params.hpp`；
  `validate_control_rate()` 校验，`nav_node` 启动时直接拒绝 < 2 Hz）；`on_timer` 的 dt 上限改用同一个常量，
  实测周期超过窗口时 `WARN_THROTTLE` 告警（那一拍多出来的时间没人检查）。
- `NavEngine::safe_invalid_` 独立于 `safe_version_`（`content_version()==0` 是合法值）；
  `set_preferred_regions()` 置位 + 作废进行中的 `gate_active_`（`controller_.reset()`）。
- `Costmap::drop_dynamic_layer()`：层写入开头先摘掉动态障碍（用 `obstacle_free_costs_`）再 `restore_base()`。
- README / shared.yaml / nav_node 注释写明升级注意与控制周期下限。

**验证**：`ctest` 10/10（新增 5 条用例：控制周期边界、动态层交叉写、零版本视图撤销、接管中撤销）；
ASan+UBSan 10/10；行为回归：60 组随机任务 CSV md5 与上一版一致（`146d4f03…`）；
1 Hz / 20 Hz 对照由 `test_control_rate_bounds` 覆盖（1 Hz 被拒、20 Hz 接受）。
旧行为复现（临时回退修复）：动态层 3 个 FAIL、零版本撤销 1 个 FAIL，说明用例确实咬住了 bug。

## 2026-12-18 · 自查收尾：地图热更新 O(N²)、隧道开洞盖动态障碍、cmd_vel 看门狗

**Context**：12-18 自查发现三个 P0 级问题（用户口径：nav 仓自己负责，发现就修、不用发 PR 评论）：
1. `Costmap::set_cost()` 每格都 restore_base+save_base 复制整图 → `nav_node::on_map` 逐格写 512×352 图 O(N²)，实测 **0.918 s**（= 对方观测的发布间隔 0.81–0.90 s）；
2. 隧道区域 `force_open` 会把预先写在洞内的动态障碍一并抹掉（review P0 后半，17 帧重叠）；
3. 同步规划 0.3–0.95 s 会堵住 20 Hz 定时器，上一帧 cmd_vel 超出安全阀按 dt 检查的窗口。

**Decision**：

- `Costmap::set_layer(values)` 整层批量写入（只做一次快照）；`nav_node::on_map` 改用它；重测 `init+set_layer` **0.0001 s**。
- `Costmap::dynamic_cell()` + `dynamic_mask_`：`stamp_obstacles` 时记录被动态障碍盖住的格子；`apply_preferred_regions` 跳过这些格子（隧道只开静态墙）。不能用「当前值 vs 底图」推：动态障碍常压在静态致死格上，差值为 0。
- `stamp_obstacles(obstacles, now)` 增加可选 `now`（ROS 时钟域）；默认 0 走系统时钟（离线/单测）。节点传 `now().nanoseconds()`（随 PR #4 重接）。
- `nav_node`：两个互斥回调组 + `MultiThreadedExecutor(2)`；10 ms 看门狗，每次发布记 deadline = now + dt + 10 ms（抖动余量），超时未刷新发零速；第一拍 dt 改用 `period_s_=1/rate`。

**验证**：`ctest` 10/10（新增 set_layer / dynamic_cell×2 / 隧道动态障碍 / 时钟 now 五组用例）；ASan+UBSan 10/10；`colcon build` 通过；
随机压测 1000×2 与上一版**逐字节一致**（md5 相同）；WSL 里 rclpy↔rclcpp 发现不通（旧版节点同样收不到，环境问题），没跑成 smoke。

## 2026-12-18 · 再核查：`content_version()==0` 每步重建；control_rate 范围；看门狗文档

**Context**：用户要求「再核查 nav 仓」；自己负责的仓、发现问题就修、不发 PR 评论。

**发现并修**：

- **P0：`content_version() == 0` 的视图永远用旧安全图**。`step()` 是 `safe_version_ != map_version` 才重建，而接口约定 0 = "没有版本信息"（`costmap_view.hpp`：调用方按"可能变了"处理）。0 == 0 → 安全图停在第一版；视图内容原地改了（加墙）车照样开过去。现在 `map_version == 0` 一律重建。用例 `test_zero_version_view_sees_inplace_update`：0 版本视图 + 原地加墙 → 车必须被挡住（把修复拿掉该用例失败，已验）。
- **P1：`control_rate` 只钉了下界**：`on_timer` 的 dt 下限是 0.01 s（100 Hz），再快量到的时间会失真（控制器加速度限幅按 `max_accel*dt` 算，会放大）。新增 `kMaxControlRateHz = 100`，`validate_control_rate` 拒绝 >100，README 写清 2–100 Hz。
- **P2**：`engine.safety_margin` 没校验，负数会把车壳判小（安全阀看不见墙）→ `validate_params` 拒绝负数，加用例。
- README 补看门狗说明（主循环被规划堵住时，独立线程看门狗最迟 `dt + 10 ms` 归零 `cmd_vel`）。

**验证**：`ctest` 10/10（新增 2 个用例）、ASan+UBSan 10/10、`colcon build` 通过、clang-format 23.1.5 干净、1000×2 随机压测与上一版逐字节一致。

## 2026-12-18 · 再核查（第二轮）：独立审计的 5 项 + 输入兜底

**Context**：用户「再核查一次」；自己负责的仓、发现问题就修、不发 PR 评论。另起了一个只读审计（subagent）交叉看。

**已修**：

- **P0 · 位姿失联**：`/odom` 断流后 `on_odom` 不再更新，`on_timer` 仍拿冻结位姿闭环（速率限幅会推到满速）→ 现在 >250 ms 没有新 odom 就零速、不 step（PR #4 `PoseGuard` 同口径；完整守卫仍归 PR #4）。odom 恢复后自动继续。
- **P1 · 目标早于位姿到达被静默吞掉**：`on_goal`/`on_map` 都因缺位姿跳过规划，`on_odom` 从不补 → 引擎停 kIdle 永远不动；第一帧位姿到达时补一次 `replan()`。
- **P1 · 看门狗最坏存活窗口是 `dt + 20 ms`**（deadline 之后还要等一个 10 ms 轮询），README/注释原来写 `dt + 10 ms`：新增 `Options::safety_window_extra_s`，节点传 `kCommandSlackS + kWatchdogPollS = 0.02`，安全阀按 `dt + 0.02` 扫；检查窗口与存活窗口对齐（库/压测默认 0，行为不变）。
- **P1 · `astar.max_expansions` 是死配置**：`plan_once` 用默认 `PlanningOptions`（120000），配置的 200000 从没传下去 → `options.max_expansions = planner_params_.max_expansions`。
- **P1 · 隧道内脱困探测用原始 map**：force_open 的洞在原始图里仍是墙 → 8 方向全死、卡死；改 `segment_clear(safe_, …)`。
- 输入兜底：`/map` 内容与上一张完全相同时跳过（不重建、不重规划，免得上游周期重发把控制线程每帧堵 0.3–0.95 s）；`on_map` 校验 `data.size() == 宽×高`；`Costmap::init` 拒绝非有限分辨率/原点。

**验证**：`ctest` 10/10（新增 `astar.max_expansions` 接线用例、init 非有限几何用例；`max_expansions` 用例拿掉修复会失败，已验）、ASan+UBSan 10/10、`colcon build`、clang-format 23.1.5、1000×2 压测 md5 与上一版一致（预算/脱困改动在这批种子上未触发）。

**未修（记录）**：到点 `reached()` 仍是直接零速（绕过 `max_accel` 限幅；舒适性 P1，改动会动到达判定与全量基线）；`stanley` 路径不读 `clearance_`/`lookahead_scale_`（默认关闭）；换图时的重规划仍同步在控制线程（看门狗兜底）。

## 2026-12-18 · 再查（第三轮）：到点收速守住 `max_accel`（引擎级）

**Context**：用户「再查」。上一轮独立审计留下的 P1「`reached()` 直接清零绕过 `max_accel`」这轮修了；其余未修项依旧记录。

- `NavEngine::step` 拆成两步：`step()` 外层记录 `last_out_`（这一拍真正发出去的指令），`step_impl()` 是原体（`reset` / `set_goal` / `set_external_path` 都清 `last_out_`）。
- 到点判定从「`reached(pose)` 就 `*out = 0`」改成：上一拍线速度 ≤ `max_accel*dt` 才报到达；否则按 `max_accel*dt` 把上一拍指令收一档（方向不变、omega=0，过安全阀），下一拍再判。默认配置到点前 0.375 m/s：原来 0.375→0 单帧（7.5 m/s² > 6），现在 0.375→0.075→0。
- 用例 `test_reached_respects_accel_limit`：空地直行到点，每一步 |Δv| ≤ `max_accel*dt`；拿掉修复该用例失败（已验）。目标放 2.4 m（不是 3.4 m）是为了让 0.6 s 弧预演不撞地图边——那种削速度是安全阀的正确行为，不是限幅问题。
- 压测：1000×2 仍 **1000/1000 到达、0 撞墙帧、0 蹭墙帧**；CSV 因多 1–2 步到达而变（任务 0：142→143 步、7.10→7.15 s）。ASan fuzz 跑 29 任务无 sanitizer 报错（ASan 太慢提前停；ASan ctest 10/10）。

## 2026-12-18 · 对照 Nav2 再核查：弧预演必须按实际指令矢量推（斜穿柱角死锁）

**Context**：用户「参考开源重新核查」。对照 Nav2 的几处口径（velocity_smoother / RPP collision detection / PoseProgressChecker / twist_mux timeout），并把随机压测换到 4 个没跑过的种子（1–4，各 1000 任务）——原来 2027/2028 两个种子没覆盖到的 2 个失败露出来了（seed1 task173、seed3 task337，均 `err=5` 重规划耗尽），都在 (1.94, 2.70)/(1.96, 2.72) 同一个柱角附近。

**根因**：`arc_free_factor` 是「只按前向 vx」推的弧预演（2026-12-10 的权宜）。全向车斜着走时它去看 +x 方向：柱角 (2.2, 2.7) 一挡 → factor 0.17 → 车被按住慢慢挪 → 每 2 s 停滞重规划 → 3 次耗尽。实际指令方向（斜向）是通的（离线验：沿指令方向 1.6 m 全自由，+x 方向 0.26 m 就撞）。Nav2 RPP 的碰撞预演按当前速度矢量推进，没有「只看前向」的假设。

**Decision**：`arc_free_factor` 改成三轴（vx/vy/omega）推演（原 `arc_free_factor_full`，窄区接管本来就在用），删掉前向版；采样（`collision_step_s=0.1`、`collision_horizon_s=0.6`）不变。

**验证**：6 个种子 × 1000（1,2,3,4,2027,2028）**全部 1000/1000 到达、0 撞墙帧、0 蹭墙帧**，min_clear 0.025 与之前一致；两个失败任务回放 73 步到达、0 重规划。`wall_corner_test` 加固化回放「斜穿柱角」（旧口径下它真卡死，新口径 73 步/0 重规划）。ctest 10/10、ASan+UBSan 10/10、colcon、clang-format、Python 全过。

**对照 Nav2 记录（未改）**：
- `velocity_smoother` 默认 `max_accel=[2.5, 0, 3.2]`——**角速度也按 3.2 rad/s² 限幅**；我们控制器只限线速度（全向车 omega 恒 0，角速度只出现在窄区接管/差速/stanley；接管那一拍 omega 有阶跃）。P1，动它要重测接管时序。
- `PoseProgressChecker` 是「位姿移动 ≥0.5 m / 10 s」；我们是「离目标比历史最近再近 0.05 m / 2 s」——对绕路/掉头更敏感（这次失败任务里正是每 2 s 触发一次）。P2，改会动行为基线。
- 对齐的：`twist_mux` 的 0.5 s timeout ↔ 我们的看门狗（dt+20 ms）；碰撞检查 ↔ 弧预演 + `safety_clamp`；我们 `unknown` 比 Nav2 默认更保守（挡）。

## 2026-12-19 · 响应 2026-12-18 review P1：odom 断流归零挪进独立看门狗

**Context**：hxsdds 12-18 20:04 复测 `0d805a1`：Release CTest 10/10；**P1「里程计断流保护仍受控制周期限制」**——停 odom 到首条零速：20 Hz 260–280 ms、2 Hz 548–581 ms；断流判断还在 `on_timer()` 里，建议并入独立看门狗并加 2 Hz / 20 Hz 断流与恢复的回归测试。

**Decision**：把「指令失效」的两条规则抽成与 ROS/线程无关的 `CommandGuard`（`include/diesel/nav/command_guard.hpp`）：① 指令刷新 deadline（`now + dt + slack`，不变）；② odom 断流 > 250 ms → `poll()` 立刻返回 `kPoseTimeout`。`nav_node` 接法：`on_odom`→`guard.on_odom`、`publish_cmd`→`guard.on_publish`、看门狗（10 ms 线程）→`guard.poll()`（位姿超时优先，其次 deadline）；`on_timer` 仍读 `pose_stale` 不让主循环拿旧位姿算。最近 odom 时刻现在被看门狗线程读，所以 `on_odom` / `on_timer` / `publish_cmd` / `on_watchdog` 统一走 `cmd_mutex_`（原来是主线程独占字段，改成 guarded 状态）。

**验证**：新增 `command_guard_test`（进 ctest，11 个测试）：20 Hz 与 2 Hz 断流都在 250 ms 后的第一个 10 ms 轮询点归零（**260 ms**；旧 2 Hz 要等下一拍 1000 ms），恢复后不再误触发；主循环被堵的 deadline 路径仍为 deadline + 一个轮询周期（70 ms）。Release ctest 11/11、ASan+UBSan 11/11、`colcon build`、clang-format、Python 7 项全过。

## 2026-12-19 · 接口对齐回复后的文档同步（旧视觉 `WorldSnapshot` → 定位 `DynamicObstacleArray`）

**Context**：hxsdds 在 `diesel_interfaces#20` 的回复（2026-12-18 13:42 CST，`7831519348`）确认了话题/坐标系、`age_sec`、动态障碍契约、取消终态，并指出两点：① 导航历史设计文档里仍有视觉 `WorldSnapshot` 的规划描述；② 问导航要不要给 `LocalizationState` 加 `pose_stamp` 字段来判「位姿量测是否超过 250 ms」。

**Decision**：
- `docs/nav_architecture.md`：动态障碍来源改成**定位**的 `DynamicObstacleArray`（`localization/dynamic_obstacles`）；头部加 2026-12-19 状态更新（M5/M6/ROS 适配层已落地，旧名称仅留作历史）；`decision.md` 2026-10-27 那条补注引用本条。
- `pose_stamp`：**当前不需要**。导航的 250 ms 位姿新鲜度按 **odom 的 `header.stamp`** 判（PR #4 `PoseGuard::on_odom`）；`LocalizationState` 只取 `pose_valid` / `state` / `confidence`，它的 `header.stamp`（50 Hz 快照发布时间）只用于 500 ms 健康消息时效——两者不需要量测时间戳。若以后位姿源改成本帧 `LocalizationState.pose`，才需要 `pose_stamp`（语义=该帧位姿对应的量测时刻）。**待回帖确认**（未发）。

## 2026-12-27 · 对照开源/社区再查：死配置、口径不一致、防御性补齐（P1 只记录）

**Context**：用户「参考一下开源等社区资料，再检验一次 nav 仓库，看看是否存在问题或者是能进一步优化」。
对照 Nav2 文档（Regulated Pure Pursuit / velocity_smoother / PoseProgressChecker / costmap inflation）与社区做法，
并用一个只读 subagent 交叉看了一遍。目标标准 C++17（`CMakeLists.txt:7` `CMAKE_CXX_STANDARD 17`）。本轮没动行为基线：
修完 Release ctest 11/11、ASan+UBSan 11/11、Python 7/7、fuzz 2027/2028 各 1000 与改前同口径（见下）。

**已改**：
- **死配置 `pursuit.lookahead_lateral_gain`**：`PursuitParams` 里有字段（默认 1.6），控制器里却写死 `1.6`、yaml/loader 也没这个键，
  调它完全没反应（和 `astar.max_expansions` 同类）。现已接进 `compute()`、`params.cpp`、`shared.yaml`（默认仍 1.6 → 基线不变）；
  新增单测 `test_lookahead_lateral_gain_wired`（gain 越大前视越远、方向越贴路径）与 0/负数校验。
- **`kCostReserved`(254) 规划/执行不同尺子**：`costmap_view.hpp` 和引擎的方壳/净空把它当障碍，A* 的 `step_weight` 却按膨胀带折算、
  `footprint_free`/邻居/起终点检查都不挡 254 → 一旦有人写入 254 就是「规划穿、执行挡」。A* 现在在 `step_weight`、邻居、斜穿、起终点、
  `footprint_free` 五处都挡 254（正常配置不变）；新增 `test_reserved_cells_block_path`。
- **`PursuitController::compute` 漏判 NaN yaw**：只查 x/y，`cos/sin` 变 NaN 后幅值限幅的比较全为假，直接把 NaN 指令发出去
  （`NavEngine` 有挡，但控制器是公共类）。补 `!isfinite(pose.yaw)` + 单测。
- **死配置 `engine.preview_time_s` / `engine.creep_scale` 已删**：`Options` 字段、loader、校验、`shared.yaml` 全清掉——它们是旧自检
  （「往前看 0.15 s」「撞了爬行」）的残留，早被 `arc_free_factor` + `safety_margin` 取代，全仓没有任何代码读。旧配置还留着这两行会按
  **未知键**报错退出（`README` 已加「升级注意（2026-12-27）」）。顺带删了同样没人调用的 `escape_direction()` 与只写不读的 `gate_axis_y_`。
- **派生图重建/失败口径**：`step()` 的重建条件原来只看宽高 + 版本，没看 `origin/resolution`（自定义 `CostmapView` 原点变了但版本没变 → 旧
  `safe_` 继续用，world↔grid 错位）；现在把 origin/resolution 也纳入条件。`build_safe_map` 原来吞掉 `init`/`set_static_layer` 失败、
  调用方照样把 `safe_version_` 置成新版本 → 改成返回 `bool`，`step()` 失败返回 `kInvalidInput` 并保留 `safe_invalid_=true` 重试，
  `plan_once` 失败返回 `kNoPath`。
- **文档漂移**：`shared.yaml` 的 differential 注释还写「哨兵按实车是差速的，在 rmul_2027.yaml 里打开」（其实 12-08 起是四个全向轮、文件里是 false）
  → 更正；`shared.yaml` 的「撞了按 1/0.75/0.5/0.25/0 逐级降速」→ 实际是 `arc_free_factor` 连续比例；`README`/`plan` 的「安全层与护栏层两级膨胀」
  （护栏图 12-15 已删）与「原点不一致直接拒绝规划」→ 改成现状；`nav_node` 的「诊断每秒一行」→ 每 20 拍一行（20 Hz 时约 1 s）。

**查出来但没改（要 A/B，见下）**：
- **P1 · 控制器状态污染 + `last_command_` 与真实输出脱节**：`step_impl` 的四档前视试探都在**同一个** `controller_` 上调 `compute()`，
  `compute()` 会写 `last_command_`/`progress_s_`；被 `arc_free_factor` 否掉的候选写进去就没再清，最终指令又被 `factor` 缩放、
  被 `safety_clamp` 削过 → 下一拍的 `max_accel·dt` 基准是「没发出去的值」，量级一放大就会单拍跳变 > `max_accel·dt`
  （对照 Nav2：候选评估在 `controller_server` 里是局部的，加速度限幅放在 `velocity_smoother` 最后一道兜所有来源）。
  我试过「拷一份 probe 试算、选中才提交 + 把真实输出同步回控制器」：单元测试大体过，但 `nav_engine_test` 的 `arc: stops before the
  footprint touches the wall` 挂了——贴墙时车会沿 `safety_clamp` 的让步档（`margin -= 0.01` 的当前能保持余量）再多蹭 1.6 mm 到接触。
  已 **revert**，原始基线不动；下一轮带 A/B 再做（顺带要决定 `safety_clamp` 的「当前能保持余量」让步是否改成「只许平行、不许再靠近」）。
- 角速度没有加速度限幅（Nav2 `velocity_smoother` 默认 `max_accel=[2.5, 0, 3.2]`）；`gate_control`/`align_before_narrow` 的输出也绕过 `max_accel`
  （`gate_align.cpp:52-54` 直接 Clamp 到 max_linear/max_angular）。12-18 已记，仍未动（会改接管时序）。
- `PoseProgressChecker` 是「位姿移动 ≥0.5 m / 10 s」，我们是「离目标比历史最近再近 0.05 m / 2 s」；对绕路/掉头更敏感。12-18 已记。
- `align_before_narrow` 的 `kExitRad` 声明后 `(void)`（头注释写「15° 进、5° 出」有回滞，实际是 12°/12° 无回滞，差速专用）。
- `astar_planner.cpp::footprint_free` 带半格容差 `tol`，`nav_engine.cpp::footprint_blocked` 故意不带——注释却写「口径完全一致」（规划更保守，安全侧）。
- `set_goal` 的「按目标容差调小 `stop_tolerance`」只在 `stop_tolerance >= xy_tolerance` 时重建 `controller_`，否则沿用上一个目标留下的那一个
  （默认目标 0.15 → stop 0.12；下一个目标 0.20 时仍 0.12）。实际被 `reached()` 先拦，影响很小。
- 性能候选：`lookahead_point` 每次重建 `cum` 弧长向量（一拍最多 4 档 × 2-3 次调用）；`estimate_curvature` 没带 `progress_s_` hint，
  用的是全局投影（与主投影口径不一致，弯道旁可能跳段）。对标 Nav2 RPP：曲率按路径预计算一次、候选不重投影。

**对照开源（参考）**：Regulated Pure Pursuit（collision detection 时间投影 / 速度随曲率与贴近障碍降速 / approach scaling / rotate_to_heading）
— https://docs.nav2.org/configuration/packages/configuring-regulated-pp.html ；velocity_smoother `max_accel` 默认 `[2.5, 0, 3.2]`
— https://docs.nav2.org/configuration/packages/configuring-velocity-smoother.html ；PoseProgressChecker `required_movement_radius 0.5` /
`movement_time_allowance 10.0` — https://docs.nav2.org/configuration/packages/configuring-pose-progress-checker.html 。

**验证**：Release ctest 11/11（新增 4 条用例：lookahead_lateral_gain 接线、reserved 254、NaN yaw、参数拒绝）；ASan+UBSan 11/11；
Python `test_config_consistency.py` 7/7；clang-format 干净。fuzz（rmul_2027 配置，`nav_region_fuzz`）种子 2027 / 2028 各 1000：
**reached 1000/1000、hit 0、graze 0、min_clear 0.025、error 0**；种子 2027 的总步数 90771 与改前逐字节相同 —— 本轮不改行为基线。

---

## 2026-12-09 · 导航侧四条守卫：位姿超时 / pose_valid / 目标帧 / 动态障碍

**背景**：2026-12-08 组织集成审计（Discussion #15，§1.3 P-2、§5.2、§5.4）点给导航组四条：
只订 map/odom/goal_pose、不读 `pose_valid`、不校验 `frame_id`/`stamp`、`has_pose_` 永不复位、
不读障碍物。实测反例：`frame_id:"odom"` 的目标 60/60 全被接受并按地图系执行；断 odom 后
60/60 仍出非零速度、13 s 内无任何失效上报。

**决定**：

1. **`pose_valid` 是唯一放行条件**。订阅 `diesel_localization_ros/LocalizationState`，
   `pose_valid=false` → 立刻停（不等超时），并按"定位失效"发一条 `nav/status`（DiagnosticStatus）。
   依据：`LocalizationState.msg` 的契约原文「只有本字段为 true 时才允许消费 pose」。
2. **位姿超时 250 ms**，与决策侧同口径。每周期由 `PoseGuard::allow()` 按到达时刻判定新鲜度
   （`has_pose_` 只表示"收到过 odom"，不再当"位姿还新鲜"用）。为什么是 250 ms：20 Hz 控制 × 5 帧，
   允许丢 5 帧，再长就等于拿旧位姿闭环。
3. **目标帧必须是 `map`**（可配），空帧名同样拒绝；`stamp` 非零且超过 500 ms 也拒绝。
   为什么不能"宽容"：错帧的目标是另一张地图上的坐标，规划出来的线比撞墙更难查。
4. **动态障碍只取几何**：`DynamicObstacleArray` → `Costmap::stamp_obstacles`（圆心 + 半边长），
   语义（敌我）不在这里判断，按设计 §2.1 归 vision/decision。
5. **两套依赖都做成可选**：找不到 `diesel_localization_ros` 就退化为"只看 odom 新鲜度"，
   编译输出写明走了哪套。这样纯 CMake 构建与没有 L3 的环境都不会被拖死。

**不采用的方案**：

- 只改 README 不改代码（审计要的是运行时行为，文档改不动 60/60 的实测）；
- 把 `pose` 数据源也从 odom 换成 `LocalizationState`（本仓 README 写明"暂不接 TF"，换数据源
  是另一件事，且会和 TF 树一起返工）；
- 在节点里 inline 写判断（会绕过 `-Werror` 之外的单元测试；抽成 `PoseGuard`/`GoalGuard` 才能
  在 CI 里跑，见 `test/nav_guards_test.cpp`）。

**代价**：`goal_pose` 不带 `stamp` 时只警告不拒（RViz 可能不带），这条留了口子；
`nav/status` 只在翻转时发一条，不做周期心跳。

**验收**：`nav_node_acceptance_test`（进程内，见下）8/8 通过——帧错目标 0 运动、断 odom 248 ms
归零且有 1 条 ERROR、`pose_valid=false` 64 ms 归零、恢复后重新出速度。
为什么放进程内：本机 WSL 的跨进程 DDS 数据面不通（discovery 能看到端点、消息收不到，
自带 `demo_nodes_cpp talker` + `ros2 topic echo` 也一样），进程内共享同一 participant 才稳定复现。

---

## 2026-12-31 · 守卫并入 `feat/gate-wire`（PR #4 → PR #6）

**背景**：PR #4（`fix/integration-guards`）与 PR #6（`feat/gate-wire`）各自从 `dev` 分出。
#6 的 `nav_node` 没有 `pose_valid` / 动态障碍 / 目标帧校验；两支直接合并会在 6 个文件冲突
（`CMakeLists.txt`、`README.md`、`decision.md`、`ros/nav_node.cpp`、`src/costmap.cpp`、`tree.md`）。
2026-12-31 在 `feat/gate-wire` 上新开 `feat/gate-wire-guards`，把 #4 `--no-ff` 合入，人工解冲突后
推回 `origin/feat/gate-wire` 更新 PR #6。

**冲突怎么解**：

- `src/costmap.cpp`（及 `costmap.hpp`）取 **#6 版本**：#6 已有实例号 `content_version`、批量
  `set_layer`、带 `now` 的 `stamp_obstacles()`、默认 500 ms 超时与 `obstacle_free_costs_` 快照；
  #4 分支上的动态层是更旧的实现。守卫改用 `stamp_obstacles`，`now` 传到达时刻（`steady_clock`）。
- `ros/nav_node.{hpp,cpp}`：以 #6 单文件节点为底拆成 `nav_node.hpp`（类）+ `nav_node.cpp`（入口），
  保留 #6 的 `CommandGuard` 独立看门狗、实测 `dt` 及 `[0.01, 0.50]` 夹取、外部路径模式、
  地图指纹去重、`control_rate` 校验；叠加 #4 的 `PoseGuard` / `GoalGuard`、`localization/state`、
  `dynamic_obstacles`、`nav/status`。odom 新鲜度 / 健康超时用到达时刻 + `steady_clock`
  （与 `CommandGuard` / 看门狗同钟域）；目标 `frame_id` / `stamp` 仍用 ROS 时间。
  `health_required` 只在编译时找到 `diesel_localization_ros` 才为 true。
- `CMakeLists.txt`：核心库同时编 `src/gate_align.cpp` 与 `src/nav_guards.cpp`；测试 12 项；ROS 段用
  #4 的扩展（`diagnostic_msgs`、`diesel_localization_ros` 可选，新增 `nav_node_acceptance_test`），
  并保留 #6 的 `nav_align_fuzz` / `nav_region_fuzz`。
- 文档：README 合并参数表与四条守卫；tree 同时列 `nav_node.hpp`、`nav_node_acceptance_test.cpp`
  与 #6 的 `smoke_nav_node.py`；plan 保留 M4.6 / M4.7 与守卫段。
- 顺手修正：#4 的节点把 `stamp=0` 先换成 `now` 再进 `GoalGuard`，"无时间戳只警告"分支永远走不到；
  改为原样传 0，由 `GoalGuard` 返回 `kAcceptUnknownStamp`（警告但接受），与 README 一致。

**复验（2026-12-31，WSL Ubuntu 22.04，新建构建目录）**：

| 构建 | 结果 |
|---|---|
| 纯 CMake Release（无 ROS） | `ctest` **12/12** |
| ROS Humble + `diesel_localization_ros` | `ctest` **13/13**（含 `nav_node_acceptance_test`，约 7.5 s） |
| CI 模式（只 source ROS，无定位包） | `localization=0`，编译 0 警告，`ctest` 12/12 |

`nav_node_acceptance_test` 8 条全 PASS（两次运行）：错帧目标 0 运动；正确帧目标产生运动；
断 odom **240–248 ms** 归零 + 1 条 `nav/status` ERROR、恢复后重新出速度；`pose_valid=false`
**40–60 ms** 归零 + 1 条 ERROR、恢复后重新出速度。

压测（`nav_region_fuzz`，2027 真图 + 区域表 + `shared.yaml` / `rmul_2027.yaml`，seed 2027 ×1000）：
1000/1000 到达、撞墙 0 帧、蹭墙 0 帧、最差方壳净空 0.025 m、steps 90771、replans 0、rc=0，
与并入前 #6（019d60e）逐项一致（核心规划 / 控制代码未改）。

**结果**：提交推送到 `origin/feat/gate-wire` 更新 PR #6；**未合入 `dev`**——等 hxsdds / RyanZhangK
复审（组织 CONTRIBUTING 要求至少 1 人 Review 通过）。PR #4 的守卫内容已被这次合并覆盖；
PR #5 的提交早已是 #6 的祖先。

**2026-12-31 复审后修正（hxsdds P1）**：`ros/nav_node.hpp` 的 `dynamic_obstacles_topic` 默认值由
`dynamic_obstacles` 改为 **`localization/dynamic_obstacles`**——与 `diesel_localization` 实际发布一致。
原默认值只有显式传参 / remap 时才对：`ros/sim_acceptance.py` 一直显式传
`/diesel/sentry/localization/dynamic_obstacles`，`ros/verify_extra.py` 传 `/obstacles_verify`，默认路径从没被走过。
同时 `ros/nav_node_acceptance_test.cpp` 新增用例 E（**不传** `dynamic_obstacles_topic`）：在默认话题
`localization/dynamic_obstacles` 发一条 0.2 m 障碍，断言 `dynamic_obstacle_count()==1` 且起点格
`costmap().dynamic_cell()` 为真。把默认值临时改回旧名时，E 两条都 FAIL（收到 0 条），改回新默认值后 PASS。
为验收新增两个只读访问器：`NavNode::dynamic_obstacle_count()`、`NavNode::costmap()`。
复验：ROS + 定位包 `ctest` 13/13（acceptance 7.82 s）；CI 模式（无定位包）0 警告、12/12；纯 CMake 12/12。

**2026-12-31 复审 P2（动态障碍输入防护）**：`on_dynamic_obstacles` 原来直接用 `centroid` / `size`：
NaN/Inf 尺寸会落回 0.1 m 或刷满全图，负尺寸被当成 0.1 m，极大半径会把整张图刷成致死；
极端圆心（1e30）进 `world_to_grid` 的 `int` 转换还是未定义行为。现在改为调用核心库
`sanitize_dynamic_obstacle()`（`nav_guards.{hpp,cpp}`）：圆心 / 尺寸必须有限；尺寸不得为负；
等效半径 = 0.5 · max(size.x, size.y)，全 0 时用默认 0.1 m，超过上限 **1.0 m** 按上限截断（同日第二轮复审
改为截断，见下；理由：哨兵半宽 0.297 m、隧道最窄 0.74 m，半径 > 1 m 会把通道整段封死，只能是上游数据异常）；
节点再要求圆心落在
代价图内（double 边界比较，不进 `int` 转换）。被丢弃的条数用 2 s 节流 WARN 报出。
测试：`test/nav_guards_test.cpp` 的 `test_dynamic_obstacle_validation()`（正常、size=0 默认半径、NaN/Inf
圆心和尺寸、负尺寸、超大尺寸、半径上限边界、null out），`nav_node_acceptance_test` 用例 F（8 条混合
2 条有效：合法 + 超限截断；全是异常时动态层清空）。复验：纯 CMake `ctest` 12/12；ROS + 定位包 13/13（acceptance
8.43 s）；CI 模式 0 警告、12/12。

**2026-12-31 第二轮复审（hxsdds，`d9cadf5` 复测）**：P1×2 + P2×2 全部修。

1. **P1 · `pose_valid=false` 不能立即停车**：原来健康回调只更新 `PoseGuard`，归零与 `nav/status` 翻转要等 `on_timer`，
   2 Hz 实测 461–481 ms；80 ms 短失效完全看不到。现在把 `PoseGuard::allow()` 也接进独立看门狗（10 ms 轮询）：
   `!allowed` 时**立即**发零速 + `command_guard_.on_publish(now, 0, false)`（清 deadline / 非零标记，防 poll 重复）
   + 翻转上报；`PoseGuard` 的读写与 `control_allowed_` / `health_reported_` 统一由 `cmd_mutex_` 保护（`on_odom` /
   `on_localization_state` / `on_timer` / `on_watchdog`）。实测：2 Hz 持续失效 **16 ms** 归零 + 1 条 ERROR；80 ms 短失效
   **16 ms** 出现零速、有 ERROR，恢复后重新出速度；20 Hz 断言 ≤100 ms（实测 61 ms）。`NavNode` 构造函数改为可传
   `NodeOptions`（验收用 `parameter_overrides` 建 2 Hz 节点）。
2. **P1 · 静态地图更新清除未过期动态障碍**：记住最近一帧有效障碍（含原始到达时刻 `dynamic_obstacles_`，到期时刻
   `dynamic_obstacles_expire_ns_`）；`on_map` 在 `set_layer` 之后 `sync_dynamic_layer(true)` 把仍在 500 ms 寿命内的
   障碍按原 stamp 重新盖上（`stamp_obstacles` 自己按 `now - stamp ≤ 500 ms` 过滤）。验收 G：写入障碍 → 改一格地图 →
   0.1 s 后障碍仍在动态层。
3. **P2 · 动态障碍消息断流不过期**：加 20 ms 的 `obstacle_expiry_timer_`（控制回调组，与 `on_timer` 互斥），
   到达 `arrival + 500 ms` 时 `stamp_obstacles({}, now)` 清动态层并置 `obstacle_count_=0`（`sync_dynamic_layer(false)`
   没过期不碰代价图，避免白涨 `content_version`）。验收 H：每 100 ms 更新共 0.8 s 保活；显式空数组立即清；
   断流 >500 ms 自动清。
4. **P2 · 半径上限与接口契约**：`diesel_localization` 的 `DynamicObstacle.size` 没有 ≤ 上限的契约保证，所以
   不再整条丢弃超限障碍：`sanitize_dynamic_obstacle()` 对等效半径超过 `max_radius`（默认 1.0 m）的**截断到上限**
   （NaN/Inf、负尺寸仍丢弃）。单测改为“略超 / 1000 m → 半径 1.0 且接受”；验收 F 的 1000×1000 条仍有效（8 条里 2 条有效）。

复验：纯 CMake `ctest` **12/12**；ROS + 定位包 `ctest` **13/13**（`nav_node_acceptance_test` 15.11 s，B/C/A/D/E/F/G/H/I 全 PASS）；
CI 模式（无定位包）0 警告、12/12。README 同步。

## 2027-01-01 哨兵下位机暂不用 chassis_wz：关窄区对准、到点对朝向，限速对齐 0.5 m/s

Context: 电控联调反馈（RoboLink v0.2 `CONTROL_SNAPSHOT`，虚拟接口）：下位机当前只吃
`chassis_vx` / `chassis_vy`，**不用 `chassis_wz`**，且合速度会被限到 0.5 m/s。导航侧
`rmul_2027.yaml` 原来开着 `engine.gate_align`，`shared.yaml` 的 `pursuit.max_linear` 是
2.5 m/s；`gate_align` 与 `pursuit.align_heading_at_goal` 都会输出 ω（`pursuit_controller.cpp`
的全向纯追踪分支只出 `vx` / `vy`，`omega` 为 0；Stanley / 差速 / 起步转向在哨兵上都关着）。

Decision:
1. `engine.gate_align` 哨兵档 `true → false`：窄区两段式对准靠 ω 摆正，下位机不用 wz 时
   它只会发出被忽略的转向指令；先回到普通 A* + 纯追踪（直穿隧道），等电控接上 `chassis_wz`
   并验证后再开回。共享默认本来就是 false，M4.6 的实现与 1000 组 A/B 数字保留。
2. `pursuit.align_heading_at_goal: false` 写进 `rmul_2027.yaml`（`shared.yaml` 已是 false）：
   到点对朝向同样靠 ω，先显式关闭，避免以后有人调 shared 默认时把哨兵带进去。
3. `pursuit.max_linear: 0.5`（原 shared 2.5）：电控 2027-01-01 确认哨兵底盘
   `maximum_speed_mps = 0.50`（`foray_mcu/config/profiles/sentry_chassis_dm_mc01/params.hpp`）。
   `pursuit.max_linear` 在 `pursuit_controller.cpp` 第 6 步按**合速度矢量模长**限幅
   （`hypot(vx,vy) ≤ max_linear`），所以「合速度 0.5」直接对齐。加速度 `max_accel` 未动
   （仍是 shared 的 6.0 m/s²，实车标定另做）；到点减速最低速度 `min_approach_speed` 0.3 不变。
4. 导航侧不按「被忽略的 ω」做预演差异：关掉上面两项后 ω 恒为 0，安全阀与跟踪模型一致。
   下位机的 0.5 m/s 限幅只是兜底，导航自己已经不超过它。

Verification: 改动仅 `config/rmul_2027.yaml`；用新配置重跑 `params_test`（含读取仓库配置）与
`nav_engine_test` 全过（`nav-integrate-ros` 的既有构建，配置从工作树读取）。未重跑 ROS 节点
与仿真端到端（本次未改代码；真车 ω 行为等电控接上后一并复测）。
