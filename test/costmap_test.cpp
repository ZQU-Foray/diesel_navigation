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

// Costmap 的独立测试：分层顺序、膨胀衰减、未知不被刷通、动态障碍占格。

#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

#include "diesel/nav/costmap.hpp"
#include "diesel/nav/grid_map.hpp"

namespace {

int g_failures = 0;

void check(bool condition, const char* what) {
    if (!condition) {
        std::printf("FAIL: %s\n", what);
        ++g_failures;
    }
}

diesel::nav::MapMeta make_meta() {
    diesel::nav::MapMeta meta;
    meta.resolution = 0.05;
    meta.origin_x = 0.0;
    meta.origin_y = 0.0;
    return meta;
}

/// 造一张全白（自由）的 40x40 P5 图，分辨率 0.05 => 2m x 2m。
std::vector<uint8_t> make_free_pgm(int width, int height) {
    const std::string header =
        "P5\n" + std::to_string(width) + " " + std::to_string(height) + "\n255\n";
    std::vector<uint8_t> bytes(header.begin(), header.end());
    bytes.insert(bytes.end(), static_cast<size_t>(width) * static_cast<size_t>(height), 255);
    return bytes;
}

void test_static_layer() {
    diesel::nav::GridMap static_map;
    std::string error;
    check(static_map.load_from_pgm_bytes(make_free_pgm(40, 40), make_meta(), &error),
          "static map loads");

    diesel::nav::Costmap costmap;
    check(costmap.init(40, 40, 0.05, diesel::nav::Vec2{0.0, 0.0}, &error), "costmap init");
    check(costmap.set_static_layer(static_map, &error), "static layer set");
    check(costmap.cost_at(10, 10) == diesel::nav::kCostFree, "free cell stays free");
    check(costmap.lethal_count() == 0, "no lethal yet");

    // 尺寸不一致必须失败
    diesel::nav::Costmap small;
    check(small.init(10, 10, 0.05, diesel::nav::Vec2{}, &error), "small init");
    check(!small.set_static_layer(static_map, &error), "size mismatch rejected");
}

void test_forbidden_polygon() {
    diesel::nav::Costmap costmap;
    std::string error;
    check(costmap.init(40, 40, 0.05, diesel::nav::Vec2{0.0, 0.0}, &error), "init");
    // 覆盖 [0.5,1.0] x [0.5,1.0] 的方块（米）
    const std::vector<diesel::nav::Vec2> square = {
        {0.5, 0.5},
        {1.0, 0.5},
        {1.0, 1.0},
        {0.5, 1.0},
    };
    costmap.fill_polygon(square);
    int ix = -1;
    int iy = -1;
    check(costmap.world_to_grid(diesel::nav::Vec2{0.75, 0.75}, &ix, &iy), "inside maps to grid");
    check(costmap.cost_at(ix, iy) == diesel::nav::kCostLethal, "polygon interior is lethal");
    check(costmap.world_to_grid(diesel::nav::Vec2{1.5, 1.5}, &ix, &iy), "outside maps to grid");
    check(costmap.cost_at(ix, iy) == diesel::nav::kCostUnknown,
          "outside polygon untouched (unknown default)");
}

void test_inflation() {
    diesel::nav::Costmap costmap;
    std::string error;
    // 全自由，再点一格致死
    check(costmap.init(60, 60, 0.05, diesel::nav::Vec2{0.0, 0.0}, &error), "init");
    for (int iy = 0; iy < 60; ++iy) {
        for (int ix = 0; ix < 60; ++ix) {
            costmap.set_cost(ix, iy, diesel::nav::kCostFree);
        }
    }
    costmap.set_cost(30, 30, diesel::nav::kCostLethal);
    costmap.inflate(0.10, 0.40, 4.0); // 内切 2 格，膨胀 8 格

    check(costmap.cost_at(30, 30) == diesel::nav::kCostLethal, "lethal stays lethal");
    // 距离 0.05m（1 格）在 inscribed 内 => 致死
    check(costmap.cost_at(31, 30) == diesel::nav::kCostLethal, "inside inscribed becomes lethal");
    // 距离 0.20m（4 格）在衰减带内 => 非零且低于致死
    const uint8_t mid = costmap.cost_at(34, 30);
    check(mid > 0 && mid < diesel::nav::kCostLethal, "decay band gives gradient cost");
    // 距离 0.45m（9 格）超出膨胀半径 => 不加代价
    check(costmap.cost_at(39, 30) == diesel::nav::kCostFree, "beyond inflation radius untouched");
}

void test_unknown_not_inflated_through() {
    diesel::nav::Costmap costmap;
    std::string error;
    check(costmap.init(20, 20, 0.05, diesel::nav::Vec2{0.0, 0.0}, &error), "init");
    // 默认全是未知；只在中间放一格致死
    costmap.set_cost(10, 10, diesel::nav::kCostLethal);
    costmap.inflate(0.05, 0.30, 4.0);
    check(costmap.cost_at(11, 10) == diesel::nav::kCostUnknown,
          "unknown is never rewritten by inflation");
}

void test_dynamic_obstacles() {
    diesel::nav::Costmap costmap;
    std::string error;
    check(costmap.init(40, 40, 0.05, diesel::nav::Vec2{0.0, 0.0}, &error), "init");
    for (int iy = 0; iy < 40; ++iy) {
        for (int ix = 0; ix < 40; ++ix) {
            costmap.set_cost(ix, iy, diesel::nav::kCostFree);
        }
    }
    std::vector<diesel::nav::DynamicObstacle> obstacles;
    diesel::nav::DynamicObstacle obstacle;
    obstacle.center = diesel::nav::Vec2{1.0, 1.0};
    obstacle.radius = 0.15;
    obstacles.push_back(obstacle);
    costmap.stamp_obstacles(obstacles);

    int ix = -1;
    int iy = -1;
    check(costmap.world_to_grid(diesel::nav::Vec2{1.0, 1.0}, &ix, &iy), "obstacle center in grid");
    check(costmap.cost_at(ix, iy) == diesel::nav::kCostLethal, "obstacle center is lethal");
    check(costmap.world_to_grid(diesel::nav::Vec2{1.6, 1.6}, &ix, &iy), "far point in grid");
    check(costmap.cost_at(ix, iy) == diesel::nav::kCostFree, "far from obstacle stays free");
}

// ---- 2026-11-03 审计 CM-1 的回归测试 ----
/// `inflate()` 必须幂等：连调多次，可通行区不许越缩越窄。
void test_inflate_is_idempotent() {
    diesel::nav::Costmap costmap;
    std::string error;
    check(costmap.init(100, 100, 0.05, diesel::nav::Vec2{0.0, 0.0}, &error), "idem: init");
    for (int iy = 0; iy < 100; ++iy) {
        for (int ix = 0; ix < 100; ++ix) {
            costmap.set_cost(ix, iy, diesel::nav::kCostFree);
        }
    }
    // 中间放一小块障碍
    for (int iy = 48; iy < 52; ++iy) {
        for (int ix = 48; ix < 52; ++ix) {
            costmap.set_cost(ix, iy, diesel::nav::kCostLethal);
        }
    }
    const int before = costmap.lethal_count();
    costmap.inflate(0.20, 0.50, 3.0);
    const int after_first = costmap.lethal_count();
    for (int k = 0; k < 3; ++k) {
        costmap.inflate(0.20, 0.50, 3.0);
    }
    const int after_fourth = costmap.lethal_count();

    check(after_first > before, "idem: inflation actually happens");
    check(after_first == after_fourth, "idem: repeated inflate does not shrink free space");
}

// ---- 2026-11-03 审计 CM-2 / CM-5 的回归测试 ----

/// CM-2：`cost_scaling` 越大，离障碍同样距离的代价应当**越低**（衰减越快）。
void test_cost_scaling_decays_faster_when_larger() {
    auto cost_at_distance = [](double scaling) {
        diesel::nav::Costmap costmap;
        std::string error;
        costmap.init(100, 100, 0.05, diesel::nav::Vec2{0.0, 0.0}, &error);
        for (int iy = 0; iy < 100; ++iy) {
            for (int ix = 0; ix < 100; ++ix) {
                costmap.set_cost(ix, iy, diesel::nav::kCostFree);
            }
        }
        for (int iy = 0; iy < 100; ++iy) {
            for (int ix = 0; ix < 100; ++ix) {
                if (ix < 20) {
                    costmap.set_cost(ix, iy, diesel::nav::kCostLethal);
                }
            }
        }
        costmap.inflate(0.20, 0.80, scaling);
        return static_cast<int>(costmap.cost_at(30, 50)); // 离致死区约 0.5 m
    };
    const int slow = cost_at_distance(1.0);
    const int fast = cost_at_distance(8.0);
    check(fast < slow, "cost_scaling: larger factor decays faster (cheaper)");
}

/// CM-5：未知格不参与距离变换时，贴边界的路线和穿中央一样便宜。
void test_unknown_contributes_to_inflation() {
    diesel::nav::Costmap costmap;
    std::string error;
    check(costmap.init(60, 60, 0.05, diesel::nav::Vec2{0.0, 0.0}, &error), "unknown: init");
    // 左半边全未知，右半边全自由
    for (int iy = 0; iy < 60; ++iy) {
        for (int ix = 0; ix < 60; ++ix) {
            costmap.set_cost(ix, iy, ix < 30 ? diesel::nav::kCostUnknown : diesel::nav::kCostFree);
        }
    }
    costmap.inflate(0.05, 0.50, 3.0);
    // 紧贴未知边界那一格应当被抬价，而不是保持自由价
    check(costmap.cost_at(31, 30) > diesel::nav::kCostFree,
          "unknown: cells next to unknown are inflated");
    check(costmap.cost_at(29, 30) == diesel::nav::kCostUnknown,
          "unknown: unknown cells stay unknown");
}

// ---- 2026-11-03 审计 CM-3 与「细窄禁行带」的回归测试 ----

/// CM-3：带过期时间戳的障碍要按"不存在"处理，不许永远留在图上。
void test_stale_obstacles_expire() {
    diesel::nav::Costmap costmap;
    std::string error;
    check(costmap.init(40, 40, 0.05, diesel::nav::Vec2{0.0, 0.0}, &error), "stale: init");
    for (int iy = 0; iy < 40; ++iy) {
        for (int ix = 0; ix < 40; ++ix) {
            costmap.set_cost(ix, iy, diesel::nav::kCostFree);
        }
    }
    costmap.set_obstacle_timeout_ns(100000000); // 100 ms

    diesel::nav::DynamicObstacle old_obstacle;
    old_obstacle.center = diesel::nav::Vec2{1.0, 1.0};
    old_obstacle.radius = 0.15;
    old_obstacle.stamp_ns = 1; // 早得离谱，必然过期
    costmap.stamp_obstacles({old_obstacle});

    int ix = -1;
    int iy = -1;
    check(costmap.world_to_grid(diesel::nav::Vec2{1.0, 1.0}, &ix, &iy), "stale: center in grid");
    check(costmap.cost_at(ix, iy) != diesel::nav::kCostLethal,
          "stale: expired obstacle is ignored");
}

/// 比一格还窄的禁行带也要画出来，不能整条漏掉。
void test_narrow_polygon_is_rasterized() {
    diesel::nav::Costmap costmap;
    std::string error;
    check(costmap.init(80, 80, 0.05, diesel::nav::Vec2{0.0, 0.0}, &error), "narrow: init");
    for (int iy = 0; iy < 80; ++iy) {
        for (int ix = 0; ix < 80; ++ix) {
            costmap.set_cost(ix, iy, diesel::nav::kCostFree);
        }
    }
    // 2 cm 宽（0.02 m < 0.05 m 一格）的横贯带
    std::vector<diesel::nav::Vec2> band = {{0.0, 1.00}, {4.0, 1.00}, {4.0, 1.02}, {0.0, 1.02}};
    costmap.fill_polygon(band, diesel::nav::kCostLethal);
    check(costmap.lethal_count() > 0, "narrow: sub-cell band still marks cells");
}

/// CM-8：包围盒裁剪不能把"贴着地图边"的障碍或禁行区裁掉。
void test_bbox_clipping_keeps_edges() {
    diesel::nav::Costmap costmap;
    std::string error;
    check(costmap.init(40, 40, 0.05, diesel::nav::Vec2{0.0, 0.0}, &error), "bbox: init");
    for (int iy = 0; iy < 40; ++iy) {
        for (int ix = 0; ix < 40; ++ix) {
            costmap.set_cost(ix, iy, diesel::nav::kCostFree);
        }
    }
    // 障碍中心正好在左上角
    diesel::nav::DynamicObstacle obstacle;
    obstacle.center = diesel::nav::Vec2{0.0, 0.0};
    obstacle.radius = 0.1;
    costmap.stamp_obstacles({obstacle});
    check(costmap.cost_at(0, 0) == diesel::nav::kCostLethal, "bbox: corner obstacle still marks");

    // 一半在地图外的禁行多边形
    std::vector<diesel::nav::Vec2> poly = {{-0.5, 1.0}, {0.5, 1.0}, {0.5, 1.2}, {-0.5, 1.2}};
    costmap.fill_polygon(poly, diesel::nav::kCostLethal);
    int ix = -1;
    int iy = -1;
    check(costmap.world_to_grid(diesel::nav::Vec2{0.2, 1.1}, &ix, &iy), "bbox: point in grid");
    check(costmap.cost_at(ix, iy) == diesel::nav::kCostLethal, "bbox: clipped polygon still marks");
}

/// 清空动态障碍不能把已经算好的静态膨胀一起擦掉（2026-12-14 review P1）。
///
/// 「写静态墙 → 膨胀 → stamp_obstacles({})」原来中招：`restore_base()` 回到的是**膨胀前**，
/// 相邻两格从 255/75 掉回自由 1。
void test_clear_obstacles_keeps_static_inflation() {
    diesel::nav::Costmap m;
    std::string error;
    check(m.init(100, 60, 0.05, diesel::nav::Vec2{0.0, 0.0}, &error), "inflate-keep: init");
    for (int iy = 0; iy < 60; ++iy) {
        for (int ix = 0; ix < 100; ++ix) {
            m.set_cost(ix, iy, diesel::nav::kCostFree);
        }
    }
    m.set_cost(20, 30, diesel::nav::kCostLethal);
    m.inflate(0.15, 0.40, 3.0);
    const uint8_t wall = m.cost_at(20, 30);
    const uint8_t near = m.cost_at(22, 30);
    const uint8_t far = m.cost_at(25, 30);
    check(wall == diesel::nav::kCostLethal, "inflate-keep: 墙格是致死");
    check(near == diesel::nav::kCostLethal, "inflate-keep: 内切半径内也是致死（前提）");
    check(far > 0 && far < diesel::nav::kCostLethal, "inflate-keep: 衰减带非零（前提）");

    m.stamp_obstacles({});
    check(m.cost_at(20, 30) == wall, "inflate-keep: 清空后墙格还在");
    check(m.cost_at(22, 30) == near, "inflate-keep: 清空后膨胀带没被擦掉");
    check(m.cost_at(25, 30) == far, "inflate-keep: 远端膨胀没变");

    // 再有动态障碍时也不能把膨胀擦掉
    diesel::nav::DynamicObstacle obstacle;
    obstacle.center = diesel::nav::Vec2{3.025, 1.525};
    obstacle.radius = 0.1;
    obstacle.stamp_ns = 0;
    m.stamp_obstacles({obstacle});
    check(m.cost_at(22, 30) == near, "inflate-keep: 盖章时膨胀仍在");
    m.stamp_obstacles({});
    check(m.cost_at(22, 30) == near, "inflate-keep: 再清一次膨胀仍在");
}

/// 用 `force_cost()` 填出来的图，动态障碍也要能清掉（2026-12-14 review P1）。
///
/// 这种图 `base_costs_` 从来没建过，旧实现 `restore_base()` 是空操作，
/// 障碍 A、移到 B、再清空后 A、B 两处都还是 255。
void test_force_filled_map_clears_obstacles() {
    diesel::nav::Costmap m;
    std::string error;
    check(m.init(100, 60, 0.05, diesel::nav::Vec2{0.0, 0.0}, &error), "force-fill: init");
    for (int iy = 0; iy < 60; ++iy) {
        for (int ix = 0; ix < 100; ++ix) {
            m.force_cost(ix, iy, diesel::nav::kCostFree);
        }
    }
    int ax = 0;
    int ay = 0;
    int bx = 0;
    int by = 0;
    m.world_to_grid(diesel::nav::Vec2{2.025, 1.525}, &ax, &ay);
    m.world_to_grid(diesel::nav::Vec2{3.025, 1.525}, &bx, &by);

    diesel::nav::DynamicObstacle a;
    a.center = diesel::nav::Vec2{2.025, 1.525};
    a.radius = 0.1;
    a.stamp_ns = 0;
    diesel::nav::DynamicObstacle b;
    b.center = diesel::nav::Vec2{3.025, 1.525};
    b.radius = 0.1;
    b.stamp_ns = 0;
    m.stamp_obstacles({a});
    check(m.cost_at(ax, ay) == diesel::nav::kCostLethal, "force-fill: A 写进去了");
    m.stamp_obstacles({b});
    check(m.cost_at(ax, ay) != diesel::nav::kCostLethal, "force-fill: 换 B 后 A 被清掉");
    check(m.cost_at(bx, by) == diesel::nav::kCostLethal, "force-fill: B 写进去了");
    m.stamp_obstacles({});
    check(m.cost_at(ax, ay) != diesel::nav::kCostLethal, "force-fill: 清空后 A 是自由的");
    check(m.cost_at(bx, by) != diesel::nav::kCostLethal, "force-fill: 清空后 B 是自由的");
}

/// 盖章之后、清空之前插一次层写入（set_cost / inflate / fill_polygon），旧动态格也必须被清掉
/// 且静态墙与膨胀代价保留（2026-12-15 review P1）。
///
/// 失败场景：只用 `force_cost()` 填的图没有 `base_costs_`，层写入开头的 `restore_base()`
/// 是空操作，动态障碍被 `save_base()` 烤进新基线，之后清空清不掉（那格一直 255）。
void test_layer_write_after_obstacles_clears_stale_cells() {
    for (int mode = 0; mode < 3; ++mode) {
        diesel::nav::Costmap m;
        std::string error;
        check(m.init(100, 60, 0.05, diesel::nav::Vec2{0.0, 0.0}, &error), "stale: init");
        for (int iy = 0; iy < 60; ++iy) {
            for (int ix = 0; ix < 100; ++ix) {
                m.force_cost(ix, iy, diesel::nav::kCostFree);
            }
        }
        for (int iy = 0; iy < 60; ++iy) {
            m.force_cost(20, iy, diesel::nav::kCostLethal); // 静态墙（force_cost 填图，无 base）
        }
        int ax = 0;
        int ay = 0;
        m.world_to_grid(diesel::nav::Vec2{2.025, 1.525}, &ax, &ay);
        diesel::nav::DynamicObstacle obstacle;
        obstacle.center = diesel::nav::Vec2{2.025, 1.525};
        obstacle.radius = 0.1;
        obstacle.stamp_ns = 0;
        m.stamp_obstacles({obstacle});
        check(m.cost_at(ax, ay) == diesel::nav::kCostLethal, "stale: 障碍写进去了");

        uint8_t band_before = 0;
        if (mode == 0) {
            m.set_cost(60, 30, diesel::nav::kCostLethal);
        } else if (mode == 1) {
            m.inflate(0.10, 0.30, 3.0);
            band_before = m.cost_at(25, 30); // 衰减带里的一格
            check(band_before > 0 && band_before < diesel::nav::kCostLethal,
                  "stale: inflate 应该产生衰减带（前提）");
        } else {
            m.fill_polygon({{4.0, 0.0}, {4.2, 0.0}, {4.2, 2.0}, {4.0, 2.0}});
        }

        m.stamp_obstacles({});
        check(m.cost_at(ax, ay) != diesel::nav::kCostLethal, "stale: 旧动态格被清掉");
        check(m.cost_at(20, 30) == diesel::nav::kCostLethal, "stale: 静态墙还在");
        if (mode == 1) {
            check(m.cost_at(25, 30) == band_before, "stale: 膨胀代价保留");
        }
    }
}

/// 整层批量写入：等价于逐格 set_cost，但只做一次快照。
///
/// 逐格 set_cost 每次都会复制整张图（O(N)），512×352 整图要 0.918 s——节点地图更新
/// 会因此堵住控制循环 0.81–0.90 s（2026-12-15 review 实测）。
void test_set_layer_bulk_write() {
    diesel::nav::Costmap m;
    std::string error;
    check(m.init(100, 60, 0.05, diesel::nav::Vec2{0.0, 0.0}, &error), "set-layer: init");
    std::vector<uint8_t> values(100u * 60u, diesel::nav::kCostFree);
    values[static_cast<size_t>(30) * 100u + 20u] = diesel::nav::kCostLethal;
    const uint64_t before = m.content_version();
    m.set_layer(values);
    check(m.content_version() != before, "set-layer: 版本要变");
    check(m.cost_at(20, 30) == diesel::nav::kCostLethal, "set-layer: 墙写进去了");
    check(m.cost_at(0, 0) == diesel::nav::kCostFree, "set-layer: 其它格是自由的");

    // 底图快照要跟着更新：之后 inflate 应从这层重算
    m.inflate(0.10, 0.30, 3.0);
    check(m.cost_at(21, 30) == diesel::nav::kCostLethal, "set-layer: 内切半径内膨胀成致死");

    // 大小不对：什么都不改
    std::vector<uint8_t> bad(10u, diesel::nav::kCostLethal);
    const uint64_t before_bad = m.content_version();
    m.set_layer(bad);
    check(m.content_version() == before_bad, "set-layer: 大小不符被忽略");
    check(m.cost_at(20, 30) == diesel::nav::kCostLethal, "set-layer: 忽略后内容不变");
}

/// 动态障碍要能跟静态墙区分开（`dynamic_cell`）：
/// 区域表 force_open 只许打开静态墙，不许把动态障碍一起抹掉（review P0 后半）。
void test_dynamic_cell_marks_only_dynamic_layer() {
    diesel::nav::Costmap m;
    std::string error;
    check(m.init(100, 60, 0.05, diesel::nav::Vec2{0.0, 0.0}, &error), "dyncell: init");
    for (int iy = 0; iy < 60; ++iy) {
        for (int ix = 0; ix < 100; ++ix) {
            m.set_cost(ix, iy, diesel::nav::kCostFree);
        }
    }
    for (int iy = 0; iy < 60; ++iy) {
        m.set_cost(20, iy, diesel::nav::kCostLethal); // 静态墙
    }
    check(!m.dynamic_cell(20, 30), "dyncell: 静态墙不是动态格");
    diesel::nav::DynamicObstacle obstacle;
    obstacle.center = diesel::nav::Vec2{2.025, 1.525};
    obstacle.radius = 0.1;
    obstacle.stamp_ns = 0;
    m.stamp_obstacles({obstacle});
    int ox = 0;
    int oy = 0;
    m.world_to_grid(diesel::nav::Vec2{2.025, 1.525}, &ox, &oy);
    check(m.dynamic_cell(ox, oy), "dyncell: 障碍所在格是动态格");
    check(!m.dynamic_cell(20, 30), "dyncell: 静态墙仍然不是动态格");
    m.stamp_obstacles({});
    check(!m.dynamic_cell(ox, oy), "dyncell: 清空后回到静态层");
}

/// 障碍过期要用调用方给的时刻（ROS 时钟域）判断，而不是本进程系统时钟。
/// `/clock` 仿真下 header.stamp 是仿真时间，和 system_clock 不是一个域（interfaces#20
/// 对齐里自曝）。
void test_obstacle_expiry_uses_given_now() {
    diesel::nav::Costmap m;
    std::string error;
    check(m.init(100, 60, 0.05, diesel::nav::Vec2{0.0, 0.0}, &error), "clk: init");
    for (int iy = 0; iy < 60; ++iy) {
        for (int ix = 0; ix < 100; ++ix) {
            m.set_cost(ix, iy, diesel::nav::kCostFree);
        }
    }
    int ax = 0;
    int ay = 0;
    m.world_to_grid(diesel::nav::Vec2{2.025, 1.525}, &ax, &ay);
    const int64_t t0 = 1'000'000'000'000LL; // 任意 ROS 时钟时刻（不是系统时钟的 epoch）
    diesel::nav::DynamicObstacle obstacle;
    obstacle.center = diesel::nav::Vec2{2.025, 1.525};
    obstacle.radius = 0.1;
    obstacle.stamp_ns = t0;
    m.stamp_obstacles({obstacle}, t0 + 100'000'000); // 100 ms 前 → 新鲜
    check(m.cost_at(ax, ay) == diesel::nav::kCostLethal, "clk: 新鲜的障碍要盖章");
    m.stamp_obstacles({obstacle}, t0 + 600'000'000); // 600 ms > 默认 TTL 500 ms → 过期
    check(m.cost_at(ax, ay) != diesel::nav::kCostLethal, "clk: 过期障碍不算（按给定时钟）");
}

/// 地图几何要是非有限值：NaN 分辨率能过原来的 `<= 0` 检查（NaN 比较为假），
/// 之后所有 world→grid 换算都成 NaN，引擎每一步都会"看不见墙"。init 必须拒。
void test_init_rejects_non_finite_geometry() {
    diesel::nav::Costmap m;
    std::string error;
    check(!m.init(10, 10, std::nan(""), diesel::nav::Vec2{0.0, 0.0}, &error),
          "init: NaN resolution rejected");
    check(!m.init(10, 10, std::numeric_limits<double>::infinity(), diesel::nav::Vec2{0.0, 0.0},
                  &error),
          "init: inf resolution rejected");
    check(!m.init(10, 10, 0.05, diesel::nav::Vec2{std::nan(""), 0.0}, &error),
          "init: NaN origin.x rejected");
    check(!m.init(10, 10, 0.05, diesel::nav::Vec2{0.0, std::nan("")}, &error),
          "init: NaN origin.y rejected");
    check(m.init(10, 10, 0.05, diesel::nav::Vec2{0.0, 0.0}, &error), "init: normal geometry ok");
}

} // namespace

int main() {
    test_static_layer();
    test_forbidden_polygon();
    test_inflation();
    test_unknown_not_inflated_through();
    test_dynamic_obstacles();
    test_inflate_is_idempotent();
    test_cost_scaling_decays_faster_when_larger();
    test_unknown_contributes_to_inflation();
    test_stale_obstacles_expire();
    test_narrow_polygon_is_rasterized();
    test_bbox_clipping_keeps_edges();
    test_clear_obstacles_keeps_static_inflation();
    test_force_filled_map_clears_obstacles();
    test_layer_write_after_obstacles_clears_stale_cells();
    test_set_layer_bulk_write();
    test_dynamic_cell_marks_only_dynamic_layer();
    test_obstacle_expiry_uses_given_now();
    test_init_rejects_non_finite_geometry();

    if (g_failures == 0) {
        std::printf("ALL TESTS PASSED\n");
        return 0;
    }
    std::printf("%d FAILURE(S)\n", g_failures);
    return 1;
}
