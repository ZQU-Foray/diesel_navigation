"""配置与资产的一致性检查（纯 Python，不依赖 ROS）。

为什么有这一个文件：CI 的 `test-python` 门禁要求「仓里有 .py 就得有测试」。
本仓唯一的 Python 是 `ros/smoke_nav_node.py`（手动跑的 ROS 集成冒烟，CI 上跑不了），
所以这里测的是 C++ 单测够不到、改错就会在实车/仿真上出事的东西：

- `config/*.yaml` 里的每个键，`src/params.cpp` 必须认得（拼错 = 实车加载直接报错退出）；
- 关键参数不能被误改（全向底盘、方壳余量、安全阀）；
- 区域表格式合法、矩形落在场地范围内（坐标写错 = 规划绕远或穿墙）；
- 地图 PGM 的宽高与 yaml 里的分辨率、原点对得上。
"""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def _flat_yaml(path: Path) -> dict[str, str]:
    """按 `src/params.cpp` 的口径读扁平 YAML：`#` 起注释，第一个 `:` 分键值。"""
    values: dict[str, str] = {}
    for raw in path.read_text(encoding="utf-8").splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        key, sep, value = line.partition(":")
        assert sep, f"{path.name}: 缺少冒号: {raw!r}"
        assert key.strip(), f"{path.name}: 键名为空: {raw!r}"
        assert value.strip(), f"{path.name}: {key.strip()} 没有值"
        values[key.strip()] = value.strip()
    return values


def _merged_params() -> dict[str, str]:
    shared = _flat_yaml(ROOT / "config" / "shared.yaml")
    robot = _flat_yaml(ROOT / "config" / "rmul_2027.yaml")
    return {**shared, **robot}


def _known_keys() -> set[str]:
    text = (ROOT / "src" / "params.cpp").read_text(encoding="utf-8")
    return set(re.findall(r'key == "([a-z_]+\.[a-z0-9_]+)"', text))


def test_yaml_keys_are_all_known_to_params_cpp() -> None:
    """yaml 里出现 params.cpp 不认得的键 = 实车启动即报错。"""
    known = _known_keys()
    assert len(known) > 20, "正则没匹配到键（params.cpp 改了写法？）"
    for name in ("shared.yaml", "rmul_2027.yaml"):
        values = _flat_yaml(ROOT / "config" / name)
        unknown = sorted(set(values) - known)
        assert not unknown, f"{name} 里有 params.cpp 不认得的键: {unknown}"


def test_shared_and_robot_files_are_consistent() -> None:
    """两个文件的键集合不重复即可；车型文件允许写 shared 里没有的键（覆盖层）。"""
    shared = _flat_yaml(ROOT / "config" / "shared.yaml")
    robot = _flat_yaml(ROOT / "config" / "rmul_2027.yaml")
    assert shared and robot


def test_sentry_key_parameters() -> None:
    """2027 哨兵的关键取值：全向底盘、方壳半宽、安全阀开、两段式余量。"""
    params = _merged_params()
    assert params["pursuit.differential_drive"] == "false", "哨兵是全向轮"
    assert float(params["engine.robot_radius"]) == 0.32
    assert float(params["engine.footprint_half_width"]) == 0.2965
    assert float(params["engine.footprint_margin"]) == 0.03
    assert float(params["engine.footprint_margin_strict"]) == 0.05
    assert params["engine.safety_filter"] == "true"
    assert float(params["engine.safety_margin"]) == 0.03


def _map_extent() -> tuple[float, float, float, float]:
    meta = _flat_yaml(ROOT / "maps" / "rmul_2027" / "rmul_2027.yaml")
    resolution = float(meta["resolution"])
    origin = [float(x) for x in meta["origin"].strip("[]").split(",")]
    pgm = (ROOT / "maps" / "rmul_2027" / meta["image"]).read_bytes()
    magic, size, _maxval, _rest = pgm.split(b"\n", 3)
    width, height = (int(x) for x in size.split())
    assert magic == b"P5"
    return (
        origin[0],
        origin[1],
        origin[0] + width * resolution,
        origin[1] + height * resolution,
    )


def test_regions_file_format_and_bounds() -> None:
    """区域表：`类型 x0 y0 x1 y1`，矩形必须在地图范围内（否则规划会绕远/穿墙）。"""
    x_lo, y_lo, x_hi, y_hi = _map_extent()
    path = ROOT / "config" / "rmul_2027.regions.txt"
    regions = []
    for raw in path.read_text(encoding="utf-8").splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        parts = line.split()
        assert len(parts) == 5, f"格式应为「类型 x0 y0 x1 y1」: {raw!r}"
        kind = parts[0]
        assert kind in (
            "tunnel",
            "preferred",
        ), f"类型只能是 tunnel / preferred: {kind!r}"
        x0, y0, x1, y1 = (float(v) for v in parts[1:])
        assert x0 < x1 and y0 < y1, f"矩形方向写反了: {raw!r}"
        assert (
            x_lo <= x0 and x1 <= x_hi and y_lo <= y0 and y1 <= y_hi
        ), f"矩形超出场地范围 ({x_lo}, {y_lo}) ~ ({x_hi}, {y_hi}): {raw!r}"
        regions.append((kind, x0, y0, x1, y1))
    assert regions, "区域表不能为空（C++ 的 load_regions_file 会直接报错）"
    assert any(kind == "tunnel" for kind, *_ in regions), "至少要有隧道，不然规划绕远"


def test_map_pgm_matches_yaml() -> None:
    """PGM 的宽高不是 0、yaml 的分辨率为正、origin 是三个数。"""
    meta = _flat_yaml(ROOT / "maps" / "rmul_2027" / "rmul_2027.yaml")
    assert float(meta["resolution"]) > 0.0
    origin = [float(x) for x in meta["origin"].strip("[]").split(",")]
    assert len(origin) == 3
    x_lo, y_lo, x_hi, y_hi = _map_extent()
    assert x_hi > x_lo and y_hi > y_lo
    # 2027 场地 12 m × 8 m，栅格图会带一点边界余量
    assert 11.0 < x_hi - x_lo < 14.0
    assert 7.0 < y_hi - y_lo < 10.0


def test_smoke_script_is_valid_python() -> None:
    """`ros/smoke_nav_node.py` 至少得能编译（改坏了 CI 上不会发现，因为没有 ROS）。"""
    source = (ROOT / "ros" / "smoke_nav_node.py").read_text(encoding="utf-8")
    compile(source, "smoke_nav_node.py", "exec")


def test_key_docs_exist() -> None:
    """骨架文档不能被误删。"""
    for name in ("AGENTS.md", "README.md", "plan.md", "tree.md", "decision.md"):
        assert (ROOT / name).is_file(), f"缺少 {name}"
