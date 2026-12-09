"""补验两条：② 目标时间戳过期拒收；④ 动态障碍真的进了代价图。

跑法（仿真在跑的前提下）：
    source /opt/ros/humble/setup.bash; source ~/ws/install/setup.bash
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    python3 verify_extra.py
"""

import math
import os
import subprocess
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticStatus
from diesel_localization_ros.msg import (
    DynamicObstacle,
    DynamicObstacleArray,
    LocalizationState,
)
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

NODE_BIN = os.environ.get(
    "NAV_NODE_BIN", "install/diesel_navigation/lib/diesel_navigation/nav_node"
)
WS_SETUP = os.environ.get("NAV_WS_SETUP", os.path.expanduser("~/ws/install/setup.bash"))
SOURCE = (
    "source /opt/ros/humble/setup.bash && source " + WS_SETUP + " && "
    "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
)
LOG_PATH = "/tmp/nav_node_extra.log"

failures = []


def check(name, ok, detail=""):
    print(
        ("PASS  " if ok else "FAIL  ") + name + (("  :: " + detail) if detail else "")
    )
    if not ok:
        failures.append(name)


def main():
    rclpy.init()
    node = rclpy.create_node("extra_verify")

    latched = QoSProfile(depth=1)
    latched.durability = DurabilityPolicy.TRANSIENT_LOCAL
    latched.reliability = ReliabilityPolicy.RELIABLE

    holder = {"map": None}
    cmds = []

    node.create_subscription(
        OccupancyGrid, "/map", lambda m: holder.update(map=m), latched
    )
    node.create_subscription(
        Twist,
        "/cmd_vel",
        lambda m: cmds.append(
            (time.monotonic(), abs(m.linear.x) + abs(m.linear.y) + abs(m.angular.z))
        ),
        50,
    )
    node.create_subscription(DiagnosticStatus, "/nav/status", lambda m: None, latched)

    odom_pub = node.create_publisher(Odometry, "/odom", 10)
    state_pub = node.create_publisher(LocalizationState, "/acceptance/state", 10)
    goal_pub = node.create_publisher(PoseStamped, "/goal_pose", 10)
    obstacle_pub = node.create_publisher(DynamicObstacleArray, "/obstacles_verify", 10)

    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline and holder["map"] is None:
        rclpy.spin_once(node, timeout_sec=0.05)
    grid = holder["map"]
    if grid is None:
        print("拿不到 /map：仿真没起")
        return 1
    print(f"地图：{grid.info.width} x {grid.info.height} @ {grid.info.resolution:.3f}")

    def cell(ix, iy):
        if ix < 0 or iy < 0 or ix >= grid.info.width or iy >= grid.info.height:
            return False
        return grid.data[iy * grid.info.width + ix] == 0

    def free(x, y):
        return cell(
            int((x - grid.info.origin.position.x) / grid.info.resolution),
            int((y - grid.info.origin.position.y) / grid.info.resolution),
        )

    def disc(x, y, r):
        for k in range(16):
            a = k * math.pi / 8.0
            for step in [i * 0.05 for i in range(1, int(r / 0.05) + 1)]:
                if not free(x + math.cos(a) * step, y + math.sin(a) * step):
                    return False
        return True

    start = None
    for iy in range(0, grid.info.height, 2):
        for ix in range(0, grid.info.width, 2):
            if not cell(ix, iy):
                continue
            x = grid.info.origin.position.x + (ix + 0.5) * grid.info.resolution
            y = grid.info.origin.position.y + (iy + 0.5) * grid.info.resolution
            if disc(x, y, 0.40):
                start = (x, y)
                break
        if start is not None:
            break
    print("起点：({:.2f}, {:.2f})".format(*start))

    direction = None
    goal = None
    for k in range(16):
        a = k * math.pi / 8.0
        ok = True
        for step in [i * 0.05 for i in range(1, 41)]:
            if not free(start[0] + math.cos(a) * step, start[1] + math.sin(a) * step):
                ok = False
                break
        if ok:
            direction = a
            goal = (start[0] + math.cos(a) * 2.0, start[1] + math.sin(a) * 2.0)
            break
    if goal is None:
        print("找不出 2 m 直路")
        return 1
    print(f"目标：({goal[0]:.2f}, {goal[1]:.2f})  方向 {math.degrees(direction):.0f}°")

    proc = subprocess.Popen(
        [
            "bash",
            "-c",
            SOURCE + " && exec " + NODE_BIN + " --ros-args "
            "-p localization_state_topic:=/acceptance/state "
            "-p dynamic_obstacles_topic:=/obstacles_verify "
            "-r odom:=/odom",
        ],
        # 句柄要活到子进程结束，不能交给 with
        stdout=open(LOG_PATH, "w", encoding="utf-8"),  # noqa: SIM115
        stderr=subprocess.STDOUT,
    )

    def pump(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            odom = Odometry()
            odom.header.frame_id = "odom"
            odom.header.stamp = node.get_clock().now().to_msg()
            odom.pose.pose.position.x = start[0]
            odom.pose.pose.position.y = start[1]
            odom.pose.pose.orientation.w = 1.0
            odom_pub.publish(odom)

            st = LocalizationState()
            st.header.frame_id = "map"
            st.header.stamp = node.get_clock().now().to_msg()
            st.pose_valid = True
            st.state = 1
            st.confidence = 1.0
            st.reason = "extra"
            state_pub.publish(st)
            rclpy.spin_once(node, timeout_sec=0.01)

    def send_goal(x, y, age_s=0.0):
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = rclpy.time.Time(
            seconds=node.get_clock().now().nanoseconds / 1e9 - age_s
        ).to_msg()
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.orientation.w = 1.0
        goal_pub.publish(msg)

    def log_text():
        with open(LOG_PATH, encoding="utf-8", errors="replace") as handle:
            return handle.read()

    try:
        pump(2.0)

        # ---- ② 过期目标 ----
        mark = len(cmds)
        send_goal(goal[0], goal[1], age_s=10.0)
        pump(1.2)
        moved = any(v > 1e-3 for _, v in cmds[mark:])
        check(
            "② 10 秒前的目标被拒（不产生运动）",
            not moved,
            f"speed={max([v for _, v in cmds[mark:]] or [0.0]):.3f}",
        )
        check("② 日志写明'目标过旧'", "目标过旧" in log_text())

        # 反证：同样的点、新鲜时间戳 → 该动
        mark = len(cmds)
        send_goal(goal[0], goal[1], age_s=0.0)
        pump(1.5)
        check(
            "② 反证：新鲜目标被接受并产生运动",
            any(v > 1e-3 for _, v in cmds[mark:]),
            f"speed={max([v for _, v in cmds[mark:]] or [0.0]):.3f}",
        )

        # ---- ④ 动态障碍 ----
        ahead = (
            start[0] + math.cos(direction) * 0.8,
            start[1] + math.sin(direction) * 0.8,
        )
        array = DynamicObstacleArray()
        array.header.frame_id = "map"
        array.header.stamp = node.get_clock().now().to_msg()
        obstacle = DynamicObstacle()
        obstacle.centroid.x = ahead[0]
        obstacle.centroid.y = ahead[1]
        obstacle.size.x = 0.6
        obstacle.size.y = 0.6
        obstacle.size.z = 0.6
        obstacle.point_count = 12
        obstacle.confidence = 0.9
        obstacle.mean_residual_m = 0.05
        array.obstacles = [obstacle]

        mark = len(cmds)
        for _ in range(40):
            obstacle_pub.publish(array)
            pump(0.05)
        time.sleep(0.2)
        pump(1.6)
        text = log_text()
        check("④ 障碍进了节点（日志出现 '障碍 1'）", "障碍 1" in text)
        after = [v for _, v in cmds[mark:]]
        peak = max(after or [0.0])
        low = min(after or [0.0])
        check(
            "④ 障碍真的进了控制（速度显著下降 / 停下）",
            peak > 0.0 and (low <= 0.05 or low <= 0.6 * peak),
            f"窗口内 max={peak:.3f} min={low:.3f}（降幅 {100.0 * (1 - low / peak) if peak else 0:.0f}%）",
        )
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
        node.destroy_node()
        rclpy.shutdown()

    print()
    print(
        "结果：%s"
        % ("全部通过" if not failures else "未通过 -> " + ", ".join(failures))
    )
    return 0 if not failures else 1


if __name__ == "__main__":
    sys.exit(main())
