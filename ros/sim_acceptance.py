"""在**真实仿真**里验收 nav_node：地图来自仿真 map_server，位姿来自仿真定位。

仿真这边 lidar 渲染没起来（/livox/lidar 无发布者 → point_lio 没输出 → /odometry 空），
所以用一个中继把 `/diesel/sentry/localization/state` 的位姿转成 /odom；
定位健康另发一份 `/acceptance/state`，好让 D 项能把 pose_valid 翻成 false。
"""

import math
import os
import subprocess
import sys
import time

import rclpy
from diesel_localization_ros.msg import LocalizationState
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

# 手动脚本：跑之前先 colcon build，然后按需改这两个环境变量。
NODE_BIN = os.environ.get(
    "NAV_NODE_BIN", "install/diesel_navigation/lib/diesel_navigation/nav_node"
)
WS_SETUP = os.environ.get("NAV_WS_SETUP", os.path.expanduser("~/ws/install/setup.bash"))
SOURCE = (
    "source /opt/ros/humble/setup.bash && source " + WS_SETUP + " && "
    "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
)

failures = []


def check(name, ok, detail=""):
    print(
        ("PASS  " if ok else "FAIL  ") + name + (("  :: " + detail) if detail else "")
    )
    if not ok:
        failures.append(name)


def level_is_error(level):
    return (level[0] if isinstance(level, (bytes, bytearray)) else level) == 2


def main():
    rclpy.init()
    node = rclpy.create_node("sim_acceptance")

    latched = QoSProfile(depth=1)
    latched.durability = DurabilityPolicy.TRANSIENT_LOCAL
    latched.reliability = ReliabilityPolicy.RELIABLE

    state = {"x": 0.0, "y": 0.0, "valid": True, "have_pose": False}
    map_holder = {"msg": None}
    cmds = []
    statuses = []

    def on_localization(msg):
        state["x"] = msg.pose.pose.position.x
        state["y"] = msg.pose.pose.position.y
        state["valid"] = msg.pose_valid
        state["have_pose"] = True

    def on_map(msg):
        map_holder["msg"] = msg

    node.create_subscription(
        LocalizationState, "/diesel/sentry/localization/state", on_localization, 10
    )
    node.create_subscription(OccupancyGrid, "/map", on_map, latched)
    node.create_subscription(
        Twist,
        "/cmd_vel",
        lambda m: cmds.append(
            (time.monotonic(), abs(m.linear.x) + abs(m.linear.y) + abs(m.angular.z))
        ),
        50,
    )
    node.create_subscription(
        LocalizationState, "/diesel/sentry/localization/state", lambda m: None, 10
    )

    odom_pub = node.create_publisher(Odometry, "/odom", 10)
    accept_state_pub = node.create_publisher(LocalizationState, "/acceptance/state", 10)
    goal_pub = node.create_publisher(PoseStamped, "/goal_pose", 10)

    from diagnostic_msgs.msg import DiagnosticStatus

    node.create_subscription(
        DiagnosticStatus,
        "/nav/status",
        lambda m: statuses.append((time.monotonic(), m.level)),
        latched,
    )

    def pump(seconds, state_valid=True):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if state["have_pose"]:
                odom = Odometry()
                odom.header.frame_id = "odom"
                odom.header.stamp = node.get_clock().now().to_msg()
                odom.pose.pose.position.x = state["x"]
                odom.pose.pose.position.y = state["y"]
                odom.pose.pose.orientation.w = 1.0
                odom_pub.publish(odom)

                st = LocalizationState()
                st.header.frame_id = "map"
                st.header.stamp = node.get_clock().now().to_msg()
                st.pose_valid = state_valid
                st.state = 1 if st.pose_valid else 3
                st.confidence = 1.0 if st.pose_valid else 0.0
                st.reason = "acceptance"
                accept_state_pub.publish(st)
            rclpy.spin_once(node, timeout_sec=0.01)

    # 等仿真把地图/位姿喂上来
    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline and not (
        map_holder["msg"] and state["have_pose"]
    ):
        rclpy.spin_once(node, timeout_sec=0.05)
    if map_holder["msg"] is None or not state["have_pose"]:
        print(
            "仿真没就绪：map={} pose={}".format(
                map_holder["msg"] is not None, state["have_pose"]
            )
        )
        return 1
    grid = map_holder["msg"]
    print(
        "仿真地图：{} x {} @ {:.3f}，当前位姿 ({:.2f}, {:.2f})".format(
            grid.info.width,
            grid.info.height,
            grid.info.resolution,
            state["x"],
            state["y"],
        )
    )

    def free_at(x, y):
        ix = int((x - grid.info.origin.position.x) / grid.info.resolution)
        iy = int((y - grid.info.origin.position.y) / grid.info.resolution)
        if ix < 0 or iy < 0 or ix >= grid.info.width or iy >= grid.info.height:
            return False
        return grid.data[iy * grid.info.width + ix] == 0

    # 仿真的定位因 lidar 没起来是 LOST，位姿不可信：起点改成"地图里带净空的自由格"，
    # 仍用仿真自己发的地图，跨进程走真 DDS。
    def cell_free(ix, iy):
        if ix < 0 or iy < 0 or ix >= grid.info.width or iy >= grid.info.height:
            return False
        return grid.data[iy * grid.info.width + ix] == 0

    def free_world(x, y):
        ix = int((x - grid.info.origin.position.x) / grid.info.resolution)
        iy = int((y - grid.info.origin.position.y) / grid.info.resolution)
        return cell_free(ix, iy)

    def free_disc(x, y, radius):
        for k in range(16):
            angle = k * math.pi / 8.0
            for r in [i * 0.05 for i in range(1, int(radius / 0.05) + 1)]:
                if not free_world(x + math.cos(angle) * r, y + math.sin(angle) * r):
                    return False
        return True

    start = None
    for iy in range(0, grid.info.height, 2):
        for ix in range(0, grid.info.width, 2):
            if not cell_free(ix, iy):
                continue
            x = grid.info.origin.position.x + (ix + 0.5) * grid.info.resolution
            y = grid.info.origin.position.y + (iy + 0.5) * grid.info.resolution
            if free_disc(x, y, 0.40):
                start = (x, y)
                break
        if start is not None:
            break
    if start is None:
        print("地图里找不到带净空的自由格")
        return 1
    state["x"], state["y"] = start
    print("起点（按地图挑）：({:.2f}, {:.2f})".format(*start))

    # 找一个 1.2~2.0 m、同直线全自由的目标
    goal = None
    for k in range(16):
        angle = k * math.pi / 8.0
        best = None
        for step in (1.2, 1.4, 1.6, 1.8, 2.0):
            x = start[0] + math.cos(angle) * step
            y = start[1] + math.sin(angle) * step
            if all(
                free_world(
                    start[0] + math.cos(angle) * s, start[1] + math.sin(angle) * s
                )
                for s in [i * 0.05 for i in range(int(step / 0.05) + 1)]
            ):
                best = (x, y)
        if best is not None:
            goal = best
            break
    if goal is None:
        print("附近找不到可直达的自由点")
        return 1
    print("目标：({:.2f}, {:.2f})".format(*goal))

    # 句柄要活到子进程结束，不能交给 with
    log = open("/tmp/nav_node_sim.log", "w", encoding="utf-8")  # noqa: SIM115
    proc = subprocess.Popen(
        [
            "bash",
            "-c",
            SOURCE + " && exec " + NODE_BIN + " --ros-args "
            "-p localization_state_topic:=/acceptance/state "
            "-p dynamic_obstacles_topic:=/diesel/sentry/localization/dynamic_obstacles "
            "-r odom:=/odom",
        ],
        stdout=log,
        stderr=subprocess.STDOUT,
    )
    try:
        pump(2.0)

        # B：错帧目标被拒
        bad = PoseStamped()
        bad.header.frame_id = "odom"
        bad.header.stamp = node.get_clock().now().to_msg()
        bad.pose.position.x = goal[0]
        bad.pose.position.y = goal[1]
        bad.pose.orientation.w = 1.0
        goal_pub.publish(bad)
        pump(1.0)
        check(
            "B frame_id=odom 的目标被拒（没有运动）",
            not cmds or cmds[-1][1] <= 1e-3,
            "speed=%.3f" % (cmds[-1][1] if cmds else -1),
        )

        # C：map 系目标被接受
        good = PoseStamped()
        good.header.frame_id = "map"
        good.header.stamp = node.get_clock().now().to_msg()
        good.pose.position.x = goal[0]
        good.pose.position.y = goal[1]
        good.pose.orientation.w = 1.0
        mark = len(cmds)
        goal_pub.publish(good)
        pump(2.5)
        check(
            "C frame_id=map 的目标被接受并产生运动",
            any(v > 1e-3 for _, v in cmds[mark:]),
            f"speed={max([v for _, v in cmds[mark:]] or [0.0]):.3f}",
        )

        def send_goal():
            msg = PoseStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.pose.position.x = goal[0]
            msg.pose.position.y = goal[1]
            msg.pose.orientation.w = 1.0
            goal_pub.publish(msg)

        def ensure_moving():
            send_goal()
            pump(1.2)

        # D：pose_valid=false → 停 + 上报
        ensure_moving()
        n_status = len(statuses)
        mark_t = time.monotonic()
        zero_after = None
        last_move = None
        while time.monotonic() - mark_t < 3.0:
            pump(0.02, state_valid=False)
            if cmds and cmds[-1][1] > 1e-3:
                last_move = cmds[-1][0]
            if cmds and cmds[-1][1] <= 1e-3 and last_move is not None:
                zero_after = cmds[-1][0] - last_move
                break
        check(
            "D pose_valid=false 后 ≤300 ms 归零",
            zero_after is not None and zero_after <= 0.30,
            "实测 %.0f ms" % (zero_after * 1000.0) if zero_after else "没有归零",
        )
        pump(0.3, state_valid=False)

        check(
            "D pose_valid=false 有上报",
            any(level_is_error(lv) for _, lv in statuses[n_status:]),
            f"累计 {len(statuses[n_status:])} 条",
        )

        mark = len(cmds)
        pump(1.5, state_valid=True)
        check("D pose_valid=true 后恢复控制", any(v > 1e-3 for _, v in cmds[mark:]))

        # A：断 odom（只停发布，不杀仿真），量归零时间
        ensure_moving()
        n_status_a = len(statuses)
        mark_t = time.monotonic()
        zero_after_a = None
        last_move = None
        while time.monotonic() - mark_t < 3.0:
            rclpy.spin_once(node, timeout_sec=0.01)
            if cmds and cmds[-1][1] > 1e-3:
                last_move = cmds[-1][0]
            if cmds and cmds[-1][1] <= 1e-3 and last_move is not None:
                zero_after_a = cmds[-1][0] - last_move
                break
        check(
            "A 断 odom 后 ≤300 ms 速度归零",
            zero_after_a is not None and zero_after_a <= 0.30,
            "实测 %.0f ms" % (zero_after_a * 1000.0) if zero_after_a else "没有归零",
        )
        check(
            "A 有'位姿失效'上报",
            any(level_is_error(lv) for _, lv in statuses[n_status_a:]),
            f"累计 {len(statuses[n_status_a:])} 条",
        )
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
        log.close()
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
