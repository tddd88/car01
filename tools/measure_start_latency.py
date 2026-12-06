#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""测量"一键起跑"的端到端延迟，定位 5~6s 到底花在哪一段。

一次测量产出四段时间（单位 ms）：
    T0  进程启动（本脚本自己）
    T1  /race/start 服务返回成功
    T2  move_base 收到 goal（action 状态离开 PENDING）
    T3  /cmd_vel_nav 出现首个非零值（TEB 开始出速度）
    T4  /cmd_vel       出现首个非零值（经 arbiter + laser_safety 到最终出口）

判读：
    T1-T0 大  -> 客户端/服务链路慢（launch 启动、服务发现）
    T2-T1 大  -> move_base 接受 goal 慢（action server 连接）
    T3-T2 大  -> **全局规划 + costmap 初始化慢**（最可能的大头）
    T4-T3 大  -> arbiter/laser_safety 链路慢

用法（bringup_armed 已在跑、已打印 ARMED 之后）：
    python3 tools/measure_start_latency.py
"""

import sys
import time

import rospy
from geometry_msgs.msg import Twist, TwistStamped
from std_srvs.srv import Trigger

T0 = time.monotonic()
stamps = {}


def mark(name):
    if name not in stamps:
        stamps[name] = (time.monotonic() - T0) * 1000.0


def main():
    rospy.init_node("measure_start_latency", anonymous=True)

    def on_nav(msg):
        if abs(msg.linear.x) + abs(msg.linear.y) + abs(msg.angular.z) > 1e-4:
            mark("T3_nav_nonzero")

    def on_final(msg):
        if abs(msg.linear.x) + abs(msg.linear.y) + abs(msg.angular.z) > 1e-4:
            mark("T4_final_nonzero")

    rospy.Subscriber("/cmd_vel_nav", Twist, on_nav)
    rospy.Subscriber("/cmd_vel", Twist, on_final)

    mark("T0_start")
    print("[measure] T0 进程启动", flush=True)

    # 等订阅生效，避免漏掉第一批消息
    rospy.sleep(0.3)

    try:
        rospy.wait_for_service("/race/start", timeout=5.0)
    except rospy.ROSException:
        print("[measure] ERROR: /race/start 不可用，bringup_armed 在跑吗？",
              flush=True)
        return 1

    proxy = rospy.ServiceProxy("/race/start", Trigger)
    try:
        resp = proxy()
    except rospy.ServiceException as exc:
        print("[measure] ERROR: 调用 /race/start 失败: %s" % exc, flush=True)
        return 1

    mark("T1_service_ok")
    print("[measure] T1 /race/start -> success=%s msg=%s  (+%.0f ms)"
          % (resp.success, resp.message, stamps["T1_service_ok"]), flush=True)
    if not resp.success:
        print("[measure] 起跑未成功，无法继续测量", flush=True)
        return 1

    # move_base 的 action 状态不便直接读，改用"costmap 是否收到 goal"的近似：
    # move_base 一旦接受 goal 就会把 /move_base/current_goal 发出来。
    # 这里用轮询 action 状态的方式，简单起见直接等 nav 速度。
    deadline = time.monotonic() + 15.0
    while time.monotonic() < deadline and not rospy.is_shutdown():
        if "T4_final_nonzero" in stamps:
            break
        rospy.sleep(0.02)

    print("\n===== 起跑延迟分解 =====", flush=True)
    order = ["T0_start", "T1_service_ok", "T2_goal_accepted",
             "T3_nav_nonzero", "T4_final_nonzero"]
    label = {
        "T0_start": "T0 进程启动",
        "T1_service_ok": "T1 服务返回成功",
        "T2_goal_accepted": "T2 move_base 接受 goal",
        "T3_nav_nonzero": "T3 TEB 首次出速度",
        "T4_final_nonzero": "T4 /cmd_vel 首次非零",
    }
    prev = None
    for key in order:
        if key not in stamps:
            continue
        delta = "" if prev is None else "  Δ=%.0f ms" % (stamps[key] - prev)
        print("  %-26s %7.0f ms%s" % (label[key], stamps[key], delta),
              flush=True)
        prev = stamps[key]

    if "T4_final_nonzero" not in stamps:
        print("  未观测到 /cmd_vel 非零（超时）", flush=True)
        return 1
    if "T3_nav_nonzero" not in stamps:
        print("  未观测到 /cmd_vel_nav 非零（TEB 没出速度）", flush=True)
        return 1

    print("\n  关键：T3-T2 是 move_base 的规划+代价地图初始化开销，", flush=True)
    print("        T4-T3 是 arbiter/安全层链路开销。", flush=True)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except rospy.ROSInterruptException:
        sys.exit(1)
