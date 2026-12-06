#!/usr/bin/env python3
"""速度链路实测探针 —— 回答"上限提了为什么车没变快"。

用途
    同时记录三个环节的速度，判断瓶颈到底在哪一层：

        /cmd_vel      最终下发（laser_safety 输出，唯一发布者）
        /odom_raw     STM32 回报速度的积分（cartographer 的 odom 输入）
        /safety/reason 安全层限速原因

    对每个量记录峰值、以及"指令 vs 回报"的比值。

怎么读结果
    1) /cmd_vel 峰值远低于配置上限（例如只到 1.4，而 max_vel_x=2.6）
       -> 问题在规划层：TEB 根本没规划出高速。
          看 /cmd_vel 峰值出现的位置，如果只在长直道，说明是刹车距离
          + 弯道在限制它，属于预期行为；如果全程都低，查
          weight_max_vel_x / weight_optimaltime / dt_ref。

    2) /cmd_vel 到了 2.x，但 /odom_raw 稳定卡在 0.5 左右
       -> **底盘固件限幅**（历史上有 MAX_CMD_VX=500mm/s 的说法）。
          ROS 侧再怎么调都无效，必须改 32 侧固件。

    3) /odom_raw / /cmd_vel 比值明显小于 1（例如 0.7）且偶尔波动
       -> 轮子打滑，轮速大于实际位移。
          注意：odom_raw 用的是 STM32 回报速度，若回报的是轮速而非实测速度，
          打滑会直接污染 odom -> cartographer 定位漂移。

    4) 出现 [laser_safety] SWEEP_LIMIT scale=0.xx
       -> 安全层在压速（车体扫掠/制动空间不足）。

用法
    # 终端 A：正常启动
    roslaunch robot_bringup bringup_localization.launch

    # 终端 B：开探针，然后正常发车，跑完 Ctrl-C 看汇总
    source /opt/ros/noetic/setup.bash && source devel/setup.bash
    python3 tools/speed_probe.py

    只看导航段（排除视觉）：
    python3 tools/speed_probe.py --phase nav
    只看视觉段：
    python3 tools/speed_probe.py --phase visual

    --phase 的判定依据是 /race/state 话题里的状态名；
    没有该话题时退化为"按 vy 是否非零"粗略区分。
"""

import argparse
import math
import sys

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String


class Probe:
    def __init__(self, phase):
        self.phase = phase
        self.cmd_peak = 0.0
        self.cmd_peak_vx = 0.0
        self.cmd_peak_vy = 0.0
        self.cmd_peak_wz = 0.0
        self.odom_peak = 0.0
        self.odom_peak_vx = 0.0
        self.odom_peak_wz = 0.0
        self.samples = 0          # 指令与回报都有效的成对样本数
        self.ratio_sum = 0.0
        self.ratio_min = 1e9
        self.ratio_max = -1e9
        self.safety_events = []   # (t, reason, scale)
        self.state = "?"
        self.last_odom = None     # (vx, vy, wz)
        self.cmd_hist = []        # 最近若干条指令，用于取"当前"指令
        self.started = rospy.Time.now()

        rospy.Subscriber('/cmd_vel', Twist, self.on_cmd)
        rospy.Subscriber('/odom_raw', Odometry, self.on_odom)
        rospy.Subscriber('/safety/reason', String, self.on_reason)
        rospy.Subscriber('/race/state', String, self.on_state)

    # ---- 话题回调 ----
    def on_state(self, msg):
        text = (msg.data or '').strip()
        # 状态机可能直接发状态名，也可能带附加信息，取第一个空白前的词
        self.state = text.split()[0] if text else '?'

    def on_reason(self, msg):
        text = (msg.data or '').strip()
        if not text or text == 'OK':
            return
        # 形如：SWEEP_LIMIT scale=0.42 req vx=1.43 vy=0.45 wz=0.00
        reason = text.split()[0]
        scale = float('nan')
        for part in text.split():
            if part.startswith('scale='):
                try:
                    scale = float(part.split('=', 1)[1])
                except ValueError:
                    pass
        self.safety_events.append(((rospy.Time.now() - self.started).to_sec(), reason, scale))

    def active(self):
        if self.phase == 'all':
            return True
        if self.state == '?':
            # 没有状态话题时退化为粗略判断
            return True
        is_visual = self.state in ('VISUAL', 'SEARCHING')
        return is_visual if self.phase == 'visual' else not is_visual

    def on_cmd(self, msg):
        if not self.active():
            return
        vx, vy, wz = msg.linear.x, msg.linear.y, msg.angular.z
        sp = math.hypot(vx, vy)
        self.cmd_peak = max(self.cmd_peak, sp)
        self.cmd_peak_vx = max(self.cmd_peak_vx, abs(vx))
        self.cmd_peak_vy = max(self.cmd_peak_vy, abs(vy))
        self.cmd_peak_wz = max(self.cmd_peak_wz, abs(wz))
        self.cmd_hist.append((rospy.Time.now(), vx, vy, wz))
        if len(self.cmd_hist) > 40:
            self.cmd_hist.pop(0)

    def on_odom(self, msg):
        if not self.active():
            return
        tw = msg.twist.twist
        vx, vy, wz = tw.linear.x, tw.linear.y, tw.angular.z
        sp = math.hypot(vx, vy)
        self.odom_peak = max(self.odom_peak, sp)
        self.odom_peak_vx = max(self.odom_peak_vx, abs(vx))
        self.odom_peak_wz = max(self.odom_peak_wz, abs(wz))
        self.last_odom = (vx, vy, wz)

        # 取紧邻当前时刻的指令做比值（链路延迟 ~0.2s，用 0.35s 窗口内最新一条）
        now = rospy.Time.now()
        cand = None
        for stamp, cvx, cvy, cwz in reversed(self.cmd_hist):
            if (now - stamp).to_sec() <= 0.35:
                cand = (cvx, cvy, cwz)
                break
        if cand is None:
            return
        cmd_sp = math.hypot(cand[0], cand[1])
        # 只统计有意义的速度段，避免起步/停车附近噪声主导
        if cmd_sp < 0.30:
            return
        ratio = sp / cmd_sp
        self.samples += 1
        self.ratio_sum += ratio
        self.ratio_min = min(self.ratio_min, ratio)
        self.ratio_max = max(self.ratio_max, ratio)

    # ---- 汇总 ----
    def report(self):
        print()
        print('=' * 62)
        print(' 速度链路实测汇总   阶段过滤=%s   状态=%s' % (self.phase, self.state))
        print('=' * 62)
        print(' 指令 /cmd_vel   峰值合成 %.2f m/s  (vx %.2f  vy %.2f  wz %.2f rad/s)'
              % (self.cmd_peak, self.cmd_peak_vx, self.cmd_peak_vy, self.cmd_peak_wz))
        print(' 回报 /odom_raw  峰值合成 %.2f m/s  (vx %.2f  wz %.2f rad/s)'
              % (self.odom_peak, self.odom_peak_vx, self.odom_peak_wz))
        if self.samples:
            print(' 回报/指令 比值  平均 %.3f   范围 %.3f ~ %.3f   (样本 %d)'
                  % (self.ratio_sum / self.samples, self.ratio_min,
                     self.ratio_max, self.samples))
        else:
            print(' 回报/指令 比值  样本不足（本次没有超过 0.30 m/s 的稳定行驶段）')
        print()

        # 判定
        if self.cmd_peak > 0.05 and self.odom_peak > 0.05:
            if self.cmd_peak >= 2.0 and self.odom_peak < 0.75 * self.cmd_peak:
                print(' 判定：**底盘侧限幅或严重打滑**')
                print('   指令已到 %.2f，但回报只有 %.2f。' % (self.cmd_peak, self.odom_peak))
                print('   若回报长期稳定卡在 ~0.50 m/s -> 固件 MAX_CMD_VX 限幅，',
                      '需改 32 侧。')
                print('   若回报随指令波动但偏低 -> 轮子打滑 / 电压不足 / 地面太滑。')
            elif self.cmd_peak < 1.2:
                print(' 判定：**规划层没发出高速**（不是底盘问题）')
                print('   /cmd_vel 峰值只有 %.2f。检查 TEB 的 weight_max_vel_x、' % self.cmd_peak)
                print('   weight_optimaltime、dt_ref，以及是否全程太短、弯道太多。')
            else:
                print(' 判定：指令与回报基本一致，底盘跟得上。')
                if self.cmd_peak < 2.0:
                    print('   但峰值 %.2f 仍低于配置 max_vel_x=2.6：' % self.cmd_peak)
                    print('   多为刹车距离/弯道受限（4x5m 场地内 2.6 需 2.25m 净空），')
                    print('   属预期行为；若想在不长直道上也更快，需降低高速权重或缩短前瞻。')

        if self.safety_events:
            print()
            print(' 安全层限速事件 %d 次（前 15 条）：' % len(self.safety_events))
            for t, reason, scale in self.safety_events[:15]:
                print('   t=%6.2fs  %-18s scale=%s' %
                      (t, reason, ('%.2f' % scale) if scale == scale else '?'))
            worst = min((s for _, _, s in self.safety_events if s == s), default=None)
            if worst is not None and worst < 0.95:
                print('   最严一次放行比例 %.2f -> 安全层确实在压速。' % worst)
        else:
            print()
            print(' 安全层限速事件：0 次（全程未被压速）')
        print('=' * 62)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--phase', choices=['all', 'nav', 'visual'], default='all',
                    help='只统计导航段或视觉段')
    ap.add_argument('--period', type=float, default=5.0,
                    help='在线打印间隔（秒），0 关闭')
    args = ap.parse_args(sys.argv[1:])

    rospy.init_node('speed_probe', anonymous=True)
    probe = Probe(args.phase)

    # 必须用 try/finally：Ctrl-C 时 rate.sleep() 会抛 ROSInterruptException，
    # 若只在函数末尾调用 report()，最关键的汇总就永远打不出来。
    try:
        if args.period > 0:
            rate = rospy.Rate(1.0 / args.period)
            while not rospy.is_shutdown():
                rate.sleep()
                rospy.loginfo('[probe] cmd_peak=%.2f odom_peak=%.2f state=%s',
                              probe.cmd_peak, probe.odom_peak, probe.state)
        else:
            rospy.spin()
    except rospy.ROSInterruptException:
        pass
    finally:
        probe.report()


if __name__ == '__main__':
    main()
