#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""JetRover 键盘遥控（Jetson 本地运行，直接发 /hiwonder_controller/cmd_vel）。

用法: python3 teleop_keyboard.py
按键（无需回车）:
  w/s : 前进/后退     a/d : 左转/右转
  q/e : 左移/右移（麦轮横移）
  空格: 急停           Ctrl-C: 退出（退出时自动发零速）
速度: 线速度 0.12 m/s, 角速度 0.4 rad/s。
"""
import os
import select
import sys
import termios
import time
import tty

import rospy
from geometry_msgs.msg import Twist

CMD_TOPIC = "/hiwonder_controller/cmd_vel"
V_LIN = 0.12
V_ANG = 0.4


def main():
    rospy.init_node("jetrover_teleop_keyboard", anonymous=True)
    pub = rospy.Publisher(CMD_TOPIC, Twist, queue_size=1)
    t_w = time.time()
    while pub.get_num_connections() == 0 and time.time() - t_w < 5.0:
        time.sleep(0.05)
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    vx = vy = wz = 0.0
    print("teleop: w/s fwd/back, a/d turn, q/e strafe, space=stop, Ctrl-C=quit")
    try:
        tty.setcbreak(fd)
        r = rospy.Rate(20)
        last = time.time()
        while not rospy.is_shutdown():
            dr, _, _ = select.select([sys.stdin], [], [], 0.02)
            if dr:
                c = sys.stdin.read(1)
                if c == "w": vx, vy, wz = V_LIN, 0.0, 0.0
                elif c == "s": vx, vy, wz = -V_LIN, 0.0, 0.0
                elif c == "a": vx, vy, wz = 0.0, 0.0, V_ANG
                elif c == "d": vx, vy, wz = 0.0, 0.0, -V_ANG
                elif c == "q": vx, vy, wz = 0.0, V_LIN, 0.0
                elif c == "e": vx, vy, wz = 0.0, -V_LIN, 0.0
                elif c == " ": vx = vy = wz = 0.0
                elif c == "\x03":
                    break
                last = time.time()
            if time.time() - last > 0.8:
                vx = vy = wz = 0.0
            tw = Twist(); tw.linear.x = vx; tw.linear.y = vy; tw.angular.z = wz
            pub.publish(tw)
            r.sleep()
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        for _ in range(10):
            pub.publish(Twist())
            time.sleep(0.02)
        print("\nstop sent")


if __name__ == "__main__":
    main()
