#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""多航点自主导航（move_base actionlib），记录每段结果/耗时/终点误差。

用法:
  python3 waypoint_patrol.py --goals "2.6,0.35,0;0.5,0.25,0" --out ~/imu_self/autonomy/results/patrol_test.csv
goals 格式: x,y,yaw_deg;x,y,yaw_deg;...
"""
import argparse
import csv
import math
import os
import time

import actionlib
import rospy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal


def yaw_to_quat(yaw_deg):
    y = math.radians(yaw_deg)
    return 0.0, 0.0, math.sin(y / 2.0), math.cos(y / 2.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--goals", required=True)
    ap.add_argument("--out", default=os.path.expanduser("~/imu_self/autonomy/results/patrol.csv"))
    ap.add_argument("--timeout", type=float, default=70.0)
    ap.add_argument("--retries", type=int, default=1, help="每航点失败后重试次数")
    args = ap.parse_args()
    goals = []
    for s in args.goals.split(";"):
        if not s.strip():
            continue
        parts = [float(v) for v in s.split(",")]
        if len(parts) == 2:
            parts.append(0.0)
        goals.append(parts)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)

    rospy.init_node("waypoint_patrol", anonymous=True)
    pose = {"x": None, "y": None, "yaw": None}
    odom = {"x": None, "y": None, "yaw": None}
    traj = []

    def yaw_of(q):
        return math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y),
                                       1 - 2 * (q.y * q.y + q.z * q.z)))

    def on_pose(m):
        p = m.pose.pose.position
        yaw = yaw_of(m.pose.pose.orientation)
        pose.update(x=p.x, y=p.y, yaw=yaw)
        traj.append((time.time(), "amcl", p.x, p.y, yaw))

    def on_odom(m):
        p = m.pose.pose.position
        yaw = yaw_of(m.pose.pose.orientation)
        odom.update(x=p.x, y=p.y, yaw=yaw)
        traj.append((time.time(), "odom", p.x, p.y, yaw))

    rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, on_pose, queue_size=10)
    rospy.Subscriber("/odom", Odometry, on_odom, queue_size=20)
    pub_stop = rospy.Publisher("/hiwonder_controller/cmd_vel", Twist, queue_size=1)
    client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
    print("waiting for move_base action server...")
    if not client.wait_for_server(rospy.Duration(10.0)):
        print("ERROR: move_base server not available")
        return
    print("move_base ready; goals:", goals)
    t_start = time.time()
    odom_start = dict(odom)

    rows = []
    try:
        for k, (gx, gy, gyaw) in enumerate(goals, 1):
            qx, qy, qz, qw = yaw_to_quat(gyaw)
            g = MoveBaseGoal()
            g.target_pose.header.frame_id = "map"
            g.target_pose.header.stamp = rospy.Time.now()
            g.target_pose.pose.position.x = gx
            g.target_pose.pose.position.y = gy
            g.target_pose.pose.orientation.x = qx
            g.target_pose.pose.orientation.y = qy
            g.target_pose.pose.orientation.z = qz
            g.target_pose.pose.orientation.w = qw
            t0 = time.time()
            attempts = 0
            while True:
                attempts += 1
                g.target_pose.header.stamp = rospy.Time.now()
                client.send_goal(g)
                ok = client.wait_for_result(rospy.Duration(args.timeout))
                if not ok:
                    client.cancel_goal()
                    status, text = -1, "timeout"
                else:
                    status = client.get_state()
                    text = client.get_goal_status_text()
                if status == 3 or attempts > args.retries:
                    break
                print("goal %d failed (%s), retry %d/%d" % (k, text, attempts, args.retries))
                time.sleep(1.0)
                client.cancel_all_goals()
                time.sleep(0.5)
            dt = time.time() - t0
            time.sleep(0.5)
            ex = ey = eyaw = float("nan")
            if pose["x"] is not None:
                ex = gx - pose["x"]
                ey = gy - pose["y"]
                eyaw = ((gyaw - pose["yaw"] + 180) % 360) - 180
            row = dict(seq=k, goal_x=gx, goal_y=gy, goal_yaw=gyaw, status=status,
                       text=text, elapsed_s=round(dt, 2),
                       end_x=round(pose["x"], 3) if pose["x"] is not None else "",
                       end_y=round(pose["y"], 3) if pose["y"] is not None else "",
                       end_yaw=round(pose["yaw"], 2) if pose["yaw"] is not None else "",
                       err_x=round(ex, 3), err_y=round(ey, 3),
                       err_xy=round(math.hypot(ex, ey), 3), err_yaw=round(eyaw, 2),
                       attempts=attempts)
            rows.append(row)
            print("goal %d (%+.2f,%+.2f,%+.0f): status=%s text=%s elapsed=%.1fs err_xy=%.2fm"
                  % (k, gx, gy, gyaw, status, text, dt, row["err_xy"]))
    finally:
        try:
            if odom["x"] is not None and odom_start["x"] is not None:
                print("odom drift start->end: dx=%.2f dy=%.2f dist=%.2f m" % (
                    odom["x"] - odom_start["x"], odom["y"] - odom_start["y"],
                    math.hypot(odom["x"] - odom_start["x"], odom["y"] - odom_start["y"])))
            base = os.path.splitext(os.path.abspath(args.out))[0]
            with open(base + "_traj.csv", "w", newline="") as f:
                w = csv.writer(f); w.writerow(["t", "src", "x", "y", "yaw_deg"])
                for row in traj:
                    w.writerow([round(row[0] - t_start, 3), row[1],
                                round(row[2], 4), round(row[3], 4), round(row[4], 2)])
        except Exception:
            pass
        try:
            for _ in range(10):
                pub_stop.publish(Twist())
                time.sleep(0.02)
        except Exception:
            pass
        if rows:
            with open(args.out, "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
                w.writeheader()
                for r in rows:
                    w.writerow(r)
            print("saved ->", args.out)


if __name__ == "__main__":
    main()
