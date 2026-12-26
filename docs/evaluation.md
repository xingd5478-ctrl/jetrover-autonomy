# JetRover 自主导航评测结果（2026-12-26）

## 环境
- 硬件：JetRover 麦轮底盘 + 2D 激光雷达 `/scan`（G4，12.1 Hz，360°/18m）+ Jetson Nano ROS1 Melodic；
- 地图：`maps/room_20261226.{pgm,yaml}`（640×640 @0.025 m，房间 free 约 6.6×3.5 m）；
- 定位：AMCL（map_server 加载地图，初始位姿 (0.8,0.25,0)，`/amcl_pose` 与 TF 一致）；
- 规划：move_base（GlobalPlanner + **DWA** 局部规划器，`use_teb=false`；DWA 支持倒车，解决窄走廊返程 TEB 原地掉头卡死问题）；
- 激光：`laser_filters` 取前方 ±90° 生成 `/scan_front` 给 move_base 代价地图（AMCL 用 360° `/scan`）；
- 脚本：`launch/{slam_gmapping.launch,nav_minimal_dwa.launch}`、`scripts/{waypoint_patrol.py,teleop_keyboard.py}`。

## 评测协议
固定 4 航点循环（yaw=0°，从起点 (0.8,0.25) 出发并回到起点，总路程约 4.6 m）：
`(1.5,0.30) → (2.6,0.35) → (1.5,0.30) → (0.8,0.25)`
重复 10 次（`waypoint_patrol.py` 记录每段 status/耗时/终点误差）。数据：
`data/nav_eval_run01..10.csv`、`data/nav_eval_summary.json`；
Jetson 原目录 `~/imu_self/autonomy/evals/`。

## 结果（10 次 × 4 航点 = 40 段）

| 指标 | 结果 |
|---|---|
| 目标点成功率 | **38/40 = 95.0%** |
| 完整 4 航点任务成功率 | **8/10 = 80.0%** |
| 成功段耗时 | 均值 12.03 s，中位 12.70 s，最大 20.30 s |
| 成功段终点误差 | 均值 0.150 m，中位 0.161 m，最大 0.180 m（受 xy_goal_tolerance 0.17 m 限制） |

失败记录：run09 与 run10 的第 2 航点 (2.6,0.35) 出现 `Failed to find a valid plan`（recovery 后仍失败），
随后第 3/4 航点恢复正常并完成返程；可能原因为 AMCL 定位漂移/实时障碍物代价地图或规划器偶发失败，
后续可用更稳健的定位/重试策略/恢复行为改进（记录为已知问题）。

## 复现命令
```bash
# Jetson（bringup 已运行）
source /opt/ros/melodic/setup.bash; source ~/ros_ws/devel/setup.bash
MACHINE_TYPE=JetRover_Mecanum roslaunch ~/imu_self/autonomy/nav_minimal_dwa.launch
python3 ~/imu_self/autonomy/waypoint_patrol.py \
  --goals "1.5,0.30,0;2.6,0.35,0;1.5,0.30,0;0.8,0.25,0" \
  --out ~/imu_self/autonomy/evals/nav_eval_run01.csv --timeout 60
```

## 简历要点（可写）
- 用 2D 激光雷达 + AMCL + move_base(DWA) 在自建地图上实现多航点自主导航：
  10 次 4 航点重复实验，目标点成功率 95%（38/40）、完整任务成功率 80%，终点误差 0.15±0.01 m；
- 解决窄走廊 TEB 无法倒车卡死问题（切换 DWA + 前向 ±90° 激光过滤），清理 gmapping/AMCL TF 冲突；
- 全流程脚本化/可复现（建图、定位、航点巡逻、指标统计），数据与图已留存。

## 补充：轨迹记录 + odom 漂移（2026-12-27）

`waypoint_patrol.py` 已增加 `/amcl_pose` 与 `/odom` 轨迹记录（`nav_eval_runNN_traj.csv`）。
- run11（完整 4 航点成功）：AMCL 显示机器人回到 (0.8,0.25)（误差 0.17 m），
  但开环 `/odom` 起点→终点漂移 **0.58 m**（dx≈0, dy=0.58），
  说明 AMCL/激光定位修正了开环积分漂移（4.6 m 回路漂移 0.58 m，约 12.6%）。
- 后续 run12–14 在目标 2 号点 (2.6,0.35) 偶发 `Failed to find a valid plan`/`NO PATH`，
  即使调整 GlobalPlanner（allow_unknown=false, use_grid_path=true）仍出现；
  轨迹显示失败时机器人执行 rotate_recovery 原地旋转、随后飞回成功完成 3/4 航点。
  推断与动态障碍层/AMCL 位姿微弱偏差导致目标附近代价地图瞬时不可达有关，列为 Known Issue。
