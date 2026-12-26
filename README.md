<div align="center">

<img src="assets/nav_route.png" width="100%" alt="JetRover autonomy replay" />

# JetRover Autonomy

**ROS1 Melodic · Jetson Nano · 2D LiDAR · gmapping → AMCL → move_base / DWA**

[![ROS1](https://img.shields.io/badge/ROS1-Melodic-22314E?style=for-the-badge&logo=ros&logoColor=white)](#)
[![Jetson Nano](https://img.shields.io/badge/Jetson-Nano-76B900?style=for-the-badge&logo=nvidia&logoColor=white)](#)
[![LiDAR](https://img.shields.io/badge/LiDAR-G4%2012.1Hz-38BDF8?style=for-the-badge)](#)
[![AMCL](https://img.shields.io/badge/AMCL-38BDF8?style=for-the-badge)](#)
[![DWA](https://img.shields.io/badge/move__base-DWA-38BDF8?style=for-the-badge)](#)
[![Pages](https://img.shields.io/badge/Live-GitHub%20Pages-22C55E?style=for-the-badge&logo=githubpages&logoColor=white)](https://xingd5478-ctrl.github.io/jetrover-autonomy/)
[![License](https://img.shields.io/badge/License-MIT-22C55E?style=for-the-badge)](#license)

**四航点自主巡检 · 10 次重复实验 · 目标点成功率 95%（38/40）· 完整任务 80%（8/10）**

</div>

> [!NOTE]
> 这个仓库复现的是 **JetRover 麦轮机器人上的 ROS1 自主导航**。  
> 结果来自真实的 Jetson Nano + G4 激光雷达 + 麦轮底盘实验；`/odom` 是无编码器的开环积分，**不是定位真值**。  
> 下方 30 秒 GIF 是 `nav_eval_run11` 的 **数据回放**，不是屏幕录像。

---

## 30 秒演示

<div align="center">
  <img src="assets/nav_demo.gif" width="100%" alt="30s autonomy data replay" />
</div>

- 青色：AMCL 位姿轨迹；
- 橙色：开环 `/odom`（按起点对齐）；
- 运行：`nav_eval_run11`，4 个航点；
- GIF 为 30 秒数据回放，不是相机视频；车载相机片段见 IMU 实验仓库。

---

## 结果

| 指标 | 结果 | 说明 |
|---|---:|---|
| 评估规模 | 10 次 × 4 航点 | `run01–10` |
| 目标点成功率 | **95.0%（38/40）** | `move_base` 目标到达 |
| 完整任务成功率 | **80.0%（8/10）** | 4 个航点全部完成 |
| 成功段耗时 | 均值 **12.03 s**，中位 12.70 s | 单目标段 |
| 成功段终点误差 | 均值 **0.150 m**，中位 0.161 m | AMCL 作为参考 |
| 地图 | 640×640 @ 0.025 m | 房间 free 约 6.6×3.5 m |
| 开环 odom 漂移 | **0.58 m / 4.6 m 回路（约 12.6%）** | `run11`，说明 AMCL 修正了漂移 |

> **重要边界**：终点误差是相对目标坐标、以 AMCL 位姿为参考计算的，没有独立动捕/全站仪真值；`run11` 的 odom 漂移是单次补跑结果，不属于上方 10 次汇总。

---

## 系统链路

```mermaid
flowchart LR
    L["G4 2D LiDAR<br/>12.1 Hz · 360°"] --> SF["/scan_front<br/>laser_filters ±90°"]
    L --> AMCL["AMCL<br/>particle filter"]
    M["map_server<br/>room_20261226"] --> AMCL
    AMCL -->|/amcl_pose| WP["waypoint_patrol.py"]
    O["/odom<br/>open-loop"] --> WP
    WP -->|MoveBaseGoal| MB["move_base<br/>GlobalPlanner + DWA"]
    SF --> MB
    AMCL -->|map→odom| TF["TF tree"]
    O -->|odom→base_link| TF
    MB -->|/cmd_vel| CTRL["hiwonder controller"]
    CTRL --> BASE["JetRover 麦轮底盘"]
```

* `gmapping` 负责建图；`AMCL` 负责定位；`move_base` 负责规划，DWA 做局部避障。
* AMCL 使用 360° `/scan`；代价地图使用前向 ±90° 的 `/scan_front`，减少窄走廊误检。
* `waypoint_patrol.py` 依次发送 4 个 `MoveBaseGoal`，记录每个目标的耗时、终点误差、状态与轨迹。

---

## 工程问题与修复

- **TF 冲突**：gmapping 和 AMCL 同时发布 `/map` 与 `map→odom`，导致 TF 树混乱；改为单一发布源。
- **窄走廊 TEB 卡死**：TEB 在窄走廊内无法完成倒车掉头；切换为 **DWA**（`use_teb=false`）并加入前向 ±90° 的 `/scan_front`。
- **`/odom` 开环漂移**：底盘无编码器，`/odom` 按指令速度积分；AMCL/激光定位修正了约 12.6% 的回路漂移。
- **航点任务健壮性**：`waypoint_patrol.py` 支持超时、每航点重试、`finally` 中连续发零速，避免命令滞留。
- **失败可追踪**：每次目标记录 `status/text/elapsed/end_pose/error/attempts`，并另存 `*_traj.csv`。

---

## 失败案例与已知问题

| 问题 | 证据 | 处理 |
|---|---|---|
| 目标 2 `(2.6, 0.35)` 两次规划失败 | `run09`、`run10`；完整任务 8/10 | 记录为失败；恢复后第 3/4 航点仍能完成 |
| 后续 run 仍偶发 `Failed to find a valid plan` | `run12–14` 的 `nav_eval_summary` 未计入 10 次统计 | 归因于 AMCL 位姿/动态代价地图/规划器偶发失败；列入 known issue |
| TEB 在窄走廊无法倒车 | 调试记录 | 改用 DWA + `/scan_front` |
| 开环 odom 漂移 | `run11` 4.6 m 回路漂移 0.58 m | 用 AMCL/激光修正；不把 odom 当真值 |
| 没有独立位置真值 | 评估协议 | 终点误差以 AMCL 为参考；需要后续动捕/平面标定 |

**不要写“100% 导航成功”**：目标点 38/40，完整任务 8/10。

---

## 复现

### 环境

- Jetson Nano，Ubuntu 18.04 + ROS1 Melodic；
- JetRover 麦轮底盘，`/scan`（G4，12.1 Hz）、`/odom`、`/tf`；
- `hiwonder_navigation`、`gmapping`、`move_base`、`amcl`、`map_server`、`laser_filters`。

### 1. 建图

```bash
source /opt/ros/melodic/setup.bash
roslaunch launch/slam_gmapping.launch
# 另开终端遥控
python3 scripts/teleop_keyboard.py
# 建完后保存地图（仓库已带 map 可跳过）
rosrun map_server map_saver -f maps/room_20261226
```

### 2. 定位 + 导航

```bash
roslaunch launch/nav_minimal_dwa.launch \
  map_file:=$(pwd)/maps/room_20261226.yaml
```

默认初始位姿 `(0.8, 0.25, 0)`；如地图/起点不同，覆盖 `initial_pose_x/y/a` 参数。

### 3. 多航点巡检

```bash
python3 scripts/waypoint_patrol.py \
  --goals "1.5,0.30,0;2.6,0.35,0;1.5,0.30,0;0.8,0.25,0" \
  --out data/nav_eval_run11.csv --timeout 60
```

输出：

- `nav_eval_run11.csv`：每航点状态、耗时、终点误差；
- `nav_eval_run11_traj.csv`：AMCL / odom 轨迹。

### 4. 汇总评估

`data/nav_eval_run01..10.csv` 是 10 次重复实验；`nav_eval_summary.json` 为汇总。  
`run11–19` 是后续补跑/问题复现，不改变 10 次核心统计。

---

## 仓库结构

```text
jetrover-autonomy/
├─ launch/                    # gmapping、AMCL、move_base/DWA
├─ scripts/                   # waypoint_patrol.py、teleop_keyboard.py
├─ maps/                      # room_20261226.pgm/.yaml
├─ data/                      # 10 次评估 + 补跑轨迹
├─ docs/evaluation.md         # 完整评测记录
├─ tools/make_demo.py         # 生成 30 秒数据回放 GIF
├─ assets/                    # 海报、GIF、演示图
└─ README.md
```

---

## 它的边界

- 单层 2D 激光雷达，不是 3D SLAM；
- 地图是静态房间，不是动态人群/开放园区；
- `/odom` 为开环积分，无编码器；
- 终点误差以 AMCL 为参考，**没有独立动捕真值**；
- 只在这台 JetRover 上验证，不代表量产或户外长时可靠性。

---

## 相关项目

- **eBPF 运行时监控**：[xingd5478-ctrl/ebpf-robot-safety](https://github.com/xingd5478-ctrl/ebpf-robot-safety)
- **STM32 六轴 IMU / JetRover 双 IMU 实验**：[xingd5478-ctrl/STM32-MPU6050-System](https://github.com/xingd5478-ctrl/STM32-MPU6050-System)
- **GitHub 主页**：[xingd5478-ctrl](https://github.com/xingd5478-ctrl)

---

## License

MIT. 代码、数据与结果均可复现；问题与限制按原样保留。
