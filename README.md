# car01 — 激光导航 + 蓝色靶标视觉停车 麦轮小车

基于 **ROS Noetic** 的麦克纳姆轮比赛小车工作空间。整体流程为：用 Cartographer 预先建图并标记预备点（B 点），比赛时纯定位 + `move_base`(TEB) 自主导航到 B 点附近，再由视觉伺服识别蓝色靶标、结合激光拟合墙面，对中并停到指定距离。

- **硬件**：树莓派 4B、STM32 麦轮底盘（串口 `/dev/ttyUSB0` 115200，无 IMU）、2D 激光雷达、USB 摄像头（320×240 MJPEG 15 fps）、2.4G 手柄（R1 使能）
- **软件**：Ubuntu 20.04、ROS Noetic、Cartographer ROS（独立 `carto_ws`）、C++ / Python

---

## 目录结构

```
car01/
├── go.sh                       # 比赛一键起跑（直接调用 C++ 客户端，约 0.38 s）
├── src/
│   ├── robot_bringup/          # 硬件驱动、手柄、速度仲裁、激光安全层、起跑客户端、建图/地图资产工具、总入口 launch
│   ├── Lidar_ROS1_Driver/      # 2D 激光雷达驱动（包名 lidar，输出 /scan）
│   ├── robot_slam/             # Cartographer 建图/纯定位配置（mapping.lua / localization.lua）与地图资产
│   ├── navigation/             # move_base + TEB 局部规划器及代价地图参数
│   ├── vision_control/         # 蓝色靶标检测 + 视觉伺服（含墙面拟合几何库与单元测试）
│   ├── decision/               # 比赛状态机 race_state_machine
│   └── simulation/             # URDF（SolidWorks 导出）、RViz / Gazebo 显示
├── tools/                      # 实车诊断脚本（速度链探针、起跑延迟测量）
├── deploy/                     # systemd 开机自启、Windows 远程可视化脚本、审计记录
├── CHANGELOG.md                # 主更新日志（P1 ~ P63 调参/修复记录）
├── ZCODE_CHANGELOG.md / wincodexchangelog.md / PROGRESS.md   # 其他协作者日志与交接进度
└── WORKSPACE_README*.md        # 历史架构设计文档（早期方案，部分已与当前实现不同）
```

---

## 系统架构

### 速度控制链（统一安全出口）

所有速度来源都要经过**仲裁器**和**激光安全层**，`/cmd_vel` 只能由 `laser_safety_node` 发布。

```mermaid
flowchart LR
    joy["joy_node /joy"] --> teleop["joy_repeat_node"]
    teleop -->|/cmd_vel_raw| arb
    joy -->|"R1 使能 / 失联判定"| arb
    mb["move_base (TEB)"] -->|/cmd_vel_nav| sm
    vs["visual_servo_node"] -->|/cmd_vel_vision_stamped| sm
    sm["race_state_machine"] -->|"/cmd_vel_auto (TwistStamped)"| arb
    arb["cmd_vel_arbiter_node"] -->|/cmd_vel_requested| safety
    scan["lidar /scan"] --> safety
    safety["laser_safety_node"] -->|/cmd_vel| stm32["stm32_bridge"]
    stm32 -->|/odom_raw| carto["cartographer_node"]
```

- **cmd_vel_arbiter_node**：人工优先。按住 R1 时手柄接管，自动速度被屏蔽；手柄或自动源超时会锁止。发布 `/control/ready`、`/control/manual_active`、`/control/reason`，提供 `/control/stop`、`/control/reset` 服务。
- **laser_safety_node**：按车体矩形 footprint（0.35 × 0.22 m，余量 0.025 m）和雷达点云，只抑制朝向障碍物的速度分量并做减速限幅；发布 `/safety/ready`、`/safety/reason`。
- **stm32_bridge**：把速度下发到 STM32，并把轮速解析为 `/odom_raw` 里程计（不发布 TF）。启动时延迟 5 s，掉线自动重启。
- 关闭安全层时（`enable_laser_safety:=false`，建图和开机自启使用），`/cmd_vel_requested` 会通过 relay 直接转发给底盘。

### 定位与导航

| 节点 | 说明 |
| --- | --- |
| `cartographer_node`（纯定位） | 加载冻结的 `map/map.pbstream`，融合 `/scan` + `/odom_raw`，发布 `map → odom` TF |
| `cartographer_occupancy_grid_node` | 输出 `/map`（定位时 0.05 m，建图时 0.02 m） |
| `initial_pose_loader.py` | 检查定位轨迹状态，发布 `/localization/ready` |
| `waypoints_saver.py` | 从当前 active 地图 bundle 读取预备点，以 latched 方式发布 `/vision_start_point`；建图时按手柄 B 键记录该点 |
| `move_base` | 全局规划 + TEB 全向局部规划，里程计使用 `odom_raw`，输出 `/cmd_vel_nav` |

### 视觉

| 节点 | 输入 → 输出 | 说明 |
| --- | --- | --- |
| `blue_detector_node` | `/usb_cam/image_raw` → `/vision/target`（Vector3Stamped）、`/rgb/blue_target_debug_img` | HSV 阈值 + 形态学提取蓝色矩形；带目标跟踪 ROI、远距离小目标检测、画面顶部干扰过滤。另保留旧接口 `/blue_target` |
| `visual_servo_node` | `/vision/target` + `/scan` + TF → `/cmd_vel_vision_stamped`、`/visual_servo/status` | 用雷达 RANSAC 拟合前方墙面，先横移对中并把车头转正，再接近到 `standoff_distance`（launch 中默认 0.45 m）。状态有 WAITING / TRACKING / ALIGNED / REACHED / LOST / FAULT |

视觉接口、参数和安全约束的详细说明见 [src/vision_control/README.md](src/vision_control/README.md)。

### 比赛状态机（`decision/race_state_machine`）

```mermaid
stateDiagram-v2
    [*] --> WAIT_READY
    WAIT_READY --> NAVIGATING: "7 项就绪 + auto_start 或 /race/start"
    NAVIGATING --> VISUAL: "距 B 点 ≤ 1.0 m 且蓝色目标稳定"
    NAVIGATING --> SEARCHING: "到达 B 点"
    SEARCHING --> VISUAL: "目标连续稳定 0.4 s"
    VISUAL --> SEARCHING: "目标丢失（宽限期后重搜）"
    VISUAL --> FINISHED: "REACHED 持续 0.8 s / 超时但已在停车区间"
    NAVIGATING --> FAULT: "goal 超时或失败"
    SEARCHING --> FAULT: "时间、角度、次数达到上限"
    FAULT --> VISUAL: "视觉恢复稳定（自愈）"
    WAIT_READY --> PAUSED: "人工接管（任意状态均会进入）"
    PAUSED --> WAIT_READY: "/race/resume"
```

- **就绪检查（7 项）**：预备点、`/control/ready`、`/safety/ready`、`/localization/ready`、`/scan` 新鲜、`map → base_link` TF、move_base action。任何一项未就绪都会持续发零速，并打印 `WAITING: <REASON>`。
- **SEARCHING**：原地旋转扫描（0.5 rad/s，最多约一圈或 35 s，最多重搜 5 次）。
- 运行时服务：`/race/start`、`/race/pause`、`/race/resume`、`/race/reset`；当前状态发布在 `/race/state`。
- 参数集中在 [src/decision/launch/race.launch](src/decision/launch/race.launch)。

---

## 编译

```bash
source /opt/ros/noetic/setup.bash
source ~/carto_ws/install_isolated/setup.bash     # Cartographer 独立工作空间
cd ~/car01
catkin_make
source devel/setup.bash
```

主要依赖：`cartographer_ros`、`move_base`、`teb_local_planner`、`costmap_2d`、`usb_cam`、`joy`、`serial`、`cv_bridge`、`image_transport`、`tf2_ros`、`topic_tools`、`joint_state_publisher`、`robot_state_publisher`、OpenCV。

---

## 使用方法

### 1. 建图并标记 B 点

推荐使用受控建图脚本。按 Ctrl+C 结束时，脚本会依次锁止控制、让 Cartographer 完成最终优化，再原子提交地图 bundle：

```bash
bash src/robot_bringup/nodes/mapping_session.sh
```

- 内部调用 `bringup_mapping.launch`：硬件 + 手柄 + Cartographer 建图，关闭安全层和摄像头；`auto_save_map.py` 每 5 s 保存一次快照。
- 开到视觉预备点后按手柄 **B 键**记录 B 点。
- 地图和预备点按 `map_id` 绑定成资产组，存放在 `src/robot_slam/map/bundles/`，由 `asset_bundle.py` 原子写入。**不要手工编辑**这个目录。

### 2. 比赛：两段式启动（推荐）

```bash
# 第一段：预热。所有节点启动，车保持静止，直到打印 ARMED
roslaunch robot_bringup bringup_armed.launch
#   [race] ARMED: all ready, robot holding still.

# 第二段：计时开始时，在另一个终端起跑（任选一种）
bash go.sh                                   # 最快，约 0.38 s
roslaunch robot_bringup bringup_go.launch    # 约 3~4 s（roslaunch 自身开销）
rosservice call /race/start "{}"
```

起跑失败时车不会动，并会打印原因，例如 `NO_WAYPOINT`、`LOCALIZATION_NOT_READY`、`TF_MAP_BASE_LINK_STALE`、`SAFETY_NOT_READY`、`SCAN_STALE`。预热期间按了 R1 会进入 PAUSED，用 `rosservice call /race/resume "{}"` 恢复。

### 3. 其他入口

| 命令 | 用途 |
| --- | --- |
| `roslaunch robot_bringup bringup_localization.launch` | 一键启动完整比赛链路，就绪后自动起跑（`auto_start:=true`） |
| `roslaunch navigation auto_race.launch` | 同上，可额外指定 `active_file` |
| `roslaunch navigation nav_test.launch` | 只测导航：定位 + move_base，不含视觉和状态机 |
| `roslaunch robot_bringup bringup.launch` | 硬件、雷达、摄像头、TF、手柄、仲裁、安全层（排查用） |
| `roslaunch robot_bringup stm32.launch` | 只启动 STM32 桥 + 手柄，用于调试底盘 |
| `roslaunch vision_control vision_debug.launch` | 视觉调试，默认只做检测（`run_servo:=true` 开启伺服） |
| `roslaunch simulation display.launch` | 在 RViz 中查看 URDF 模型 |

### 4. 开机自启

`deploy/bringup_auto.service` 开机运行 `bringup_auto.launch`（硬件 + 手柄遥控，不开安全层）：

```bash
sudo cp ~/car01/deploy/bringup_auto.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now bringup_auto.service
```

---

## 调试与测试

- `tools/speed_probe.py`：同时记录 `/cmd_vel`、`/odom_raw`、`/safety/reason`，用来定位速度瓶颈在哪一层。
- `tools/measure_start_latency.py`：分段测量从起跑到车动的端到端延迟。
- `deploy/wincodex_visualization/`：在 Windows 上远程查看地图、相机和模型的脚本（见其中的 `WINDOWS_USAGE.md`）。
- 测试代码：`vision_control/test/`（墙面几何、wall park 的 gtest 和 rostest 接口测试）、`decision/test/test_race_fake.py`、`robot_bringup/test/test_safety_isolated.py`、`robot_bringup/tests/test_asset_bundle.py`。隔离测试应使用私有 ROS master，不连接实体驱动。

---

## 开发约定

1. **`/cmd_vel` 只有 `laser_safety_node` 一个发布者。** 新的自动速度源必须发布 `/cmd_vel_auto`（`geometry_msgs/TwistStamped`，`header.stamp` 为生成时刻），经仲裁器和安全层下发，禁止直接发 `/cmd_vel` 或 `/cmd_vel_raw`。
2. 地图和预备点资产只能通过 `robot_bringup/nodes/asset_bundle.py` 的接口读写。
3. 修改 `src/` 下的功能包前，先阅读 `CHANGELOG.md`、`ZCODE_CHANGELOG.md`、`wincodexchangelog.md`，避免回退已有修复（协作规则见 `.github/copilot-instructions.md`）。
