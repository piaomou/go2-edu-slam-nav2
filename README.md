# Unitree Go2 EDU 自主建图与导航项目总结

> 基于 **ROS 2 Humble + Slam Toolbox + AMCL + Nav2** 在 **Unitree Go2 EDU** 四足机器人实机上完成的「SLAM 建图 → 地图保存 → 粒子滤波定位 → 自主路径规划与平滑导航」全链路落地项目。

---

## 1. 项目简介

本项目面向室内复杂走廊场景（实测场景为「日」字形长直走廊 + 大厅），打通了宇树 Go2 EDU 机载激光雷达/运动控制接口与 ROS 2 导航栈之间的完整数据与控制链路。在复现开源基础框架的同时，针对**实机通信链路、机载服务冲突、长走廊 SLAM 闭环拉弯、四足机器人 Nav2 侧移（螃蟹步）与转向不对称**等核心工程问题完成了定位与参数级调优，最终在实机上实现高质量建图与车头朝前、转弯流畅的自主点到点导航。

### 核心成果
- ✅ **实机通信与驱动打通**：Win11 + WSL2（Ubuntu 22.04 桥接模式）通过网线直连 Go2 EDU（RTT ≈ 0.5 ms），完整接收 3D 雷达点云、里程计位姿、高层运动状态与底层关节/IMU 数据。
- ✅ **高精度 2D SLAM 建图**：解决长直重复特征走廊的误闭环与地图拉弯问题，生成横平竖直的「日」字走廊栅格地图（分辨率 `0.05 m/pixel`，已附在 `maps/my_map.yaml` & `maps/my_map.pgm`）。
- ✅ **AMCL + Nav2 自主导航**：跑通地图加载、2D 初始位姿估计、全局/局部代价地图与路径规划、`/cmd_vel` 到宇树高层运动 API 桥接。
- ✅ **四足自然步态与平滑转向调优**：消除 DWB 默认全向参数引发的侧身横移和左右转向不对称问题，实现「直行车头朝前、拐弯平滑流畅、准确到达目标点」。

### 实机建图效果对比（调优前 vs 调优后）

| 调优前（长直走廊误闭环，右侧走廊整体拉弯） | 调优后（`HuberLoss` + 闭环阈值收紧，四边笔直无重影） |
| :---: | :---: |
| ![调优前建图效果](assets/slam_before_tuning.jpg) | ![调优后建图效果](assets/slam_after_tuning.jpg) |

---

## 2. 仓库目录结构与系统架构

```text
.
├── assets/                                              # 实机建图调优前后效果图
│   ├── slam_before_tuning.jpg
│   └── slam_after_tuning.jpg
├── maps/                                                # 实机采集保存的「日」字走廊地图
│   ├── my_map.yaml
│   └── my_map.pgm
└── src/                                                 # ROS 2 Humble 功能包源码（7 个包）
    ├── base/
    │   ├── go2_core/                                    # 总启动 launch、EKF 配置与 RViz2 配置
    │   ├── go2_driver/                                  # 宇树 DDS 驱动：/odom、/imu、/joint_states、TF
    │   └── go2_twist_bridge/                            # /cmd_vel → /api/sport/request 桥接
    ├── go2_description/                                 # Go2 URDF 与 3D 网格模型
    ├── go2_perception/                                  # 点云累积 + PointCloud2 → /scan
    ├── go2_slam/                                        # Slam Toolbox 配置（已调优 mapper_params_online_async.yaml）
    └── go2_navigation2/                                 # Nav2 + AMCL 启动与配置（已调优 nav2_params.yaml）
```

```mermaid
flowchart LR
    subgraph Go2["Unitree Go2 EDU (192.168.123.18)"]
        L1["4D LiDAR L1\n/utlidar/cloud\n/utlidar/robot_pose"]
        State["Sport & Low State\n/lf/sportmodestate\n/lf/lowstate"]
        Sport["Unitree Sport API\n/api/sport/request"]
    end

    subgraph WSL2["Host PC · WSL2 Ubuntu 22.04 + ROS 2 Humble (192.168.123.17)"]
        Driver["go2_driver\n/odom /tf /joint_states /imu"]
        EKF["robot_localization\nEKF 融合"]
        Perc["go2_perception\n点云累积 → /scan"]
        SLAM["go2_slam\nslam_toolbox → /map"]
        Nav["go2_navigation2\nmap_server + AMCL + Nav2\n→ /cmd_vel"]
        Bridge["go2_twist_bridge\nTwist → Sport Request"]
    end

    L1 --> Driver
    State --> Driver
    Driver --> EKF
    L1 --> Perc
    Perc --> SLAM
    Perc --> Nav
    EKF --> SLAM
    EKF --> Nav
    Nav --> Bridge
    Bridge --> Sport
```

### 运行环境与工作空间布局

| 项目 | 配置 |
|---|---|
| 机器人平台 | Unitree Go2 EDU（固定 IP `192.168.123.18`，网线直连 `ROS_DOMAIN_ID=0`） |
| 开发主机 | Windows 11 + WSL2（Ubuntu 22.04，桥接网卡 `eth0` `192.168.123.17`） |
| ROS 2 与中间件 | ROS 2 Humble + Eclipse CycloneDDS（`rmw_cyclonedds_cpp`） |
| 可视化方案 | RViz2（VcXsrv X11 转发） |
| 宇树 SDK 空间 | `~/unitree_ros2-master`（提供 `unitree_api`、`unitree_go`、`unitree_hg`） |
| 导航主工作空间 | `~/go2-nav2-amcl`（7 个功能包：`go2_core`、`go2_description`、`go2_driver`、`go2_perception`、`go2_slam`、`go2_navigation2`、`go2_twist_bridge`） |
| 环境加载脚本 | `~/go2_env.sh` |
| 自建地图落盘 | `~/go2_maps/my_map.yaml` + `~/go2_maps/my_map.pgm`（318 KB） |

---

## 3. 核心工程问题排查与调优记录（项目亮点）

### 3.1 机载残留服务冲突排查与无损隔离
- **问题现象**：接入狗的 ROS 2 网络后，发现 `/odom`、`/tf`、`/bt_navigator`、`/controller_server` 及 `/cmd_vel_sport_bridge`（`enable_motion:=true`）已被占用，直接启动本地导航会导致双栈抢占 TF 与运动控制权限。
- **定位方法**：通过 `ros2 node list` 与机载 `systemctl list-units` 排查，定位到机载第三方巡检服务 `go2-patrol-sensors.service` 和 `go2-patrol-web.service`，同时识别出必须保留的无线桥接服务 `go2-ddsrouter.service` / `go2_ddsrouter.service`。
- **解决措施**：采用可逆的 `sudo systemctl stop go2-patrol-web.service go2-patrol-sensors.service` 临时释放控制与坐标通道，不修改系统自启配置，测试结束可随时恢复。

### 3.2 无线 DDS QoS 不兼容定位与网线直连切换
- **问题现象**：早期通过无线 WiFi（`ROS_DOMAIN_ID=1`）连接时，虽然 `ros2 topic hz` 能测到 `/utlidar/cloud`（~13 Hz）和 `/utlidar/robot_pose`（~12 Hz），但 RViz2 报错 `Global Status: Error`，Go2 模型缺腿、`/joint_states`、`/odom` 和 `/scan` 均无输出。
- **根因分析**：机载 `go2-ddsrouter` 转发至无线域的话题发布 QoS 为 `BEST_EFFORT`，而 `go2_driver` 默认以 `RELIABLE` 订阅，触发 DDS QoS 不兼容导致订阅端零帧接收。
- **解决措施**：切换至网线直连（`ROS_DOMAIN_ID=0`，延迟 0.5 ms），通过 `ros2 topic info -v` 验证四个核心原生话题均提供 `RELIABLE` 发布者，模型关节、点云转 2D 激光与里程计立即恢复正常。

### 3.3 长直「日」字走廊 SLAM 闭环拉弯调优
- **问题现象**：首次建图前半段清晰，但绕「日」字走廊回到起点触发闭环时，右侧长直走廊被整体拉斜约 10°~15°。
- **根因分析**：原 `mapper_params_online_async.yaml` 闭环响应阈值过低（`0.35`）、搜索范围过大（`5.0 m / 8.0 m`）、未启用鲁棒核函数（`None`）且丢弃了一半扫描帧（`throttle_scans: 2`），导致重复墙面走廊误闭环并强行扭曲图优化结果。
- **关键调参**（`src/go2_slam/config/mapper_params_online_async.yaml`，原文件备份为 `.bak`）：

| 参数 | 原值 | 调优值 | 作用 |
|---|---:|---:|---|
| `ceres_loss_function` | `None` | `HuberLoss` | 抑制单条异常闭环约束，防止整段走廊被强行拉弯 |
| `throttle_scans` | `2` | `1` | 网线带宽充裕，使用全部扫描帧提升匹配连续性 |
| `loop_match_minimum_response_coarse` | `0.35` | `0.55` | 提高粗闭环门槛，过滤重复走廊误匹配 |
| `loop_match_minimum_response_fine` | `0.35` | `0.60` | 提高精闭环门槛，保证闭环置信度 |
| `loop_search_maximum_distance` | `5.0` | `3.0` | 收紧闭环搜索半径 |
| `loop_search_space_dimension` | `8.0` | `4.0` | 缩小搜索窗口，避免错位走廊吸附 |
| `minimum_travel_distance / heading` | `0.15 / 0.20` | `0.25 / 0.25` | 减少直道冗余位姿节点抖动 |
| `link_match_minimum_response_fine` | `0.10` | `0.25` | 提高相邻帧匹配质量 |
| `distance / angle_variance_penalty` | `0.5 / 1.0` | `0.8 / 1.5` | 增强对机载雷达里程计与直墙姿态的约束 |

- **实机效果**：重跑建图后，「日」字走廊四边笔直、90° 拐角清晰无重影。

### 3.4 Nav2 步态与转向调优（消除侧身螃蟹步）
- **问题现象**：首次 Nav2 导航虽能到达目标，但机器狗行进和拐弯时习惯侧身横移，且左右转向手感不一致。
- **根因分析**：原 `nav2_params.yaml` 中 DWB 控制器横向速度放开过大且不对称（`min_vel_y: -0.2`，`max_vel_y: 1.3`，`vy_samples: 8`），`velocity_smoother` 转向限速不对称（`+2.0` vs `-1.0`），且 `PathAlign.forward_point_distance` 仅 `0.1 m`（对 ~0.7 m 长的四足机器人过短，不足以驱动狗头对准路径）。
- **关键调参**（`src/go2_navigation2/config/nav2_params.yaml`，原文件备份为 `.bak`）：

| 参数 | 原值 | 调优值 | 作用 |
|---|---:|---:|---|
| `min_vel_y / max_vel_y` | `-0.2 / 1.3` | `0.0 / 0.0` | 禁止横向螃蟹步，强制车头朝前走 |
| `vy_samples` | `8` | `1` | 聚焦前向与转向轨迹采样 |
| `max_vel_x / max_vel_theta` | `2.0 / 2.0` | `0.55 / 1.2` | 贴合室内安全线速度与平稳转向角速度 |
| `vtheta_samples` | `15` | `20` | 提高角速度采样密度，拐弯更顺滑 |
| `PathAlign.scale` | `32.0` | `40.0` | 增强车头与全局路径方向的一致性 |
| `PathAlign / GoalAlign.forward_point_distance` | `0.1` | `0.35` | 按 Go2 机身尺寸延长前瞻对齐点 |
| `velocity_smoother.max_velocity` | `[2.0, 1.3, 2.0]` | `[0.6, 0.0, 1.2]` | 平滑限幅且屏蔽横向速度 |
| `velocity_smoother.min_velocity` | `[0.0, -0.3, -1.0]` | `[0.0, 0.0, -1.2]` | 修复左右转向限速不对称问题 |
| `velocity_smoother.feedback` | `OPEN_LOOP` | `OPEN_LOOP`（保留） | 适配 `/odom` 无 twist 反馈，避免半步即停 |

- **实机效果**：直行车头稳定朝前，拐弯过渡自然流畅，能准确抵达目标点并平稳停稳。

---

## 4. 快速部署与标准操作流程（SOP）

### 4.0 克隆与编译（Ubuntu 22.04 + ROS 2 Humble）
```bash
# 1. 安装依赖（已提前装好 unitree_ros2）
sudo apt update && sudo apt install -y \
  ros-humble-robot-localization ros-humble-slam-toolbox \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-nav2-map-server \
  ros-humble-xacro ros-humble-teleop-twist-keyboard python3-empy

# 2. 在本仓库根目录编译（自带 src/，不要嵌套多层 src）
source ~/unitree_ros2/setup.sh
colcon build
source install/setup.bash
```

### 4.1 链路检查
```bash
ping -c 3 192.168.123.18
source ~/go2_env.sh
export ROS_DOMAIN_ID=0
ros2 topic list | grep -E 'utlidar|sportmodestate|lowstate'
```

### 4.2 建图与存图
```bash
# 终端 1：启动驱动、点云转激光、EKF、Slam Toolbox 与 RViz2
source ~/go2_env.sh
export ROS_DOMAIN_ID=0
ros2 launch go2_core go2_start.launch.py

# 终端 2（或使用实体遥控器慢速遛狗，约 0.3 m/s，经典模式步态）
source ~/go2_env.sh
export ROS_DOMAIN_ID=0
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 终端 3（保持终端 1 运行时存图）
source ~/go2_env.sh
export ROS_DOMAIN_ID=0
ros2 run nav2_map_server map_saver_cli -f ~/go2_maps/my_map
```

### 4.3 加载地图自主导航
```bash
# 先 Ctrl+C 关闭建图终端，再启动导航（也可直接指向本仓库 maps/my_map.yaml）
source ~/go2_env.sh
export ROS_DOMAIN_ID=0
ros2 launch go2_navigation2 go2_nav2.launch.py map:=$HOME/go2_maps/my_map.yaml
```
1. 等待 RViz2 加载地图且 Nav2 lifecycle 节点进入 `active`。
2. 使用 **`2D Pose Estimate`** 标定初始位姿，确认 `/scan` 激光点与黑墙重合。
3. 清空狗周围 2 m、手备遥控器急停，使用 **`Nav2 Goal`** 下发目标点。

---

## 5. 后续可扩展方向

1. **无线脱缆自主导航**：将 `go2_driver` 与 `go2_perception` 的订阅 QoS 改为 `rclcpp::SensorDataQoS()`（兼容 `BEST_EFFORT`），即可通过 WiFi `ROS_DOMAIN_ID=1` 脱离网线运行全套建图与导航。
2. **多点自动巡航**：基于 Nav2 `waypoint_follower` 或 Python Simple Commander 实现多目标点循环巡检。
3. **动态避障与窄通道优化**：按实际障碍物与门框宽度细调 `local_costmap` / `global_costmap` 的 `robot_radius`、`inflation_radius` 与 `BaseObstacle.scale`。
4. **3D SLAM 升级**：基于 Go2 L1 4D 雷达接入 FAST-LIO2 / LIO-SAM，拓展至起伏地形与更大尺度场景。

---

## 6. 参考与致谢

- 开源上游项目：[FishPlusDragon/unitree-go2-slam-toolbox](https://github.com/FishPlusDragon/unitree-go2-slam-toolbox)
- Nav2 扩展参考：[rbgyhjn/go2-nav2-amcl](https://github.com/rbgyhjn/go2-nav2-amcl)
- 宇树官方 ROS 2 SDK：[unitreerobotics/unitree_ros2](https://github.com/unitreerobotics/unitree_ros2)
