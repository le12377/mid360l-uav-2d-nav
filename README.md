# Mid-360L 三维转二维无人机室内自主导航

基于 **Livox Mid-360L + FAST-LIO2 + Cartographer 2D + move_base + PX4 OFFBOARD** 的小型四旋翼室内无 GPS 自主导航开源实现。

核心思路：**三维感知、二维决策**——FAST-LIO2 解算三维位姿（含 Z 轴定高）直供飞控 EKF2；配准点云按高度切片为二维激光 `/scan`，由 Cartographer 2D 建图定位、move_base（Dijkstra + DWA）规划速度，再经桥接脚本转为 PX4 OFFBOARD 指令飞行。

> **测试平台**：Ubuntu 20.04 + ROS1 Noetic · Orange Pi 5 Max（RK3588）· MicoAir743 V1（PX4 1.13.3）· Livox Mid-360L · 350 mm 轴距四旋翼（约 1.5 kg）

---

## 系统流程

```mermaid
flowchart LR
    L["Mid-360L<br/>10Hz点云 + 200Hz IMU"] --> D["livox_ros_driver2<br/>/livox/lidar"]
    D --> F["FAST-LIO2<br/>laserMapping"]
    F -->|"/Odometry"| M["lidar_to_mavros<br/>/mavros/vision_pose/pose"]
    M --> E["PX4 EKF2<br/>定位 + Z轴定高"]
    F -->|"/cloud_registered_body"| S["pointcloud_to_laserscan<br/>-0.1~0.4m 切片 → /scan"]
    S --> C["Cartographer 2D<br/>0.10m 栅格 → /map"]
    C --> N["move_base<br/>Dijkstra + DWA → /cmd_vel"]
    N --> B["nav_fly.py / 925.py<br/>速度旋转 + Z轴P控 + 锁Yaw"]
    B -->|"/mavros/setpoint_raw/local"| P["PX4 OFFBOARD"]
```

---

## 仓库结构

| 路径 | 说明 |
|---|---|
| `src/lidar_to_mavros.cpp` | FAST-LIO2 `/Odometry` → `/mavros/vision_pose/pose` 位姿转发节点 |
| `launch/lidar_to_mavros.launch` | 总入口：MAVROS + Livox 驱动 + FAST-LIO2 + 位姿转发 |
| `launch/mapping_mid360.launch` | FAST-LIO2 轻量化启动配置（适配 RK3588） |
| `launch/point_to_scan.launch` | 三维点云转二维 `/scan` 切片节点 |
| `launch/livox_test.launch` | Cartographer 2D 建图定位 + 静态 TF |
| `launch/move_base.launch` | move_base 全局/局部规划启动入口 |
| `config/livox/` | 上游 `MID360l_config.json` / `MID360s_config.json` 网络配置模板 |
| `config/fast_lio/mid360.yaml` | 上游 FAST-LIO2 Mid-360 参数配置 |
| `config/cartographer/livox_test.lua` | Cartographer 2D 纯激光匹配参数（0.10 m 栅格） |
| `config/move_base/*.yaml` | 代价地图、Dijkstra 全局规划、DWA 局部规划参数 |
| `config/waypoints/point.txt` | 航点表（格式：`x y z hover_sec`） |
| `scripts/one_target_nav.py` | 单目标点导航测试脚本（发送单个目标点至 `move_base`） |
| `scripts/nav_fly.py` | **多航点纯导航桥接节点**（不依赖视觉/舵机，开箱即飞） |
| `scripts/925.py` | 完整任务主控（航点扫描 + 视觉对准 + 舵机投放 + H 标降落） |
| `scripts/raceeye.py` | RK3588 三核 NPU YOLOv8 实时检测节点 |
| `firmware/MicoAir743_PX4_1.13.3.px4` | 微空 MicoAir743 V1 实测 PX4 1.13.3 飞控固件（QGC 自定义刷入） |
| `firmware/pico_servo_main.py` | 树莓派 Pico 360° 舵机控制固件（MicroPython） |
| `models/116.rknn` | 五类靶标 YOLOv8 INT8 量化模型（640×640） |
| `firmware/tools/deb/` | 机载辅助 `.deb`（Clash Verge / NoMachine）隔离存放与一键安装脚本 |
| `firmware/tools/qgc/` | QGroundControl v4.2.6 AppImage 下载与一键启动脚本（含 `qgc.txt`） |

---

## 复现流程

### 1. 克隆依赖包与编译

所有依赖仓库及对应 ROS1 Noetic 分支如下（按顺序克隆到你的工作空间）：

| 模块 | 仓库地址 | ROS1 分支 / 说明 |
|---|---|---|
| **Livox-SDK2** | `https://github.com/Livox-SDK/Livox-SDK2.git` | `master`（C++ 底层库，需先 `cmake && make install`） |
| **livox_ros_driver2** | `https://github.com/Livox-SDK/livox_ros_driver2.git` | `master`（使用 `./build.sh ROS1` 编译） |
| **FAST-LIO2** | `https://github.com/hku-mars/FAST_LIO.git` | `main`（必须带 `--recursive` 拉取 `ikd-Tree`） |
| **lidar_to_mavros（本仓）** | `https://github.com/le12377/mid360l-uav-2d-nav.git` | `main`（克隆为 `lidar_to_mavros`） |
| **pointcloud_to_laserscan** | `https://github.com/ros-perception/pointcloud_to_laserscan.git` | **`lunar-devel`**（默认分支为 ROS2，务必指定分支） |
| **move_base（navigation）** | `https://github.com/ros-planning/navigation.git` | `noetic-devel` |
| **Cartographer（核心 + ROS）** | `https://github.com/cartographer-project/cartographer.git`<br>`https://github.com/cartographer-project/cartographer_ros.git` | `master`（推荐独立工作空间用 `catkin_make_isolated` 编译） |

**① 编译安装 Livox-SDK2（非 ROS 包，独立目录）：**

```bash
git clone https://github.com/Livox-SDK/Livox-SDK2.git
cd Livox-SDK2 && mkdir build && cd build
cmake .. && make -j$(nproc) && sudo make install
```

**② 克隆核心 ROS1 功能包到你的工作空间 `src/`：**

```bash
cd <your_catkin_ws>/src

# 雷达驱动 + FAST-LIO2 + 本仓（lidar_to_mavros）
git clone https://github.com/Livox-SDK/livox_ros_driver2.git
git clone --recursive https://github.com/hku-mars/FAST_LIO.git
git clone https://github.com/le12377/mid360l-uav-2d-nav.git lidar_to_mavros

# 点云切片 + move_base（也可直接 apt 安装二进制包）
git clone -b lunar-devel https://github.com/ros-perception/pointcloud_to_laserscan.git
git clone -b noetic-devel https://github.com/ros-planning/navigation.git

# FAST_LIO 官方默认依赖旧版 livox_ros_driver，接入 livox_ros_driver2 前需替换包名
cd FAST_LIO
sed -i 's/livox_ros_driver/livox_ros_driver2/g' CMakeLists.txt package.xml src/preprocess.h src/preprocess.cpp src/laserMapping.cpp

# 先编 livox_ros_driver2（ROS1 专用脚本，会同步编译同工作空间全部包）
cd ../livox_ros_driver2 && ./build.sh ROS1
cd <your_catkin_ws> && source devel/setup.bash
```

**③ 克隆并编译 Cartographer（与 MAVROS）：**

```bash
# Cartographer 源码编译（Ubuntu 20.04 无二进制 apt 包，需单独工作空间编译）
mkdir -p <carto_ws>/src && cd <carto_ws>/src
git clone https://github.com/cartographer-project/cartographer.git
git clone https://github.com/cartographer-project/cartographer_ros.git
sed -i '/libabsl-dev/d' cartographer/package.xml
cd <carto_ws> && bash src/cartographer/scripts/install_abseil.sh
catkin_make_isolated --install --use-ninja -DPYTHON_EXECUTABLE=/usr/bin/python3
source install_isolated/setup.bash

# MAVROS 及地理坐标数据集（首次必须运行 GeographicLib 脚本，否则 MAVROS 启动报错）
sudo apt install ros-noetic-mavros ros-noetic-mavros-extras
wget https://raw.githubusercontent.com/mavlink/mavros/master/mavros/scripts/install_geographiclib_datasets.sh
chmod u+x install_geographiclib_datasets.sh
sudo ./install_geographiclib_datasets.sh

# 可选：切片与 move_base 也可直接用 apt 安装二进制包（Cartographer 仍需源码编译）
# sudo apt install ros-noetic-pointcloud-to-laserscan ros-noetic-navigation
```

> 机载端远程调试（NoMachine）与网络代理（Clash Verge）见隔离目录 [firmware/tools/deb/README.md](firmware/tools/deb/README.md)（`sudo dpkg -i xxx.deb` 安装，`sudo dpkg -r <包名>` 卸载）。

### 2. 配置雷达网络与飞控参数

**雷达网络（UDP 直连）**：

1. 将机载网口设为静态 IP（例如 `192.168.1.5/24`）；雷达出厂默认 IP 为 **`192.168.1.1XX`**（`XX` 为雷达机身序列号后两位）。
2. 将 `config/livox/MID360l_config.json`（旧版驱动用 `MID360s_config.json`）中 `lidar_configs[].ip` 改为你的实际雷达 IP（`192.168.1.1XX`），`host_ip` 改为机载网口 IP，然后覆盖到 `livox_ros_driver2/config/` 下。
3. Mid-360L **默认不响应 ICMP `ping`**，连通性以 `/livox/lidar` 是否有数据为准。

**PX4 固件与 QGC 参数调试（PX4 v1.13.3）**：

Ubuntu 地面站可通过 `firmware/tools/qgc/qgc.txt` 或一键脚本启动 QGroundControl（v4.2.6 AppImage，需清空 `LD_LIBRARY_PATH` 避免与 ROS Qt 库冲突）：

```bash
# 详见 firmware/tools/qgc/qgc.txt，或直接运行自动下载并启动：
chmod +x firmware/tools/qgc/run_qgc.sh && ./firmware/tools/qgc/run_qgc.sh
```

USB 连接飞控后在 **QGroundControl（QGC）** 中操作：
1. （可选）进入 `Vehicle Setup → Firmware`，勾选 `Advanced settings → Custom firmware file`，刷入 `firmware/MicoAir743_PX4_1.13.3.px4`。
2. 进入 `Vehicle Setup → Parameters`，逐项搜索并设置以下参数，改完后点击右上角 `Tools → Reboot Vehicle` 重启生效：

| 参数名 | 实测设定值 | 说明 |
|---|---|---|
| `EKF2_AID_MASK` | **`24`** | 位掩码 `8 + 16`：仅启用 **外部视觉位置（bit 3=8）+ 外部视觉偏航（bit 4=16）**，不勾选 GPS |
| `EKF2_HGT_MODE` | **`3`**（Vision） | 以三维雷达 Z 轴高度为主高度源，气压计仅作备份 |
| `EKF2_MAG_TYPE` | **`5`**（None） | 室内关闭磁罗盘融合，避免钢结构与电调磁场干扰 |
| `EKF2_EV_DELAY` | `0` | 外部视觉时间戳延迟补偿（ms，按实测链路微调） |
| `COM_OBS_AVOID` | **`1`** | 开启避障开关 |
| `COM_OF_LOSS_T` | **`2.0`** | OFFBOARD 指令中断 2 s 自动触发失控保护（悬停/缓降） |
| `MPC_TILTMAX_AIR` | **`25.0`** | 最大飞行倾角限制 25° |
| `MPC_Z_VEL_MAX_UP` | **`2.0`** | 最大爬升速度 2 m/s |
| `MPC_XY_VEL_MAX` | **`1.5`** | 自主飞行最大水平速度 1.5 m/s |

### 3. 启动三维定位并接入飞控

```bash
roslaunch lidar_to_mavros lidar_to_mavros.launch
# 如使用旧版 livox_ros_driver2，可切换为：
# roslaunch lidar_to_mavros lidar_to_mavros.launch lidar_launch:=msg_MID360s.launch
```

另开终端检查话题频率：

```bash
rostopic hz /livox/lidar                # ~10 Hz
rostopic hz /livox/imu                  # ~200 Hz
rostopic hz /Odometry                   # ~10 Hz
rostopic hz /mavros/vision_pose/pose    # ~30 Hz
```

手持或推行在场地缓走一圈建立先验点云，确认 `/mavros/local_position/pose` 收敛且高度稳定。

### 4. 启动 3D→2D 切片、Cartographer 2D 与 move_base

按顺序在独立终端启动：

```bash
# ① 三维点云切片（/cloud_registered_body → /scan，机体系 -0.1~0.4 m）
roslaunch lidar_to_mavros point_to_scan.launch

# ② Cartographer 2D 建图与定位（纯激光匹配，0.10 m 栅格）
roslaunch lidar_to_mavros livox_test.launch

# ③ move_base 路径规划（Dijkstra 全局 + DWA 局部，角速度锁 0）
roslaunch lidar_to_mavros move_base.launch
```

确认 `/scan`（10 Hz）和 `/map` 正常输出后，即可在 RViz 用 `2D Nav Goal` 测试 `/cmd_vel` 输出。

### 5. 启动飞控桥接执行自主飞行

> **安全提示**：首次调试务必按「台架 → 系留 → 空载 → 满载」推进，遥控器随时保持可一键切回手动接管状态。

**模式 A：纯航点自主导航（推荐先跑通）**

编辑 `config/waypoints/point.txt` 后运行：

```bash
rosrun lidar_to_mavros nav_fly.py --takeoff-z 1.2
```

桥接逻辑：以 `MoveBaseAction` 发送目标，巡航期使用 `type_mask = 2503`（机体系 `/cmd_vel` 旋转至局部系 + Z 轴 P 控 + **绝对偏航锁定**防漂移），到达后切 `type_mask = 2552` 悬停，全程结束后切 `AUTO.LAND`。

**模式 B：完整视觉识别 + 舵机投放任务（可选）**

1. 将 `firmware/pico_servo_main.py` 作为 `main.py` 烧录至树莓派 Pico 并通过 USB 连接机载板；
2. 分别启动视觉与任务主控：

```bash
rosrun lidar_to_mavros raceeye.py
rosrun lidar_to_mavros 925.py
```

---

## 关键参数速查

- **切片高度带**（`launch/point_to_scan.launch`）：`min_height: -0.1`、`max_height: 0.4`（以雷达为原点的机体系，随机体升降；输入必须为 FAST-LIO2 配准后的 `/cloud_registered_body`）。
- **TF 树衔接**：`map → camera_init`（静态）+ `camera_init → body`（FAST-LIO2 动态发布）；`move_base` 代价地图 `robot_base_frame` 为 `body`，局部代价地图 `global_frame` 为 `camera_init`（5×5 m、0.01 m 分辨率）。
- **全局规划切换**：`config/move_base/global_planner_params.yaml` 中 `use_dijkstra: True`，改为 `False` 即切换 A*。
- **偏航锁定**：DWA `max_vel_theta / min_vel_theta` 均设为 `0.0`，偏航由桥接节点通过 `PositionTarget.yaw = locked_yaw`（`type_mask = 2503`）统一锁死。

---

## 实测结果（8 m × 8 m 室内场地）

| 指标 | 实测表现 |
|---|---|
| 水平定位误差 | < 5 cm |
| 激光 Z 轴定高 | ±3 cm（气压计模式 ±8 cm） |
| 穿门通过率 | 2/2，最小侧向余量 28 cm |
| RKNN YOLOv8 推理 | mAP@0.5 = 0.921，三核 NPU 24–26 fps（延迟 ~60 ms） |
| 视觉修正投放 | 3/3，落点偏差 ≤ 0.35 m |
| 自主降落 / 单架次 | 偏差 ≤ 10 cm / 约 6.5 min |

---

## 常见报错速查

| 现象 | 处理方式 |
|---|---|
| `ping` 雷达 IP 不通 | Mid-360L 默认不回 ICMP，直接看 `rostopic hz /livox/lidar` |
| FAST-LIO2 无点云输入 | 确认驱动使用 `msg_MID360l.launch`（`xfer_format=1`），勿用 `rviz_*.launch`（`0`） |
| 切片 `/scan` 有重影 | 确认 `cloud_in` 映射为 `/cloud_registered_body` 且 `mid360.yaml` 开启 `scan_bodyframe_pub_en: true` |
| `move_base` 报找不到 `body` 帧 | 先确认 FAST-LIO2 正常运行并发布 `camera_init → body` TF |
| 巡航中机头缓慢偏航 | 保持 `type_mask = 2503`（锁绝对偏航角），不要改回 `1479`（偏航角速率） |
| 电机加油门机载板重启 | 动力电池（6S）与控制电池（2S）分开供电，只共地、不共正极 |

---

## 致谢

- [Livox-SDK/livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) · [hku-mars/FAST_LIO](https://github.com/hku-mars/FAST_LIO) · [cartographer_ros](https://github.com/cartographer-project/cartographer_ros) · [ros-planning/navigation](https://github.com/ros-planning/navigation) · [MAVROS](https://github.com/mavlink/mavros)
