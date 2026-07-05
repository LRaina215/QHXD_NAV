# QHXD_NAV

QHXD_NAV 是 **QHXD 机器人系统的附属导航功能包**。主 QHXD 工程负责 C 板通信、
后端与机器人业务；本仓库负责 RK3588 上从 MID360 感知、Point-LIO 前端里程计，
到二维建图、定位、路径规划和底盘速度指令输出的完整 ROS 2 导航链路。

本仓库面向当前哨兵机器人实机配置，不是通用 Nav2 示例。雷达网络参数、传感器
外参、地图、底盘尺寸和控制器参数均应按实际机器人复核后使用。

## 功能与边界

```text
Livox MID360 (点云 + IMU)
  -> Point-LIO
  -> odom -> base_link + 去畸变点云
  -> pointcloud_to_laserscan
  -> /scan
  -> slam_toolbox（建图）或 map_server + AMCL（定位）
  -> Nav2 + Omni PID Pursuit
  -> /cmd_vel
  -> QHXD/standard_robot_pp_ros2
  -> C 板底盘
```

QHXD_NAV 包含：

- Livox MID360 ROS 2 驱动与 Livox SDK；
- 北极熊 Humble 版本 Point-LIO 前端里程计；
- Point-LIO 到现有二维导航坐标系、里程计和点云话题的接口；
- `slam_toolbox` 建图参数、已保存地图及 RViz 配置；
- AMCL、Nav2、实时障碍层和全向 PID Pursuit 控制参数；
- 六个导航前置进程的 tmux 分屏启动脚本。

QHXD_NAV 不包含：

- C 板固件和上下位机协议实现；
- QHXD 后端、云端网关和公网前端；
- 机器人开机时由 QHXD 启动的 C 板通信服务。

导航运行时必须同时部署 QHXD，并使用其
`standard_robot_pp_ros2_pointlio.yaml`：保留 C 板通信和 IMU，关闭 C 板发布的
`/odom` 与 `odom -> base_link`，由 Point-LIO 成为唯一前端里程计。

## 工作区结构

```text
livox_ws/
├── config/                 # Point-LIO、LaserScan 与 slam_toolbox 参数
├── launch/                 # MID360 与 Point-LIO 接口启动文件
├── maps/                   # 定位使用的 yaml/pgm 地图
├── rviz/                   # 建图、定位和导航 RViz 配置
├── scripts/                # 前置进程 tmux 分屏启动脚本
└── src/
    ├── Livox-SDK2/
    ├── livox_ros_driver2/
    ├── point_lio/
    ├── loam_interface/
    ├── sensor_scan_generation/
    ├── pb_omni_pid_pursuit_controller/
    ├── rk3588_navigation/
    └── navigation_web_bridge/
```

第三方源码随仓库一起保存，确保当前 RK3588 实机版本可复现。Point-LIO、北极熊
接口与控制器的固定来源提交记录位于对应源码目录和本文后续章节。`build/`、
`install/`、`log/`、Point-LIO 点云输出和 slam_toolbox 位姿图均由 `.gitignore`
排除；用于部署定位的 `maps/*.yaml` 与 `maps/*.pgm` 保持版本管理。

当前第三方源码基线：

| 组件 | 上游仓库 | 基线提交 | 本项目说明 |
| --- | --- | --- | --- |
| Livox-SDK2 | `Livox-SDK/Livox-SDK2` | `f5d9375` | RK3588 本地编译 |
| livox_ros_driver2 | `Livox-SDK/livox_ros_driver2` | `13eb05e` | MID360 地址与输出格式按实机配置 |
| Point-LIO | `SMBU-PolarBear-Robotics-Team/point_lio` | `e85e795` | ROS 2 Humble 前端里程计 |
| Point-LIO 导航接口 | `SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav` | `12aadbb` | 仅保留所需接口包 |
| Omni PID Pursuit | `SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav` | `0b95c80` | 当前 Nav2 路径跟踪器 |

## 环境与编译

- Ubuntu 22.04 / ROS 2 Humble
- RK3588（ARM64）
- Livox MID360
- 已安装仓库中各 ROS 包声明的系统依赖

在一个全新终端中编译：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash

rosdep install --from-paths ~/livox_ws/src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

海康 MVS SDK 可能向 `LD_LIBRARY_PATH` 注入旧版 `libusb`，因此编译和启动导航前
都必须先执行 `unset LD_LIBRARY_PATH`。完整启动顺序、停止方法、验收命令和故障
排查见下一节。

## 完整启动与停止手册

本节是唯一建议直接照着执行的运行手册。每个代码块都可以在一个全新终端中
独立复制执行，不依赖其他代码块中的 `cd`、`unset` 或 `source`。后续章节用于
解释原理、参数和验收记录。

### 模式关系

前端终端 1--6 在建图和导航时都必须运行。终端 7 按任务二选一：

```text
建图：前端 1--6 + slam_toolbox
定位：前端 1--6 + localization.launch.py
导航：前端 1--6 + localization.launch.py + navigation.launch.py
```

`slam_toolbox` 与 `localization.launch.py` 不能同时运行，因为二者都会发布
`map -> odom`。

### C 板通信：正常停止

优先在运行 C 板通信的终端按 `Ctrl+C`。当前固件存在已知 USB CDC 问题：通信
节点一旦停止，再次启动前必须重插 USB 或重新上电 C 板。

如果原终端已经丢失，使用以下完整兜底命令：

```bash
cd ~/QHXD
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/QHXD/install/setup.bash

launch_pid=$(pgrep -f '^/usr/bin/python3 /opt/ros/humble/bin/ros2 launch standard_robot_pp_ros2 ' | head -n 1)
if [ -n "$launch_pid" ]; then
  kill -INT "$launch_pid"
fi

sleep 2

node_pid=$(pgrep -f '/standard_robot_pp_ros2_node ' | head -n 1)
if [ -n "$node_pid" ]; then
  kill -TERM "$node_pid"
fi

sleep 1
ps -eo pid,ppid,cmd | grep standard_robot_pp_ros2 | grep -v grep || true
```

最后一条命令无输出才表示通信节点已停止。不要使用带 respawn 的 launch 做导航
调试，否则节点退出后会自动重启并继续占用串口。

如果看到 `already owned by another standard_robot_pp_ros2 process`，先用上面的命令
停止 `ros2 launch` 父进程，再停止 node 子进程；只杀 node 会被默认
`use_respawn=True` 的旧 launch 重新拉起。`/tmp/standard_robot_pp_ros2_*.lock`
文件可以继续存在，只要 `fuser -v /dev/ttyCBoard` 没有输出，就表示实际文件锁和
串口占用已经释放，不要仅因为 lock 文件存在而手动删除它。

### 终端 1：启动 C 板通信

如果通信节点刚被停止，先重插 USB 或重新上电 C 板，再执行：

```bash
cd ~/QHXD
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/QHXD/install/setup.bash

ls -l /dev/ttyCBoard

ros2 launch standard_robot_pp_ros2 standard_robot_pp_ros2.launch.py \
  params_file:=/home/robomaster/QHXD/standard_robot_pp_ros2/config/standard_robot_pp_ros2_pointlio.yaml \
  use_respawn:=false
```

该专用配置保留串口与 `/serial/imu`，但关闭 C 板 `/odom` 和
`odom -> base_link`，让 Point-LIO 成为唯一前端里程计。

单独验证 C 板 IMU：

```bash
cd ~/QHXD
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/QHXD/install/setup.bash

ros2 topic echo /serial/imu --once
```

### 终端 2：启动 MID360 CustomMsg 驱动

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 launch ~/livox_ws/launch/msg_MID360_pointlio_launch.py
```

### 终端 3：启动 Point-LIO

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 run point_lio pointlio_mapping --ros-args \
  --params-file ~/livox_ws/config/point_lio_mid360_rk3588.yaml
```

### 终端 4：发布车体到雷达静态 TF

当前 `z=0.25 m` 仍是临时外参，实测后需要替换：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 run tf2_ros static_transform_publisher \
  --x 0.0 --y 0.0 --z 0.25 \
  --roll 0.0 --pitch 0.0 --yaw 0.0 \
  --frame-id base_link --child-frame-id livox_frame
```

### 终端 5：启动 Point-LIO 导航接口

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 launch ~/livox_ws/launch/point_lio_interfaces.launch.py
```

### 终端 6：生成二维 LaserScan

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node \
  --ros-args \
  -r cloud_in:=/sensor_scan \
  -r scan:=/scan \
  --params-file ~/livox_ws/config/mid360_to_scan.yaml
```

### 一键启动前置终端 1--6（tmux 分屏）

下面的脚本自动建立 3x2 分屏并启动本节的前置终端 1--6。脚本内部已经包含
`cd`、`unset LD_LIBRARY_PATH` 和两套 ROS 环境初始化，直接执行即可：

```bash
cd ~/livox_ws
bash ~/livox_ws/scripts/start_navigation_frontend.sh
```

如果 `nav_frontend` 会话已经存在，上面的同一条命令只会重新进入会话，不会重复
启动节点。C 板通信若已由 `qhxd-boot.service` 启动，第一个窗格只跟踪
`standard_robot_pp_ros2.log`，不会再次打开串口。

tmux 中按 `Ctrl+b` 后松开，再按方向键切换窗格；按 `z` 放大/还原当前窗格；按
`d` 退出分屏但保持六个进程运行。重新进入仍使用上面的完整命令。查看分屏状态：

```bash
cd ~/livox_ws
bash ~/livox_ws/scripts/start_navigation_frontend.sh --status
```

需要停止某个前置进程时，切换到对应窗格后按 `Ctrl+C`。第一个窗格在开机通信
已经运行时只是 `tail` 日志，按 `Ctrl+C` 只会停止日志跟踪，不会停止 C 板通信。
不要直接执行 `tmux kill-session` 代替正常停止；C 板通信真正停止后仍需重插 USB
或重新上电 C 板才能再次启动。

### 终端 7A：建图模式

仅在需要重新建图时启动。不要同时启动 AMCL localization：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 launch slam_toolbox online_sync_launch.py \
  slam_params_file:=/home/robomaster/livox_ws/config/slam_toolbox_mid360.yaml
```

### 保存二维地图与 slam_toolbox 位姿图

机器人保持静止、地图稳定后执行：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

mkdir -p ~/livox_ws/maps

ros2 run nav2_map_server map_saver_cli \
  -f ~/livox_ws/maps/sentinel_map

ros2 service call /slam_toolbox/serialize_map \
  slam_toolbox/srv/SerializePoseGraph \
  "{filename: '/home/robomaster/livox_ws/maps/sentinel_map'}"

ls -lh ~/livox_ws/maps/sentinel_map.*
```

应生成 `sentinel_map.yaml/.pgm/.posegraph/.data`。

### 终端 7B：加载地图并启动 AMCL 定位

先确认建图模式的 `slam_toolbox` 已经停止：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

if ros2 node list | grep -q '^/slam_toolbox$'; then
  echo 'ERROR: slam_toolbox is still running; stop it before AMCL.'
else
  ros2 launch rk3588_navigation localization.launch.py
fi
```

启动后必须在 RViz 使用 `2D Pose Estimate` 设置实际初始位置和朝向。

如果 `planner_server` 持续打印：

```text
Timed out waiting for transform from base_link to map
Invalid frame ID "map"
```

表示 `map -> odom` 尚不存在。依次确认：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 node list | grep -E '^/(map_server|amcl)$'
ros2 topic info /map -v
ros2 topic info /initialpose -v
```

必须同时看到 `/map_server` 和 `/amcl`，并且 `/map` 有一个 publisher、
`/initialpose` 有 AMCL subscriber。然后在 RViz 点击 `2D Pose Estimate`。仅启动
`navigation.launch.py` 不会自动启动地图或 AMCL。

### 终端 8：启动 Nav2 规划与控制

只有 AMCL 定位稳定、`/scan` 与地图重合后才执行：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 launch rk3588_navigation navigation.launch.py
```

### 定位和导航合并启动

分阶段测试已经通过后，可以用以下完整命令代替终端 7B 和终端 8：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 launch rk3588_navigation bringup.launch.py
```

不要同时运行分阶段 launch 与 `bringup.launch.py`。

### 独立启动 RViz

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

rviz2 ~/livox_ws/rviz/sentinel_nav_mapping.rviz
```

建图时 `Fixed Frame=map`；定位时同样使用 `map`，先点 `2D Pose Estimate`，定位
稳定后再使用 `Nav2 Goal`。

RViz 配置必须同时包含 `nav2_rviz_plugins/GoalTool` 和
`nav2_rviz_plugins/Navigation 2` 面板。GoalTool 只采集地图上的目标位姿，真正的
`/navigate_to_pose` action client 由 Navigation 2 面板提供；缺少面板时点击目标
不会产生 `/plan` 或 `/cmd_vel`。

RViz 配置修改不会热加载。若点击目标无响应，先关闭旧 RViz，再用本节完整命令
重新启动，并检查：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 node info /rviz | grep -A5 'Action Clients'
```

预期包含 `/navigate_to_pose: nav2_msgs/action/NavigateToPose`。RK3588 上偶尔出现
`active samplers with a different type` GLSL 日志；只要地图能够显示，它与目标发送
和路径规划无关。

### 完整状态检查

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/QHXD/install/setup.bash
source ~/livox_ws/install/setup.bash

echo '=== nodes ==='
ros2 node list | sort

echo '=== topic rates ==='
timeout 5 ros2 topic hz /aft_mapped_to_init
timeout 5 ros2 topic hz /odometry
timeout 5 ros2 topic hz /scan

echo '=== TF ==='
timeout 5 ros2 run tf2_ros tf2_echo odom base_link
timeout 5 ros2 run tf2_ros tf2_echo base_link livox_frame

echo '=== localization TF; only available after initial pose ==='
timeout 5 ros2 run tf2_ros tf2_echo map odom
```

### 停止顺序

在对应终端逐个按 `Ctrl+C`，推荐顺序：

```text
1. navigation.launch.py 或 bringup.launch.py
2. localization.launch.py 或 slam_toolbox
3. pointcloud_to_laserscan
4. point_lio_interfaces.launch.py
5. static_transform_publisher
6. Point-LIO
7. Livox 驱动
8. C 板通信（停止后再次启动前必须重插或重启 C 板）
```

停止 Nav2 后可额外发送一次零速度；该命令自身也包含完整环境初始化：

```bash
cd ~/QHXD
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/QHXD/install/setup.bash

ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'
```

## Point-LIO front-end odometry

The PolarBear ROS 2 Point-LIO fork is pinned at commit
`e85e79558cf746f6699888a54285fe48b3b0ac71` in `src/point_lio`.
It was built successfully on the RK3588 with ROS 2 Humble.

Point-LIO is only the local odometry front end. The occupancy map,
localization, planning, and chassis control remain in the existing 2D stack.

### Terminal 1: MID360 CustomMsg driver

Stop any existing Livox driver first. A single MID360 driver instance must own
the device.

```bash
cd ~/livox_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch ~/livox_ws/launch/msg_MID360_pointlio_launch.py
```

Verify:

```bash
ros2 topic type /livox/lidar
# livox_ros_driver2/msg/CustomMsg
ros2 topic hz /livox/lidar
```

### Terminal 2: Point-LIO

The Hikvision MVS SDK ships an old `libusb` in `/opt/MVS/lib/aarch64`.
Clear `LD_LIBRARY_PATH` before sourcing ROS, otherwise PCL can fail with
`undefined symbol: libusb_set_option`.

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run point_lio pointlio_mapping --ros-args \
  --params-file ~/livox_ws/config/point_lio_mid360_rk3588.yaml
```

Verify:

```bash
ros2 topic hz /aft_mapped_to_init
ros2 topic echo /aft_mapped_to_init --once
ros2 run tf2_ros tf2_echo camera_init aft_mapped
```

The validated output rate is approximately 10 Hz. In a 30 second stationary
sample, horizontal end-to-start displacement was about 9 mm and the observed
horizontal range was about 2.2 cm. Point-LIO used about 26% of one CPU core and
85 MB RSS; the Livox driver used about 53% of one core and 43 MB RSS.

### Return to the original 2D scan driver

Stop Point-LIO and the CustomMsg Livox driver, then run the existing driver:

```bash
cd ~/livox_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

Its current configuration publishes `sensor_msgs/msg/PointCloud2` and remains
unchanged.

## Point-LIO 接入现有 2D 导航

本工作区只引入北极熊导航栈中的两个接口包，地图、定位、规划和控制仍使用
本项目原有 2D 路线：

```text
MID360 CustomMsg + IMU
  -> point_lio
  -> /aft_mapped_to_init + /cloud_registered
  -> loam_interface
  -> /lidar_odometry + /registered_scan
  -> sensor_scan_generation
  -> odom -> base_link + /odometry + /sensor_scan
  -> pointcloud_to_laserscan -> /scan
  -> slam_toolbox / Nav2
```

接口代码固定来自
`SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav` 的提交
`12aadbb8950c107153af80586e151172747d612b`，仅保留
`loam_interface` 和 `sensor_scan_generation`。来源记录见
`src/POLAR_BEAR_SOURCE_COMMIT`。

### 重要：只能有一个 odom TF 发布者

Point-LIO 模式下必须继续运行 C 板通信以接收 IMU 等数据，但不能让 C 板和
`sensor_scan_generation` 同时发布 `odom -> base_link`。使用专用参数文件：

```bash
source /opt/ros/humble/setup.bash
source ~/QHXD/install/setup.bash
ros2 launch standard_robot_pp_ros2 standard_robot_pp_ros2.launch.py \
  params_file:=/home/robomaster/QHXD/standard_robot_pp_ros2/config/standard_robot_pp_ros2_pointlio.yaml \
  use_respawn:=false
```

该文件仅设置 `publish_odom: false` 和 `publish_odom_tf: false`，不会关闭
`/serial/imu`。参数只在通信节点启动时读取。受当前 C 板 USB CDC 已知问题影响，
停止通信后重新启动前需要重插或重新上电 C 板。本阶段没有尝试修复该固件问题。

### 启动顺序

每个命令使用独立终端。所有 Livox/Point-LIO 终端先执行：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source install/setup.bash
```

`unset LD_LIBRARY_PATH` 不能省略，否则海康 MVS 自带旧版 `libusb` 可能导致
PCL 节点报 `undefined symbol: libusb_set_option`。

1. 按上一节以 Point-LIO 参数启动 C 板通信，并确认 `/serial/imu` 可用。
2. 启动 MID360 CustomMsg 驱动：

```bash
ros2 launch ~/livox_ws/launch/msg_MID360_pointlio_launch.py
```

3. 启动 Point-LIO：

```bash
ros2 run point_lio pointlio_mapping --ros-args \
  --params-file ~/livox_ws/config/point_lio_mid360_rk3588.yaml
```

4. 发布实测的车体到雷达静态外参。下面的 `z=0.25` 仍是临时值：

```bash
ros2 run tf2_ros static_transform_publisher \
  --x 0.0 --y 0.0 --z 0.25 \
  --roll 0.0 --pitch 0.0 --yaw 0.0 \
  --frame-id base_link --child-frame-id livox_frame
```

5. 启动北极熊接口：

```bash
ros2 launch ~/livox_ws/launch/point_lio_interfaces.launch.py
```

6. 将接口输出的去畸变点云转成原 2D 链路需要的 `/scan`：

```bash
ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node \
  --ros-args \
  -r cloud_in:=/sensor_scan \
  -r scan:=/scan \
  --params-file ~/livox_ws/config/mid360_to_scan.yaml
```

7. 确认下面的验收项通过后，再启动原有 `slam_toolbox`；不要同时启动旧的
PointCloud2 Livox 驱动。

RViz 配置已切换到 `/odometry` 与 `/sensor_scan`，里程计箭头仅保留最新一帧：

```bash
rviz2 ~/livox_ws/rviz/sentinel_nav_mapping.rviz
```

### 已完成的 RK3588 静态验收

- `loam_interface`、`sensor_scan_generation` 在 ROS 2 Humble/ARM64 编译成功。
- 六个关键话题均连续输出约 10 Hz：`/aft_mapped_to_init`、
  `/cloud_registered`、`/lidar_odometry`、`/registered_scan`、`/odometry`、
  `/sensor_scan`。
- `/odometry` 为 `frame_id=odom`，测试时的 `child_frame_id` 为隔离坐标系
  `point_lio_base_test`；`/sensor_scan` 为 `livox_frame`，单帧抽样 320 点。
- `/sensor_scan -> pointcloud_to_laserscan -> /scan` 已打通，`/scan` 约
  9.92 Hz；120 个角度桶的抽样帧中有 49 个有限测距，范围约 0.94--3.91 m。
- `odom -> point_lio_base_test` 动态 TF 可连续查询，消息数值有限。
- 接口节点合计约 62 MB RSS、约 8% 单核；Point-LIO 约 87 MB/26%，
  Livox 驱动约 43 MB/52%。
- 静态验收使用隔离车体坐标系，未停止或修改正在运行的 C 板通信节点；验收后
  所有临时雷达、Point-LIO 和接口进程均已停止。

### 需要现场完成的实车验收

1. 切换通信参数后确认只有一个 TF 发布者：

```bash
ros2 topic info /tf -v
ros2 run tf2_ros tf2_echo odom base_link
```

2. 静止 60 秒，记录 `/odometry` 的水平漂移和 yaw 漂移；不得出现 NaN、跳变或
节点退出。
3. 安全场地低速直行约 1 m、左移约 0.5 m、逆时针旋转约 30 度，确认
ROS REP-103 的 `+X/+Y/+yaw` 方向。
4. 测量并替换 `base_link -> livox_frame` 的真实外参。
5. 启动 `pointcloud_to_laserscan` 后检查 `/scan` 约 10 Hz；RViz 固定
`odom`，车辆运动时静态墙体不应跟随车体平移或旋转。
6. 最后启动 `slam_toolbox`，确认 `map -> odom -> base_link -> livox_frame`
单链连通，再做小范围低速建图。

任何一项不通过时先停止 `slam_toolbox/Nav2`，保留日志和对应话题样本，不要直接
进入闭环导航。

## 已保存地图上的 AMCL 与 Nav2

建图验收通过后使用 `rk3588_navigation`。它采用 Point-LIO 提供
`odom -> base_link`，AMCL 只负责 `map -> odom`，不会替代前端里程计。

当前初始安全参数：

- 默认路径跟踪器为北极熊 `pb_omni_pid_pursuit_controller` 固定提交 `0b95c80`；
- 首轮仅启用全向平移，`enable_rotation=false`；后续打通 C 板 `angular.z` 后再启用
  同一控制器的旋转 PID；
- PID Pursuit 合平移速度上限为 0.80 m/s，固定前视距离 0.60 m，目标前 0.30 m
  开始减速；
- 已停用逐轴 `±0.50 m/s` 硬钳位，避免斜向方向失真和速度过零时顿挫；
- `velocity_smoother` 保持速度方向，X/Y 上限为 `±0.80 m/s`，加速度
  1.20 m/s^2、减速度 1.80 m/s^2，0.5 s 无控制命令后输出停止；
- local/global costmap 直接使用约 10 Hz、数百点的 `/registered_scan` PointCloud2
  作为实时障碍源，障碍高度范围显式设为 `0.00~2.00 m`；不要省略 source 级
  `max_obstacle_height`，Humble 中其运行默认值为 0；
- 启动导航前必须确认只有一套 Nav2；重复的 controller/costmap 会造成参数、话题和
  RViz 显示互相覆盖。可用 `ros2 node list` 检查是否出现 duplicate node 警告；
- 临时圆形车体半径 0.32 m，额外 footprint padding 0.02 m；
- 局部代价地图 15 m x 15 m、0.05 m 分辨率；
- 默认 NavigateToPose 行为树不执行自动后退或原地旋转恢复，失败时停止；
- velocity smoother 在 0.5 s 未收到控制命令后输出停止。

电控代码中的轮距和轴距均为 347 mm，但 `robot_radius=0.32 m` 仍是保守临时值，
必须按包含轮子、装甲和突出部件的真实最大外廓复核。

全局规划继续使用 Theta*，PID Pursuit 负责连续全向路径跟踪。旧 DWB 配置保存在
`nav2_params_dwb_backup.yaml`，仅用于对照和回退；`robot_radius=0.23 m` 未直接迁移，
当前继续使用 0.32 m 保守半径。

### DWB 回退

PID Pursuit 实车测试异常时，先停止当前导航，再用以下完整命令回退 DWB：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 launch rk3588_navigation navigation.launch.py \
  params_file:=/home/robomaster/livox_ws/src/rk3588_navigation/config/nav2_params_dwb_backup.yaml
```

恢复 PID Pursuit 使用默认启动命令：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 launch rk3588_navigation navigation.launch.py
```

### 运行前提

保留以下节点：C 板通信、MID360 CustomMsg 驱动、Point-LIO、静态
`base_link -> livox_frame`、Point-LIO interfaces、`/sensor_scan -> /scan`。

停止 mapping 模式的 `slam_toolbox`。AMCL 与 slam_toolbox 不能同时发布
`map -> odom`。

### 阶段 1：仅启动定位

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch rk3588_navigation localization.launch.py
```

启动 RViz：

```bash
rviz2 ~/livox_ws/rviz/sentinel_nav_mapping.rviz
```

设置 `Fixed Frame=map`，使用 `2D Pose Estimate` 在地图中设置机器人的实际位置
和朝向。确认 `/scan` 与地图墙体重合后再移动机器人。

定位验收：

```bash
ros2 topic echo /amcl_pose --once
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo map base_link
```

手动低速移动和旋转，确认激光持续贴合地图、AMCL 位姿连续且没有跳到错误区域。

### 阶段 2：启动导航节点

保持阶段 1 运行，另开终端：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch rk3588_navigation navigation.launch.py
```

RViz 中使用 Nav2 Goal 工具。第一次只在无遮挡区域设置 0.3--0.5 m 的短距离目标，
现场人员保持急停可用。确认局部/全局 costmap 的机器人膨胀区和障碍物正确后，
再逐步增加距离。

### PID Pursuit 实车验收

另开终端观察控制器上游和平滑后的最终速度：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 topic echo /cmd_vel_nav
```

再开一个终端观察最终发送给 C 板的速度：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 topic echo /cmd_vel
```

按以下顺序测试，每次只发一个目标：

1. 正前方 0.5 m；
2. 正左方 0.5 m；
3. 左前方约 0.7 m；
4. 运动中在 RViz 点击 Cancel；
5. 在规划路径上放置障碍，确认停车和重新规划；移除障碍后确认 costmap 清除。

验收要求：速度连续变化，不出现逐轴 `±0.5` 跳变；前进、横移和斜向方向正确；
取消或到点后 `/cmd_vel` 归零；无持续 controller rate missed、无错误的
`Failed to make progress`。当前旋转关闭，因此目标箭头朝向不作为验收项。

修改 `nav2_params.yaml` 后，只需在导航终端按 `Ctrl+C`，再用下面的完整命令重启
规划与控制；Point-LIO、雷达前端和阶段 1 的 AMCL 定位无需重启：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 launch rk3588_navigation navigation.launch.py
```

阶段 1 和阶段 2 均通过后，可用一条命令替代二者：

```bash
ros2 launch rk3588_navigation bringup.launch.py
```

合并启动会先激活 map_server/AMCL，延时 4 秒再启动导航节点，避免 Humble 在
RK3588 高并发启动时发生 lifecycle 响应超时。

不要同时运行分阶段 launch 和 `bringup.launch.py`。

### 已完成的软件验收

- `rk3588_navigation` 在 RK3588/ROS 2 Humble 编译成功；
- 保存地图 `sentinel_map.yaml` 正确加载为 209 x 261、0.05 m/cell；
- map_server、AMCL、PID Pursuit、Theta*、两级 costmap、BT Navigator、
  waypoint follower 和 velocity smoother 均成功进入 Active；
- `/navigate_to_pose`、`/compute_path_to_pose`、`/follow_path` action 可用；
- Theta* 在已知自由区从 (0.3,3.3) 到 (1.2,3.3) 静态规划成功，规划耗时约
  2.6 ms；
- Nav2 空闲 3 s 没有发布 `/cmd_vel`；
- 上述测试在隔离 ROS 域进行，未向真实底盘发送控制命令。
- 真实 ROS 域中 localization launch 已成功激活并收到当前 `/scan`；未设置未知的
  现场初始位姿，随后已停止临时 AMCL/map_server。

### 必须由现场完成

1. 实测并修正车体最大外廓或 `robot_radius`；
2. AMCL 初始位姿、移动连续性和被遮挡后的恢复测试；
3. 0.3--0.5 m 短目标的方向、速度、停车位置和目标取消测试；
4. 静态障碍物前停车、动态障碍加入/移除和狭窄通道测试；
5. `/cmd_vel` 中断、Nav2 Ctrl-C、通信异常和硬件急停时的停车测试；
6. 根据实车结果再调整 footprint、inflation、PID/前视距离和速度限制。

## Web 导航可视化桥

`navigation_web_bridge` 是独立的只读 ROS 2 C++ 节点，读取 `/map`、
`map -> base_link` TF、`/plan`、`/local_plan` 和 `/odometry`，将精简后的
可视化数据上送给 RK3588 本机 QHXD Backend。它不发布 TF、速度、目标点
或任何导航控制话题。

编译：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
colcon build --packages-select navigation_web_bridge
source ~/livox_ws/install/setup.bash
```

在 QHXD Backend 启动后单独启动：

```bash
cd ~/QHXD
./scripts/start_navigation_web_bridge.sh
```

详细数据契约、参数和验收命令见 `~/QHXD/docs/NAVIGATION_WEB.md`。
