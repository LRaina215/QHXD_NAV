# QHXD_NAV

QHXD_NAV 是 QHXD 机器人系统的 RK3588 导航附属仓库。QHXD 主仓库负责
C 板通信、后端、云端与业务逻辑；本仓库负责 MID360、Point-LIO、2D 建图、
AMCL 定位、Nav2 规划与全向底盘跟踪。

本项目面向当前实车，不是通用 Nav2 示例。运行时同时需要
`/home/robomaster/QHXD/standard_robot_pp_ros2`。

## 当前进度（2026-07-06）

已完成：

- Point-LIO 在 RK3588 + Ubuntu 22.04 + ROS 2 Humble 编译和运行。
- MID360 + Point-LIO 稳定提供 `odom -> base_link`，约 10 Hz。
- 实车方向符合 ROS REP-103：前进 `+X`、左移 `+Y`、逆时针 `+Yaw`。
- 静止、连续移动、旋转和回到起点验收通过，无明显跳变或点云错层。
- slam_toolbox 2D 建图效果验收通过，地图已保存为 `maps/sentinel_map.*`。
- AMCL、Theta*、Nav2、Omni PID Pursuit 和 velocity smoother 软件链路已打通。
- 全向平移控制已实车调试，不再使用会造成顿挫的最低速度硬放大。
- C 板已支持上位机 `angular.z`；直接 `/cmd_vel` 正反旋转与停车已验收。
- 导航旋转采用“云台先转、底盘跟随云台”的下位机逻辑。
- 六窗格 tmux 启动脚本已修复自匹配误判，`--status` 会同时显示实际 ROS 2 节点。

剩余导航收尾项：

1. 使用 Nav2 Goal 完成带转弯路径的整体验收，确认旋转方向、超调和停车。
2. 现场验证 `/registered_scan` 障碍层的 marking/clearing、动态障碍停车与绕行。
3. 按机器人最大外廓复核 `robot_radius=0.32 m`，并测量最终雷达外参。
4. 完成通信中断、Nav2 Ctrl+C、硬件急停和连续导航压力测试。

上述收尾项不阻塞其他模块开发，但在无人值守或高速导航前必须完成。

## 正式架构

```text
MID360 CustomMsg + Livox IMU
  -> Point-LIO
  -> /aft_mapped_to_init + /cloud_registered
  -> loam_interface + sensor_scan_generation
  -> /odometry + /registered_scan + /sensor_scan
  -> odom -> base_link
  -> pointcloud_to_laserscan -> /scan
  -> slam_toolbox（建图）或 map_server + AMCL（定位）
  -> Theta* + Omni PID Pursuit + velocity smoother
  -> /cmd_vel
  -> QHXD/standard_robot_pp_ros2
  -> C 板底盘
```

TF 所有权：

```text
map -> odom                 slam_toolbox（建图）或 AMCL（导航）
odom -> base_link           sensor_scan_generation / Point-LIO interfaces
base_link -> livox_frame    static_transform_publisher
```

Point-LIO 模式下 C 板通信仍需运行，但
`standard_robot_pp_ros2_pointlio.yaml` 已关闭 C 板 `/odom` 与
`odom -> base_link`。整个系统只能有一个该 TF 发布者。

Point-LIO 使用 MID360 的 IMU；C 板 `/serial/imu` 主要用于 QHXD 状态上报，
不是当前 Point-LIO 前端里程计的输入。

## 仓库结构与版本

```text
livox_ws/
├── config/                 Point-LIO、LaserScan、slam_toolbox 参数
├── launch/                 MID360 与 Point-LIO interfaces launch
├── maps/                   已保存的 2D 地图
├── rviz/                   建图、定位和 Nav2 配置
├── scripts/                tmux 导航前端启动脚本
└── src/
    ├── Livox-SDK2/
    ├── livox_ros_driver2/
    ├── point_lio/
    ├── loam_interface/
    ├── sensor_scan_generation/
    ├── pb_omni_pid_pursuit_controller/
    └── rk3588_navigation/
```

| 组件 | 上游/基线 | 用途 |
| --- | --- | --- |
| Livox-SDK2 | `Livox-SDK/Livox-SDK2@f5d9375` | MID360 SDK |
| livox_ros_driver2 | `Livox-SDK/livox_ros_driver2@13eb05e` | CustomMsg 驱动 |
| Point-LIO | `SMBU-PolarBear-Robotics-Team/point_lio@e85e795` | Humble 前端里程计 |
| 导航接口 | `pb2025_sentry_nav@12aadbb` | 里程计、TF 与点云接口 |
| Omni PID Pursuit | `pb2025_sentry_nav@0b95c80` | Nav2 全向路径跟踪 |

`build/`、`install/`、`log/`、Point-LIO 输出点云与 slam_toolbox 位姿图已在
`.gitignore` 排除；定位需要的 `maps/*.yaml` 和 `maps/*.pgm` 保持版本管理。

## 环境与编译

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash

rosdep install --from-paths ~/livox_ws/src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

海康 MVS SDK 可能在 `LD_LIBRARY_PATH` 注入旧版 `libusb`。所有导航终端都应先
`unset LD_LIBRARY_PATH`，否则 PCL 可能报 `undefined symbol: libusb_set_option`。

## 运行模式

```text
建图：前置 1--6 + slam_toolbox
定位：前置 1--6 + localization.launch.py
导航：前置 1--6 + localization.launch.py + navigation.launch.py
导航：前置 1--6 + bringup.launch.py（合并启动定位与 Nav2）
```

`slam_toolbox` 与 AMCL 不能同时运行，因为两者都会发布 `map -> odom`。
分阶段 launch 与 `bringup.launch.py` 也不能重复启动。

## 前置 1--6 启动

推荐使用 tmux 一键启动。脚本内已包含完整 `cd`、`unset` 和 `source`：

```bash
cd ~/livox_ws
bash ~/livox_ws/scripts/start_navigation_frontend.sh
```

六个窗格分别运行：C 板通信、MID360、Point-LIO、静态 TF、LIO interfaces 和
pointcloud_to_laserscan。C 板通信已由 `qhxd-boot.service` 启动时，第一窗格只跟踪日志。

tmux 操作：`Ctrl+b` 后按方向键切换窗格，`Ctrl+b` 后按 `z` 放大，
`Ctrl+b` 后按 `d` 退出但保持进程。

查看窗格和真实 ROS 2 节点：

```bash
cd ~/livox_ws
bash ~/livox_ws/scripts/start_navigation_frontend.sh --status
```

不要用 tmux 窗格中的命令文本判断节点已启动；以 `--status` 的
`actual ROS 2 nodes` 和 `ros2 node list` 为准。

### 手动启动命令

需要单独调试时，每条命令都在独立新终端执行。

C 板通信：

```bash
cd ~/QHXD
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/QHXD/install/setup.bash

ros2 launch standard_robot_pp_ros2 standard_robot_pp_ros2.launch.py \
  params_file:=/home/robomaster/QHXD/standard_robot_pp_ros2/config/standard_robot_pp_ros2_pointlio.yaml \
  use_respawn:=false
```

MID360：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 launch ~/livox_ws/launch/msg_MID360_pointlio_launch.py
```

Point-LIO：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 run point_lio pointlio_mapping --ros-args \
  --params-file ~/livox_ws/config/point_lio_mid360_rk3588.yaml
```

雷达静态 TF：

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

Point-LIO interfaces：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 launch ~/livox_ws/launch/point_lio_interfaces.launch.py
```

LaserScan：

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

## 建图与地图保存

前置 1--6 正常后启动 slam_toolbox：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 launch slam_toolbox online_sync_launch.py \
  slam_params_file:=/home/robomaster/livox_ws/config/slam_toolbox_mid360.yaml
```

地图稳定、机器人静止后保存：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

mkdir -p ~/livox_ws/maps
ros2 run nav2_map_server map_saver_cli -f ~/livox_ws/maps/sentinel_map
ros2 service call /slam_toolbox/serialize_map \
  slam_toolbox/srv/SerializePoseGraph \
  "{filename: '/home/robomaster/livox_ws/maps/sentinel_map'}"
ls -lh ~/livox_ws/maps/sentinel_map.*
```

定位必需文件为 `sentinel_map.yaml/.pgm`；`.posegraph/.data` 用于 slam_toolbox
位姿图恢复。

## 定位与导航

仅启动 AMCL 定位：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 launch rk3588_navigation localization.launch.py
```

启动后必须在 RViz 使用 `2D Pose Estimate` 设置实际初始位置和朝向。
确认 `/scan` 与地图重合、`map -> odom` 存在后才能启动 Nav2。

单独启动 Nav2 规划与控制：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 launch rk3588_navigation navigation.launch.py
```

定位和 Nav2 合并启动：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 launch rk3588_navigation bringup.launch.py
```

`bringup.launch.py` 会先启动 map_server/AMCL，4 秒后启动导航节点。

RViz：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

rviz2 -d ~/livox_ws/rviz/sentinel_nav_mapping.rviz
```

Fixed Frame 使用 `map`。RViz 配置已包含 Map、LaserScan、PointCloud2、
Odometry、全局/局部路径、costmap 和 Navigation 2 面板。配置修改不会热加载，
修改后必须关闭旧 RViz 再重启。

## 当前 Nav2 参数

- 前端里程计：Point-LIO。
- 全局规划器：Theta*。
- 局部跟踪器：`pb_omni_pid_pursuit_controller`。
- `enable_rotation=true`，角速度限制为 `±0.8 rad/s`。
- 平移合速度上限 `0.8 m/s`，当前不设最低速度硬钳位。
- velocity smoother：20 Hz，X/Y 加速度 `1.2 m/s²`，减速度 `1.8 m/s²`，
  0.5 秒无命令后输出停止。
- 局部 costmap：`15 m x 15 m`、`0.05 m/cell`。
- 局部与全局 obstacle layer 使用 `/registered_scan` PointCloud2，高度范围
  `0.0--2.0 m`，已配置 marking 与 clearing。
- 临时圆形车体半径 `0.32 m`，padding `0.02 m`，inflation radius `0.40 m`。
- `yaw_goal_tolerance=6.28`，当前不强制最终目标箭头朝向；旋转用于路径跟踪过程。
- 默认行为树失败时以停车为主，不依赖自动后退或原地旋转脱困。

DWB 回退：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 launch rk3588_navigation navigation.launch.py \
  params_file:=/home/robomaster/livox_ws/src/rk3588_navigation/config/nav2_params_dwb_backup.yaml
```

## 验收与调试

查看节点、频率和 TF：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/QHXD/install/setup.bash
source ~/livox_ws/install/setup.bash

echo '=== nodes ==='
ros2 node list | sort

echo '=== rates ==='
timeout 5 ros2 topic hz /aft_mapped_to_init
timeout 5 ros2 topic hz /odometry
timeout 5 ros2 topic hz /scan

echo '=== TF ==='
timeout 5 ros2 run tf2_ros tf2_echo odom base_link
timeout 5 ros2 run tf2_ros tf2_echo base_link livox_frame
timeout 5 ros2 run tf2_ros tf2_echo map odom
```

观察控制器上游与最终速度：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 topic echo /cmd_vel_nav
```

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 topic echo /cmd_vel
```

剩余实机测试顺序：

1. 无障碍区域的前方、左方和斜向短目标。
2. 含 90°/180° 路径转弯的目标，检查云台、底盘与 yaw 方向。
3. 运动中 Cancel，确认 `/cmd_vel` 归零。
4. 在路径上放置和移除障碍，检查 costmap 标记、清除、停车与绕行。
5. 连续运行 10 分钟，检查 Point-LIO、AMCL、TF、Nav2 和通信稳定性。

## 停止

在对应终端使用 `Ctrl+C`，推荐顺序：

```text
1. navigation.launch.py 或 bringup.launch.py
2. localization.launch.py 或 slam_toolbox
3. pointcloud_to_laserscan
4. point_lio_interfaces.launch.py
5. static_transform_publisher
6. Point-LIO
7. MID360
8. C 板通信
```

停止 Nav2 后可明确补发一次零速：

```bash
cd ~/QHXD
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/QHXD/install/setup.bash

ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'
```

C 板通信已由开机服务启动时，tmux 第一窗格只是 `tail` 日志，在该窗格
`Ctrl+C` 不会停止真实通信节点。需要停止 C 板通信时使用：

```bash
cd ~/QHXD
./scripts/stop_cboard_comm.sh
```

当前 C 板 USB CDC 有已知限制：通信节点真正停止后，再次启动前需要
重插 USB 或重新上电 C 板。

## 常见问题

### `map` 不存在

`navigation.launch.py` 不会自动启动地图和 AMCL。先启动
`localization.launch.py`，并在 RViz 设置 `2D Pose Estimate`；或直接使用
`bringup.launch.py`。

### RViz 只显示默认配置

必须使用 `-d`：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

rviz2 -d ~/livox_ws/rviz/sentinel_nav_mapping.rviz
```

Rockchip DRI 警告后若 RViz 仍显示 OpenGL 版本并能显示地图，说明已回退到
可用渲染路径。

### 点云跟随车体移动

在 RViz 使用 `Fixed Frame=odom` 检查前端里程计。若静态墙体跟随车体移动或
旋转，优先检查 Point-LIO、`odom -> base_link` 和重复 TF 发布者。

### 点击 Nav2 Goal 无路径且不移动

确认 RViz 中存在 Navigation 2 面板，并检查：

```bash
cd ~/livox_ws
unset LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash

ros2 node info /rviz | grep -A5 'Action Clients'
ros2 action list | grep navigate_to_pose
ros2 topic info /cmd_vel -v
```

### 重复节点或脚本误报“已运行”

当前脚本已使用真实可执行文件路径判断进程，不再匹配自己的 `bash -lc`
文本。使用以下命令核对：

```bash
cd ~/livox_ws
bash ~/livox_ws/scripts/start_navigation_frontend.sh --status
```

### 串口已被占用

不要同时启动 `rtt_nav_bridge` 与 `standard_robot_pp_ros2`。lock 文件可以存在，
以 `fuser -v /dev/ttyCBoard` 是否有真实进程为准。
