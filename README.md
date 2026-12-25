# UCAR 3.0 - 基于 RK3588 的 ROS 自主智能车

一个基于 **ROS** 和 **Rockchip RK3588** 平台的自主智能车系统，专为全国大学生智能汽车竞赛设计。集成了 NPU 硬件加速的 YOLOv5 目标检测、SLAM 建图与导航、语音交互、交通灯识别、双白线巡线等核心功能。

## 功能特性

- **目标检测**: 基于 YOLOv5 + RKNN NPU 加速，支持 9 类物品识别（水果、蔬菜、甜点）
- **自主导航**: AMCL 定位 + Move Base 全局/TEB 局部路径规划
- **SLAM 建图**: GMapping 实时建图
- **语音交互**: 科大讯飞 AIUI 语音识别与唤醒
- **交通灯识别**: HSV 颜色空间红绿灯检测
- **双白线巡线**支持 Y 形路口、国赛环岛、激光雷达绕障和终点停车
- **二维码识别**读取任务类别
- **任务管理**: 多阶段竞赛任务调度与状态管理

## 系统架构

```
┌──────────────────────────────────────────────────────────┐
│                    UCAR 3.0 系统                          │
└──────────────────────────────────────────────────────────┘
                          │
    ┌─────────────────────┼─────────────────────┐
    │                     │                     │
┌───▼───┐          ┌──────▼──────┐        ┌────▼────┐
│ 传感器 │          │  RK3588 计算 │        │ 执行器  │
│ USB相机│──图像───►│   ROS 核心   │──cmd_vel─►│底盘MCU │
│ YDLIDAR│──扫描───►│              │        │         │
│ IMU   │──数据───►│              │        │         │
└───────┘          └──────┬───────┘        └─────────┘
                          │
         ┌────────────────┼────────────────┐
         │                │                │
   ┌─────▼─────┐   ┌─────▼─────┐   ┌─────▼─────┐
   │  环境感知  │   │  自主导航  │   │  任务管理  │
   │ RKNNLite  │   │ amcl      │   │ task_mgr  │
   │ YOLOv5   │   │ move_base │   │ room_det  │
   │ 交通灯   │   │ map_server│   │ final_obj │
   │ 巡线     │   │ teb_local │   │ se_nav    │
   │ 二维码   │   │ costmap   │   │ voice_pb  │
   └───────────┘   └───────────┘   └───────────┘
```

## 目录结构

```
src/
├── rknn_ros/                 # YOLOv5 + RKNN NPU 推理节点
├── ucar_object_detection/    # 目标检测与任务执行
├── ucar_nav/                 # 导航启动文件与参数配置
├── ucar_map/                 # SLAM 建图与地图文件
├── navigation/               # ROS 导航栈 (move_base, amcl, teb等)
├── color/                    # 交通灯颜色检测
├── line/                     # 双白线跟踪与国赛环岛
├── speech_command/           # 科大讯飞 AIUI 语音命令
├── wakeup_handler/           # 唤醒词处理
├── voice_playback/           # 语音播放
├── ucar_controller/          # 底盘驱动
├── ucar_camera/              # 相机驱动与二维码检测
├── ucar_manager/             # 任务状态管理
├── ucar_room/                # 房间检测
├── ucar_final/               # 最终结算
├── ucar_traffic/             # 交通灯语音反馈
├── ydlidar/                  # YDLIDAR 激光雷达驱动
├── fdilink_ahrs/             # IMU 驱动
├── usb_cam/                  # USB 相机驱动
├── object_information_msgs/  # 目标信息消息定义
├── detection_msgs/           # 检测消息定义
├── rviz/                     # RViz 可视化配置
├── waterplus_map_tools/      # 航点导航
├── multimaster_fkie/         # 多主机 ROS 同步
└── yolo_tools/               # YOLO 工具脚本
```

## 硬件要求

- **主控**: Rockchip RK3588 SoC (6 TOPS NPU)
- **相机**: USB 摄像头 (640x480, 30fps)
- **激光雷达**: YDLIDAR 2D
- **IMU**: FDILink AHRS
- **底盘**: 自定义 MCU 底盘控制器

## 软件依赖

- **ROS** Noetic/Melodic
- **RKNN Toolkit 2** v1.5.0
- **OpenCV**
- **YOLOv5** (已导出为 .rknn 格式)
- **科大讯飞 AIUI SDK**
- **Python 3**: numpy, cv2, rknnlite
- **C++11/17**

## 编译与运行

### 编译

```bash
cd ~/ucar_ws
catkin_make
source devel/setup.bash
```

### 竞赛启动

```bash
# 省赛 / 全国选拔赛（默认）
roslaunch ucar_nav ucar_navigation.launch course:=province

# 全国总决赛（增加环岛）
roslaunch ucar_nav ucar_navigation.launch course:=national
```

两条命令任选一条。默认等待 `/wakeup_event` 为真，`se_nav` 直接处理唤醒。不要再并行启动 `wakeup_listener`、其他航点执行器或独立巡线节点。无显示器时可加 `rviz:=false`，视觉预览默认关闭。

- 准备与现场地图对应的 `~/waypoints.xml`，航点名称为 1 到 10，必须精确匹配。仓库未提供实车航点文件。可用 `waypoints:=/path/waypoints.xml` 和 `map_file:=/path/map.yaml` 覆盖路径。
- 二维码提供任务类别，RKNNLite 推理节点输出 `/yolo_objects`。物品选择和房间识别分别提供 `/task_status/object1` 和 `/task_status/object2`，结算节点在类别和两件有效物品齐全后播报一次。
- 航点 6 需要外部仿真端接收 `/start_simulation`，通过 `/sim_detected` 返回包含 room 与 objects 的 JSON、通过 `/room_feedback` 返回房间字母，并向 `/simulation_done` 发送字符串 `done`。等待扫码播报、仿真完成和房间播报的超时分别由同一个 `task_timeout` 设置，默认 120 秒。超时中止任务。
- 航点 7 绿灯去 9，否则去 8。航点 8 原地复查，绿灯去 10。到达 9 或 10 后通过 `/line_follower/enable` 接管底盘，巡线之前不发布速度。竞赛模式只启动一套底盘和相机。

### Y 形双白线巡线

在 [line/config/line_params.yaml](line/config/line_params.yaml) 校准实车。先低速验证方向、停车位置和传感器，再联调全程。巡线与激光雷达避障由同一节点控制。

| 配置 | 默认行为与校准方法 |
|---|---|
| `waypoint_9`、`waypoint_10` | 暂按 9 右、10 左。以现场地图实际入口为准，反向时互换这两个值。 |
| `vision` | 在图像高度 40% 和 90% 位置测左右白线中心间距，除以图像宽度后填入 `far_width` 和 `near_width`。用 `/line_follower/debug_image` 查看白色掩膜。 |
| `ring` | 国赛模式默认右入口逆时针、左入口顺时针。行进 `start_m` 后根据持续分岔或同向转角识别入环。累计转角达到 300° 后可选出口，接近 360° 时也可凭连续直道出环。超过 420° 仍未出环则停车。角度均为调试起点，需按实际赛道校准。 |
| `finish_min_m` | 省赛从接管开始、国赛从出环开始计程。达到最短距离后，在车道内连续三帧检测到白色横带才确认停车。 |
| `speed`、`pid` | 默认前进速度 0.30 m/s，最大角速度 1.0 rad/s。误差按半幅图像宽度归一化，不能沿用旧版像素 PID 增益。 |

独立联调时，下面的命令会启动相机、底盘和激光雷达，先保持暂停。已有驱动或回放 rosbag 时加 `start_drivers:=false`，确认有 `/scan`、`/odom` 和 `/usb_cam/image_raw`，以及雷达到 `base_link` 的 TF。回放时隔离实车底盘。

```bash
roslaunch line line_follower.launch course:=national entry:=left auto_start:=false
# 另一个终端
rosservice call /line_follower/enable "data: true"
rostopic echo /line_follower/status
# 暂停
rosservice call /line_follower/enable "data: false"
```

普通巡线时，持续丢线、图像、雷达或里程计超时会停车，重新获得有效数据后可恢复。终点 `finished`、里程计跳变 `odom_jump` 和环岛异常 `ring_fault` 会解除接管，重新启用会从头计程。

### 巡线阶段的激光雷达避障

省赛和国赛默认启用。竞赛启动复用导航的雷达和坐标变换，独立启动由 `line_follower.launch` 启动 YDLIDAR。请勿同时运行 `ucar_nav/lidar_node`，否则两个节点都会发送 `/cmd_vel`。

1. 巡线节点将 `/scan` 转到 `base_link`。前方车身通道内出现障碍时先发零速度。连续 3 帧雷达确认障碍，且连续 3 帧相机确认直道后才允许横移。在分岔、环岛或无法确认双线时停车等待。
2. 先检查左右两侧车身扫过的区域，再选横移量较小的可用通道。通过 `/odom` 反馈控制横移、低速前进和横移回原车道。只有车尾越过障碍且回程区域连续两帧可用，才开始返回。横移距离不计入赛道里程。
3. 返回后清空旧的边线估计，重新确认双白线再恢复 PID 巡线。绕行期间不会同时发送视觉转向指令。

通过 `/line_follower/status` 查看阶段。正常绕行经过 `avoiding_shift`、`avoiding_pass`、`avoiding_return` 和 `reacquiring`。前方过近、两侧堵塞或途中出现新障碍时停车。超时或姿态偏差过大时进入 `avoidance_fault`。绕行途中雷达、图像、里程计或雷达 TF 异常也会停车并解除接管，需先检查并将车复位到双线内再重新启用。

| `avoidance` 参数 | 初值 | 含义 |
|---|---:|---|
| `trigger_m` / `hard_stop_m` | 0.38 / 0.10 m | 从车头计算的触发净距和禁止起步绕行的近距阈值 |
| `margin_m` | 0.05 m | 底盘轮廓外预留的空间 |
| `max_offset_m` | 0.52 m | 相对原轨迹的横移上限 |
| `speed_mps` | 0.14 m/s | 绕行速度，同时受巡线速度上限约束 |
| `preferred_side` | left | 两侧所需横移量相同时优先选左，可改为 right |
| `pass_limit_m` / `timeout_s` | 1.35 m / 18 s | 前进距离和单次绕行总时间上限 |

以上均为未上车标定的初值。雷达只能观察扫描平面内的回波，无法测量地面白线的可通行宽度。先核对雷达 TF、底盘横移正负方向和实际制动距离。按现场赛道宽度扣除车身半宽和余量后，设置 `max_offset_m`。如果不足以绕行，保留停车等待，不要扩大横移范围。

### 仅导航

```bash
roslaunch ucar_nav nav.launch
```

### 仅 YOLO 检测

```bash
roslaunch rknn_ros yolov5.launch
```

### SLAM 建图

```bash
roslaunch ucar_map ucar_gmapping.launch
```

### 仅视觉系统

```bash
roslaunch ucar_camera start_vision.launch
```

## 检测类别

| 类别 | 物品 |
|------|------|
| 水果 (fruit) | 苹果、香蕉、西瓜 |
| 蔬菜 (vegetable) | 番茄、土豆、辣椒 |
| 甜点 (dessert) | 牛奶、蛋糕、可乐 |

## 关键话题

| 话题 | 类型 | 说明 |
|------|------|------|
| `/usb_cam/image_raw` | sensor_msgs/Image | 相机图像 |
| `/objects` | object_information_msgs/Object | 独立 rknn_ros 检测结果 |
| `/yolo_objects` | std_msgs/String | 竞赛模式 RKNNLite 检测类别 |
| `/odom` | nav_msgs/Odometry | 巡线距离与航向 |
| `/line_follower/status` | std_msgs/String | 巡线阶段与停车原因 |
| `/cmd_vel` | geometry_msgs/Twist | 速度指令 |
| `/scan` | sensor_msgs/LaserScan | 激光雷达数据 |
| `/task_status/*` | std_msgs/String | 任务状态 |
| `/wakeup_event` | std_msgs/Bool | 唤醒事件 |

## License

本项目仅供学习与竞赛使用。
