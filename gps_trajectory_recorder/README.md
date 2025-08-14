# GPS Trajectory Recorder for Ackermann Chassis

一个专为阿克曼底盘设计的ROS2 GPS轨迹录制和回放系统。该系统可以记录GPS坐标、车辆状态信息，并提供轨迹跟踪功能，与navigation2无关。

## 功能特性

- **GPS轨迹录制**: 记录GPS坐标、车辆速度、转向角等信息
- **轨迹回放**: 加载保存的轨迹并提供目标点给跟踪控制器
- **阿克曼底盘适配**: 专门针对阿克曼转向底盘设计
- **YAML格式存储**: 人类可读的轨迹数据格式
- **实时监控**: 提供轨迹统计信息和可视化
- **灵活配置**: 支持多种参数配置和话题重映射

## 系统架构

```
GPS传感器 ──→ GPS轨迹录制节点 ──→ YAML轨迹文件
                    ↓
车辆状态传感器 ──→ 轨迹统计信息
                    ↓
                 RViz可视化

轨迹文件 ──→ GPS轨迹读取节点 ──→ 目标位姿/速度 ──→ 跟踪控制器
```

## 安装和编译

### 依赖项

- ROS2 (Humble/Iron/Jazzy)
- yaml-cpp
- 标准ROS2消息包 (geometry_msgs, sensor_msgs, nav_msgs等)

### 编译

```bash
# 克隆到ROS2工作空间
cd ~/ros2_ws/src
# 如果是独立包，直接复制gps_trajectory_recorder目录

# 安装依赖
rosdep install --from-paths . --ignore-src -r -y

# 编译
cd ~/ros2_ws
colcon build --packages-select gps_trajectory_recorder

# 设置环境
source install/setup.bash
```

## 使用方法

### 1. GPS轨迹录制

#### 基本录制

```bash
# 启动录制节点
ros2 launch gps_trajectory_recorder gps_recorder.launch.py trajectory_name:=my_track

# 开始录制
ros2 service call /start_gps_recording std_srvs/srv/Trigger

# 停止录制
ros2 service call /stop_gps_recording std_srvs/srv/Trigger

# 保存轨迹
ros2 service call /save_gps_trajectory std_srvs/srv/Trigger
```

#### 自动录制

```bash
# 启动时自动开始录制
ros2 launch gps_trajectory_recorder gps_recorder.launch.py \
    trajectory_name:=auto_track \
    auto_start_recording:=true
```

#### 自定义参数

```bash
ros2 launch gps_trajectory_recorder gps_recorder.launch.py \
    trajectory_name:=custom_track \
    wheel_base:=2.5 \
    max_steering_angle:=0.7 \
    recording_frequency:=20.0 \
    min_gps_quality:=2
```

### 2. GPS轨迹回放

#### 基本回放

```bash
# 启动读取节点 (自动加载最新轨迹)
ros2 launch gps_trajectory_recorder gps_reader.launch.py

# 开始跟踪
ros2 service call /start_trajectory_following std_srvs/srv/Trigger

# 停止跟踪
ros2 service call /stop_trajectory_following std_srvs/srv/Trigger
```

#### 指定轨迹文件

```bash
ros2 launch gps_trajectory_recorder gps_reader.launch.py \
    trajectory_file:=/path/to/my_track_20231201_143022.yaml
```

#### 循环和反向播放

```bash
ros2 launch gps_trajectory_recorder gps_reader.launch.py \
    loop_trajectory:=true \
    reverse_trajectory:=false \
    lookahead_distance:=3.0
```

### 3. 完整系统

```bash
# 同时启动录制和回放功能
ros2 launch gps_trajectory_recorder complete_system.launch.py mode:=both

# 仅录制模式
ros2 launch gps_trajectory_recorder complete_system.launch.py mode:=record

# 仅回放模式
ros2 launch gps_trajectory_recorder complete_system.launch.py mode:=replay
```

## 话题和服务

### 录制节点

#### 订阅话题
- `/gps/fix` (sensor_msgs/NavSatFix): GPS定位数据
- `/cmd_vel` (geometry_msgs/Twist): 车辆速度指令
- `/odom` (nav_msgs/Odometry): 里程计数据
- `/steering_angle` (std_msgs/Float32): 转向角数据

#### 发布话题
- `/gps_trajectory` (gps_trajectory_recorder/GPSTrajectory): 完整轨迹数据
- `/current_gps_point` (gps_trajectory_recorder/GPSTrajectoryPoint): 当前GPS点

#### 服务
- `/start_gps_recording` (std_srvs/Trigger): 开始录制
- `/stop_gps_recording` (std_srvs/Trigger): 停止录制
- `/save_gps_trajectory` (std_srvs/Trigger): 保存轨迹

### 读取节点

#### 订阅话题
- `/current_pose` (geometry_msgs/PoseStamped): 当前车辆位姿

#### 发布话题
- `/target_pose` (geometry_msgs/PoseStamped): 目标位姿
- `/target_velocity` (geometry_msgs/Twist): 目标速度
- `/trajectory_path` (nav_msgs/Path): 轨迹路径 (用于可视化)
- `/loaded_trajectory` (gps_trajectory_recorder/GPSTrajectory): 加载的轨迹
- `/current_target_index` (std_msgs/Int32): 当前目标点索引

#### 服务
- `/load_trajectory` (std_srvs/Trigger): 加载轨迹
- `/start_trajectory_following` (std_srvs/Trigger): 开始跟踪
- `/stop_trajectory_following` (std_srvs/Trigger): 停止跟踪
- `/reset_trajectory` (std_srvs/Trigger): 重置轨迹到起点

## 配置参数

### 录制参数

| 参数 | 类型 | 默认值 | 描述 |
|------|------|--------|------|
| trajectory_name | string | "default_trajectory" | 轨迹名称 |
| output_directory | string | "trajectories" | 输出目录 |
| recording_frequency | double | 10.0 | 录制频率 (Hz) |
| wheel_base | double | 2.7 | 轴距 (米) |
| max_steering_angle | double | 0.6 | 最大转向角 (弧度) |
| max_velocity | double | 15.0 | 最大速度 (m/s) |
| min_gps_quality | int | 1 | 最小GPS质量要求 |
| auto_start_recording | bool | false | 自动开始录制 |

### 读取参数

| 参数 | 类型 | 默认值 | 描述 |
|------|------|--------|------|
| trajectory_file | string | "" | 指定轨迹文件 |
| trajectory_directory | string | "trajectories" | 轨迹目录 |
| publish_frequency | double | 10.0 | 发布频率 (Hz) |
| lookahead_distance | double | 2.0 | 前瞻距离 (米) |
| goal_tolerance | double | 0.5 | 目标容差 (米) |
| auto_load_latest | bool | true | 自动加载最新轨迹 |
| loop_trajectory | bool | false | 循环播放 |
| reverse_trajectory | bool | false | 反向播放 |

## 轨迹文件格式

轨迹以YAML格式保存，包含以下信息：

```yaml
# GPS Trajectory Data for Ackermann Chassis
trajectory_info:
  name: "my_trajectory"
  description: "GPS trajectory recorded for Ackermann chassis"
  total_points: 1500
  total_distance: 2500.5
  total_duration: 250.0
  wheel_base: 2.7
  max_steering_angle: 0.6
  max_velocity: 15.0
  average_velocity: 10.0
  max_recorded_velocity: 12.5

bounds:
  min_latitude: 39.123456
  max_latitude: 39.125678
  min_longitude: -77.654321
  max_longitude: -77.651234

trajectory_points:
  - sequence_id: 0
    timestamp: 1701234567.123456789
    latitude: 39.123456
    longitude: -77.654321
    altitude: 100.5
    gps_quality: 2
    hdop: 1.2
    velocity:
      linear_x: 5.0
      linear_y: 0.0
      angular_z: 0.1
    steering_angle: 0.05
    odometry_distance: 0.0
  # ... 更多轨迹点
```

## RViz可视化

在RViz中添加以下显示项来可视化轨迹：

1. **Path** - 订阅 `/trajectory_path` 显示完整轨迹路径
2. **PoseStamped** - 订阅 `/target_pose` 显示当前目标点
3. **PoseStamped** - 订阅 `/current_pose` 显示当前位置
4. **Marker** - 可以添加自定义标记显示轨迹点信息

## 与跟踪控制器集成

该系统设计为与阿克曼底盘跟踪控制器配合使用：

```bash
# 示例：与自定义跟踪控制器集成
ros2 launch gps_trajectory_recorder gps_reader.launch.py &
ros2 launch my_ackermann_controller tracking_controller.launch.py
```

跟踪控制器应订阅：
- `/target_pose`: 目标位姿
- `/target_velocity`: 目标速度

并发布：
- `/current_pose`: 当前位姿 (用于轨迹跟踪)

## 故障排除

### 常见问题

1. **GPS质量不足**
   - 检查GPS信号强度
   - 调整 `min_gps_quality` 参数
   - 确保在开阔环境中测试

2. **轨迹文件无法加载**
   - 检查文件路径和权限
   - 验证YAML格式是否正确
   - 查看节点日志输出

3. **跟踪性能不佳**
   - 调整 `lookahead_distance` 参数
   - 检查 `current_pose` 话题是否正确发布
   - 验证坐标转换是否准确

### 调试命令

```bash
# 查看话题列表
ros2 topic list

# 监控GPS数据
ros2 topic echo /gps/fix

# 查看轨迹信息
ros2 topic echo /gps_trajectory

# 检查服务状态
ros2 service list | grep gps

# 查看节点日志
ros2 log view gps_trajectory_recorder
```

## 许可证

MIT License

## 贡献

欢迎提交问题报告和功能请求。如需贡献代码，请先创建issue讨论。

## 更新日志

### v1.0.0
- 初始版本
- 支持GPS轨迹录制和回放
- 阿克曼底盘专用设计
- YAML格式轨迹存储