# GPS Trajectory Recorder - 快速开始指南

## 5分钟快速上手

### 1. 编译和安装

```bash
# 进入ROS2工作空间
cd ~/ros2_ws/src

# 复制包到工作空间 (假设已经有了gps_trajectory_recorder目录)
# cp -r /path/to/gps_trajectory_recorder .

# 安装依赖
rosdep install --from-paths . --ignore-src -r -y

# 编译
cd ~/ros2_ws
colcon build --packages-select gps_trajectory_recorder

# 设置环境
source install/setup.bash
```

### 2. 测试录制功能

```bash
# 终端1: 启动录制节点
ros2 launch gps_trajectory_recorder gps_recorder.launch.py trajectory_name:=test_track

# 终端2: 模拟GPS数据 (如果没有真实GPS)
ros2 topic pub /gps/fix sensor_msgs/NavSatFix "
header:
  stamp: {sec: 0, nanosec: 0}
  frame_id: 'gps'
status:
  status: 2
  service: 1
latitude: 39.123456
longitude: -77.654321
altitude: 100.0
position_covariance: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
position_covariance_type: 2
" --rate 1

# 终端3: 开始录制
ros2 service call /start_gps_recording std_srvs/srv/Trigger

# 等待几秒后停止录制
ros2 service call /stop_gps_recording std_srvs/srv/Trigger

# 保存轨迹
ros2 service call /save_gps_trajectory std_srvs/srv/Trigger
```

### 3. 测试回放功能

```bash
# 终端1: 启动读取节点
ros2 launch gps_trajectory_recorder gps_reader.launch.py

# 终端2: 模拟当前位置 (如果没有定位系统)
ros2 topic pub /current_pose geometry_msgs/PoseStamped "
header:
  stamp: {sec: 0, nanosec: 0}
  frame_id: 'map'
pose:
  position: {x: 0.0, y: 0.0, z: 0.0}
  orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
" --rate 10

# 终端3: 开始跟踪
ros2 service call /start_trajectory_following std_srvs/srv/Trigger

# 查看目标位姿
ros2 topic echo /target_pose
```

### 4. 可视化 (可选)

```bash
# 启动RViz
rviz2

# 在RViz中添加以下显示项:
# - Path: 话题 /trajectory_path
# - PoseStamped: 话题 /target_pose
# - PoseStamped: 话题 /current_pose
```

## 常用命令

### 录制相关

```bash
# 查看录制状态
ros2 topic echo /current_gps_point

# 查看轨迹信息
ros2 topic echo /gps_trajectory

# 手动开始/停止录制
ros2 service call /start_gps_recording std_srvs/srv/Trigger
ros2 service call /stop_gps_recording std_srvs/srv/Trigger
ros2 service call /save_gps_trajectory std_srvs/srv/Trigger
```

### 回放相关

```bash
# 查看目标点
ros2 topic echo /target_pose

# 查看当前目标索引
ros2 topic echo /current_target_index

# 控制轨迹跟踪
ros2 service call /start_trajectory_following std_srvs/srv/Trigger
ros2 service call /stop_trajectory_following std_srvs/srv/Trigger
ros2 service call /reset_trajectory std_srvs/srv/Trigger
```

### 调试命令

```bash
# 查看所有话题
ros2 topic list

# 查看所有服务
ros2 service list

# 查看节点信息
ros2 node info /gps_trajectory_recorder
ros2 node info /gps_trajectory_reader
```

## 实际使用场景

### 场景1: 记录测试轨迹

```bash
# 1. 启动录制 (自动开始)
ros2 launch gps_trajectory_recorder gps_recorder.launch.py \
    trajectory_name:=parking_lot_test \
    auto_start_recording:=true \
    recording_frequency:=20.0

# 2. 驾驶车辆完成测试路径

# 3. 停止并保存
ros2 service call /stop_gps_recording std_srvs/srv/Trigger
ros2 service call /save_gps_trajectory std_srvs/srv/Trigger
```

### 场景2: 自动跟踪轨迹

```bash
# 1. 启动轨迹跟踪
ros2 launch gps_trajectory_recorder gps_reader.launch.py \
    trajectory_file:=trajectories/parking_lot_test_20231201_143022.yaml \
    lookahead_distance:=3.0

# 2. 启动你的跟踪控制器 (订阅 /target_pose 和 /target_velocity)

# 3. 开始自动跟踪
ros2 service call /start_trajectory_following std_srvs/srv/Trigger
```

### 场景3: 循环测试

```bash
# 启动循环播放轨迹
ros2 launch gps_trajectory_recorder gps_reader.launch.py \
    loop_trajectory:=true \
    auto_load_latest:=true
```

## 故障排除

### 问题1: GPS数据质量差

```bash
# 检查GPS话题
ros2 topic echo /gps/fix

# 降低GPS质量要求
ros2 param set /gps_trajectory_recorder min_gps_quality 0
```

### 问题2: 轨迹文件找不到

```bash
# 检查轨迹目录
ls -la trajectories/

# 手动指定轨迹文件
ros2 param set /gps_trajectory_reader trajectory_file "trajectories/your_file.yaml"
```

### 问题3: 跟踪效果不好

```bash
# 调整前瞻距离
ros2 param set /gps_trajectory_reader lookahead_distance 5.0

# 检查当前位置是否正确发布
ros2 topic echo /current_pose
```

## 下一步

- 阅读完整的 [README.md](README.md) 了解详细功能
- 根据你的车辆参数调整配置文件
- 集成到你的阿克曼底盘控制系统
- 在实际环境中测试和优化参数