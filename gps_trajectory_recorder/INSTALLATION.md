# GPS Trajectory Recorder 安装指南

## 系统要求

- Ubuntu 20.04/22.04 或其他支持ROS2的Linux发行版
- ROS2 Humble/Iron/Jazzy
- C++17编译器
- CMake 3.8+

## 依赖安装

### 1. 安装ROS2

如果还没有安装ROS2，请按照官方指南安装：

```bash
# Ubuntu 22.04 - ROS2 Humble
sudo apt update && sudo apt install curl gnupg lsb-release
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(source /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt install ros-humble-desktop
sudo apt install python3-colcon-common-extensions

# 设置环境
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### 2. 安装依赖包

```bash
# 安装必要的ROS2包
sudo apt install \
    ros-humble-geometry-msgs \
    ros-humble-sensor-msgs \
    ros-humble-nav-msgs \
    ros-humble-std-msgs \
    ros-humble-std-srvs \
    ros-humble-tf2 \
    ros-humble-tf2-ros \
    ros-humble-tf2-geometry-msgs \
    ros-humble-ament-index-cpp

# 安装yaml-cpp
sudo apt install libyaml-cpp-dev

# 安装开发工具
sudo apt install \
    build-essential \
    cmake \
    git \
    python3-rosdep \
    python3-colcon-common-extensions
```

### 3. 初始化rosdep (如果是第一次使用)

```bash
sudo rosdep init
rosdep update
```

## 包安装

### 方法1: 从源码编译

```bash
# 创建ROS2工作空间
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

# 复制gps_trajectory_recorder包到src目录
cp -r /path/to/gps_trajectory_recorder .

# 安装依赖
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y

# 编译
colcon build --packages-select gps_trajectory_recorder

# 设置环境
source install/setup.bash
```

### 方法2: 使用现有工作空间

如果你已经有ROS2工作空间：

```bash
# 进入现有工作空间
cd ~/your_ros2_ws/src

# 复制包
cp -r /path/to/gps_trajectory_recorder .

# 返回工作空间根目录
cd ~/your_ros2_ws

# 安装依赖
rosdep install --from-paths src --ignore-src -r -y

# 编译
colcon build --packages-select gps_trajectory_recorder

# 设置环境
source install/setup.bash
```

## 验证安装

### 1. 检查包是否正确安装

```bash
# 检查包是否可以找到
ros2 pkg list | grep gps_trajectory_recorder

# 检查可执行文件
ros2 pkg executables gps_trajectory_recorder

# 检查启动文件
ros2 pkg prefix gps_trajectory_recorder
ls $(ros2 pkg prefix gps_trajectory_recorder)/share/gps_trajectory_recorder/launch/
```

### 2. 测试节点启动

```bash
# 测试录制节点
ros2 run gps_trajectory_recorder gps_trajectory_recorder_node

# 在另一个终端测试读取节点
ros2 run gps_trajectory_recorder gps_trajectory_reader_node
```

### 3. 测试启动文件

```bash
# 测试录制启动文件
ros2 launch gps_trajectory_recorder gps_recorder.launch.py

# 测试读取启动文件
ros2 launch gps_trajectory_recorder gps_reader.launch.py
```

## 常见安装问题

### 问题1: yaml-cpp找不到

```bash
# 解决方案：安装yaml-cpp开发包
sudo apt install libyaml-cpp-dev

# 或者从源码编译yaml-cpp
git clone https://github.com/jbeder/yaml-cpp.git
cd yaml-cpp
mkdir build && cd build
cmake ..
make -j4
sudo make install
```

### 问题2: 编译错误 - 找不到头文件

```bash
# 确保安装了所有ROS2依赖
sudo apt install ros-humble-*-msgs ros-humble-tf2*

# 重新安装依赖
rosdep install --from-paths src --ignore-src -r -y --reinstall
```

### 问题3: 运行时找不到消息类型

```bash
# 确保设置了正确的环境
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

# 重新编译
colcon build --packages-select gps_trajectory_recorder --cmake-clean-cache
```

### 问题4: 权限问题

```bash
# 确保有写入权限
chmod +x ~/ros2_ws/src/gps_trajectory_recorder/launch/*.py

# 创建轨迹目录
mkdir -p ~/ros2_ws/trajectories
chmod 755 ~/ros2_ws/trajectories
```

## 环境配置

### 自动设置环境变量

将以下内容添加到 `~/.bashrc`:

```bash
# ROS2环境
source /opt/ros/humble/setup.bash

# 你的工作空间 (根据实际路径修改)
source ~/ros2_ws/install/setup.bash

# GPS轨迹录制器别名 (可选)
alias gps_record='ros2 launch gps_trajectory_recorder gps_recorder.launch.py'
alias gps_replay='ros2 launch gps_trajectory_recorder gps_reader.launch.py'
```

### 配置文件路径

默认配置文件位置：
- 录制配置: `~/ros2_ws/install/gps_trajectory_recorder/share/gps_trajectory_recorder/config/recorder_params.yaml`
- 读取配置: `~/ros2_ws/install/gps_trajectory_recorder/share/gps_trajectory_recorder/config/reader_params.yaml`

你可以复制这些文件到你的项目目录并修改：

```bash
# 复制配置文件
mkdir -p ~/my_robot_config
cp ~/ros2_ws/install/gps_trajectory_recorder/share/gps_trajectory_recorder/config/*.yaml ~/my_robot_config/

# 使用自定义配置启动
ros2 launch gps_trajectory_recorder gps_recorder.launch.py params_file:=~/my_robot_config/recorder_params.yaml
```

## Docker安装 (可选)

如果你想在Docker中使用：

```dockerfile
FROM ros:humble

# 安装依赖
RUN apt-get update && apt-get install -y \
    libyaml-cpp-dev \
    ros-humble-geometry-msgs \
    ros-humble-sensor-msgs \
    ros-humble-nav-msgs \
    && rm -rf /var/lib/apt/lists/*

# 复制源码
COPY gps_trajectory_recorder /ros2_ws/src/gps_trajectory_recorder

# 编译
WORKDIR /ros2_ws
RUN . /opt/ros/humble/setup.sh && \
    rosdep install --from-paths src --ignore-src -r -y && \
    colcon build --packages-select gps_trajectory_recorder

# 设置入口点
RUN echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc && \
    echo "source /ros2_ws/install/setup.bash" >> ~/.bashrc
```

## 下一步

安装完成后，请参考：
- [QUICKSTART.md](QUICKSTART.md) - 快速开始指南
- [README.md](README.md) - 详细使用说明

如果遇到问题，请检查：
1. ROS2环境是否正确设置
2. 所有依赖是否已安装
3. 工作空间是否正确编译
4. 环境变量是否正确配置