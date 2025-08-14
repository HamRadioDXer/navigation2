# GPS Trajectory Message
# 用于存储完整的GPS轨迹，适用于阿克曼底盘跟踪

# 轨迹基本信息
std_msgs/Header header
string trajectory_name              # 轨迹名称
string description                  # 轨迹描述

# 轨迹元数据
builtin_interfaces/Time start_time  # 轨迹开始时间
builtin_interfaces/Time end_time    # 轨迹结束时间
float64 total_distance             # 总距离 (米)
float64 total_duration             # 总时长 (秒)

# 车辆参数 (阿克曼底盘)
float32 wheel_base                 # 轴距 (米)
float32 max_steering_angle         # 最大转向角 (弧度)
float32 max_velocity               # 最大速度 (m/s)

# 轨迹点数组
GPSTrajectoryPoint[] points

# 轨迹统计信息
uint32 total_points                # 总点数
float32 average_velocity           # 平均速度 (m/s)
float32 max_recorded_velocity      # 记录的最大速度 (m/s)
float32 average_gps_accuracy       # 平均GPS精度

# 地理边界信息
float64 min_latitude               # 最小纬度
float64 max_latitude               # 最大纬度
float64 min_longitude              # 最小经度
float64 max_longitude              # 最大经度
float64 min_altitude               # 最小海拔
float64 max_altitude               # 最大海拔