# GPS Trajectory Point Message
# 用于记录GPS轨迹中的单个点，适用于阿克曼底盘

# 时间戳
std_msgs/Header header

# GPS坐标 (WGS84)
float64 latitude    # 纬度 (度)
float64 longitude   # 经度 (度)
float64 altitude    # 海拔 (米)

# GPS质量信息
uint8 gps_quality   # GPS质量指示 (0=无效, 1=GPS, 2=DGPS, 等)
uint8 satellites    # 可见卫星数量
float32 hdop        # 水平精度因子

# 车辆状态信息 (适用于阿克曼底盘)
geometry_msgs/Twist velocity        # 线速度和角速度
float32 steering_angle             # 转向角 (弧度)
float32 wheel_base                 # 轴距 (米)

# 可选的里程计信息
float64 odometry_distance          # 累计行驶距离 (米)
geometry_msgs/Pose pose            # 车辆姿态 (相对于起始点)

# 记录相关信息
uint32 sequence_id                 # 轨迹点序号
string description                 # 可选描述信息