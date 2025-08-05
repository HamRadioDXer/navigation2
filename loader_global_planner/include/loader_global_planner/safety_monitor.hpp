#ifndef SAFETY_MONITOR_HPP_
#define SAFETY_MONITOR_HPP_

#include <memory>
#include <vector>
#include <chrono>
#include <unordered_map>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "std_msgs/msg/bool.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace loader_global_planner
{

/**
 * @brief 动态障碍物类型
 */
enum class DynamicObstacleType
{
  UNKNOWN,
  VEHICLE,        // 车辆
  PERSON,         // 人员
  OTHER_LOADER,   // 其他装载机
  FALLING_OBJECT  // 掉落物体
};

/**
 * @brief 动态障碍物信息
 */
struct DynamicObstacle
{
  std::string id;
  DynamicObstacleType type;
  geometry_msgs::msg::Pose pose;
  geometry_msgs::msg::Twist velocity;
  double radius;
  double confidence;
  std::chrono::steady_clock::time_point last_seen;
  std::vector<geometry_msgs::msg::Pose> predicted_trajectory;
};

/**
 * @brief 安全级别枚举
 */
enum class SafetyLevel
{
  SAFE,           // 安全
  CAUTION,        // 注意
  WARNING,        // 警告
  DANGER,         // 危险
  EMERGENCY_STOP  // 紧急停止
};

/**
 * @brief 安全事件类型
 */
enum class SafetyEventType
{
  OBSTACLE_DETECTED,
  COLLISION_RISK,
  PATH_BLOCKED,
  BLIND_SPOT_WARNING,
  EQUIPMENT_MALFUNCTION,
  WEATHER_CONDITION
};

/**
 * @brief 安全事件信息
 */
struct SafetyEvent
{
  SafetyEventType type;
  SafetyLevel level;
  std::string description;
  geometry_msgs::msg::Pose location;
  std::chrono::steady_clock::time_point timestamp;
  double risk_score;
};

/**
 * @brief 装载机安全监控系统
 */
class LoaderSafetyMonitor
{
public:
  LoaderSafetyMonitor(rclcpp::Node::SharedPtr node);
  ~LoaderSafetyMonitor() = default;

  /**
   * @brief 初始化安全监控系统
   */
  void initialize();

  /**
   * @brief 更新当前位置和速度
   */
  void updateCurrentState(
    const geometry_msgs::msg::PoseStamped & current_pose,
    const geometry_msgs::msg::Twist & current_velocity);

  /**
   * @brief 更新计划路径
   */
  void updatePlannedPath(const nav_msgs::msg::Path & path);

  /**
   * @brief 检查路径安全性
   */
  SafetyLevel checkPathSafety(const nav_msgs::msg::Path & path);

  /**
   * @brief 实时安全监控
   */
  SafetyLevel performSafetyCheck();

  /**
   * @brief 动态避障路径规划
   */
  nav_msgs::msg::Path planEmergencyAvoidance(
    const geometry_msgs::msg::PoseStamped & current_pose,
    const std::vector<DynamicObstacle> & obstacles);

  /**
   * @brief 获取当前检测到的动态障碍物
   */
  std::vector<DynamicObstacle> getDynamicObstacles() const;

  /**
   * @brief 获取当前安全级别
   */
  SafetyLevel getCurrentSafetyLevel() const;

  /**
   * @brief 获取最近的安全事件
   */
  std::vector<SafetyEvent> getRecentSafetyEvents() const;

  /**
   * @brief 是否应该紧急停止
   */
  bool shouldEmergencyStop() const;

protected:
  /**
   * @brief 激光雷达数据回调
   */
  void laserScanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);

  /**
   * @brief 点云数据回调
   */
  void pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  /**
   * @brief 检测动态障碍物
   */
  std::vector<DynamicObstacle> detectDynamicObstacles();

  /**
   * @brief 跟踪动态障碍物
   */
  void trackDynamicObstacles(std::vector<DynamicObstacle> & detected_obstacles);

  /**
   * @brief 预测障碍物轨迹
   */
  void predictObstacleTrajectories();

  /**
   * @brief 评估碰撞风险
   */
  double assessCollisionRisk(
    const nav_msgs::msg::Path & path,
    const DynamicObstacle & obstacle);

  /**
   * @brief 计算到达时间
   */
  double calculateTimeToReach(
    const geometry_msgs::msg::Pose & start,
    const geometry_msgs::msg::Pose & target,
    double speed);

  /**
   * @brief 检查盲点
   */
  bool checkBlindSpots(const geometry_msgs::msg::PoseStamped & current_pose);

  /**
   * @brief 监控设备状态
   */
  void monitorEquipmentStatus();

  /**
   * @brief 生成安全事件
   */
  void generateSafetyEvent(
    SafetyEventType type,
    SafetyLevel level,
    const std::string & description,
    const geometry_msgs::msg::Pose & location);

  /**
   * @brief 发布安全可视化
   */
  void publishSafetyVisualization();

  /**
   * @brief 计算安全距离
   */
  double calculateSafetyDistance(
    double current_speed,
    double max_deceleration,
    double safety_margin);

  /**
   * @brief 检查装载机稳定性
   */
  bool checkStability(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity);

private:
  rclcpp::Node::SharedPtr node_;
  
  // 订阅器
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_sub_;
  
  // 发布器
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr emergency_stop_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr safety_marker_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr avoidance_path_pub_;
  
  // 定时器
  rclcpp::TimerBase::SharedPtr safety_check_timer_;
  
  // 当前状态
  geometry_msgs::msg::PoseStamped current_pose_;
  geometry_msgs::msg::Twist current_velocity_;
  nav_msgs::msg::Path planned_path_;
  SafetyLevel current_safety_level_;
  
  // 动态障碍物跟踪
  std::vector<DynamicObstacle> tracked_obstacles_;
  std::unordered_map<std::string, std::chrono::steady_clock::time_point> obstacle_last_update_;
  
  // 安全事件历史
  std::vector<SafetyEvent> safety_events_;
  
  // 传感器数据
  sensor_msgs::msg::LaserScan::SharedPtr latest_laser_scan_;
  sensor_msgs::msg::PointCloud2::SharedPtr latest_point_cloud_;
  
  // 安全参数
  double max_detection_range_;
  double min_safety_distance_;
  double emergency_brake_distance_;
  double max_safe_speed_;
  double collision_prediction_time_;
  double obstacle_timeout_;
  
  // 装载机参数
  double loader_length_;
  double loader_width_;
  double loader_height_;
  double max_deceleration_;
  double reaction_time_;
  
  // 监控频率
  double safety_check_frequency_;
  
  bool emergency_stop_active_;
};

/**
 * @brief 动态避障路径规划器
 */
class DynamicAvoidancePlanner
{
public:
  DynamicAvoidancePlanner();
  ~DynamicAvoidancePlanner() = default;

  /**
   * @brief 规划避障路径
   */
  nav_msgs::msg::Path planAvoidancePath(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    const std::vector<DynamicObstacle> & obstacles);

  /**
   * @brief 规划紧急停车路径
   */
  nav_msgs::msg::Path planEmergencyStop(
    const geometry_msgs::msg::PoseStamped & current_pose,
    const geometry_msgs::msg::Twist & current_velocity);

  /**
   * @brief 规划绕行路径
   */
  nav_msgs::msg::Path planDetourPath(
    const nav_msgs::msg::Path & original_path,
    const std::vector<DynamicObstacle> & obstacles);

protected:
  /**
   * @brief 计算避障向量
   */
  geometry_msgs::msg::Vector3 calculateAvoidanceVector(
    const geometry_msgs::msg::Pose & robot_pose,
    const DynamicObstacle & obstacle);

  /**
   * @brief 评估路径风险
   */
  double evaluatePathRisk(
    const nav_msgs::msg::Path & path,
    const std::vector<DynamicObstacle> & obstacles);

  /**
   * @brief 优化避障路径
   */
  nav_msgs::msg::Path optimizeAvoidancePath(
    const nav_msgs::msg::Path & initial_path);

private:
  double avoidance_radius_;
  double safety_margin_;
  double max_avoidance_angle_;
  int path_resolution_;
};

}  // namespace loader_global_planner

#endif  // SAFETY_MONITOR_HPP_