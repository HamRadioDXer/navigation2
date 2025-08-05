#ifndef LOADER_GLOBAL_PLANNER_HPP_
#define LOADER_GLOBAL_PLANNER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_util/robot_utils.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"

namespace loader_global_planner
{

/**
 * @brief 装载机运动学参数结构体
 */
struct LoaderKinematics
{
  double max_speed;           // 最大速度 (m/s)
  double max_acceleration;    // 最大加速度 (m/s^2)
  double max_deceleration;    // 最大减速度 (m/s^2)
  double max_angular_speed;   // 最大角速度 (rad/s)
  double min_turning_radius;  // 最小转弯半径 (m)
  double wheelbase;           // 轴距 (m)
  double front_overhang;      // 前悬 (m)
  double rear_overhang;       // 后悬 (m)
  double width;               // 车身宽度 (m)
  double height;              // 车身高度 (m)
  double bucket_length;       // 铲斗长度 (m)
  double bucket_width;        // 铲斗宽度 (m)
};

/**
 * @brief 工作任务类型枚举
 */
enum class WorkTaskType
{
  LOADING,      // 装载作业
  DUMPING,      // 倾倒作业
  TRANSPORT,    // 运输作业
  RETURN,       // 返回作业
  IDLE          // 空闲状态
};

/**
 * @brief 工作点结构体
 */
struct WorkPoint
{
  geometry_msgs::msg::Pose pose;
  WorkTaskType task_type;
  double priority;
  bool is_accessible;
  std::string zone_id;
};

/**
 * @brief 装载机全局路径规划器
 */
class LoaderGlobalPlanner : public nav2_core::GlobalPlanner
{
public:
  LoaderGlobalPlanner() = default;
  ~LoaderGlobalPlanner() = default;

  /**
   * @brief 配置规划器
   */
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  /**
   * @brief 清理资源
   */
  void cleanup() override;

  /**
   * @brief 激活规划器
   */
  void activate() override;

  /**
   * @brief 停用规划器
   */
  void deactivate() override;

  /**
   * @brief 创建路径规划
   */
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override;

  /**
   * @brief 多目标任务规划
   */
  std::vector<nav_msgs::msg::Path> planMultipleTargets(
    const geometry_msgs::msg::PoseStamped & start,
    const std::vector<WorkPoint> & work_points);

  /**
   * @brief 设置装载机运动学参数
   */
  void setLoaderKinematics(const LoaderKinematics & kinematics);

  /**
   * @brief 更新工作区域地图
   */
  void updateWorkZoneMap(const nav_msgs::msg::OccupancyGrid & zone_map);

protected:
  /**
   * @brief A*算法实现（针对装载机优化）
   */
  nav_msgs::msg::Path planWithAStar(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal);

  /**
   * @brief Hybrid A*算法实现
   */
  nav_msgs::msg::Path planWithHybridAStar(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal);

  /**
   * @brief RRT*算法实现
   */
  nav_msgs::msg::Path planWithRRTStar(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal);

  /**
   * @brief 路径平滑处理
   */
  nav_msgs::msg::Path smoothPath(const nav_msgs::msg::Path & raw_path);

  /**
   * @brief 计算装载机特定的代价函数
   */
  double calculateLoaderCost(
    const geometry_msgs::msg::Pose & pose,
    const WorkTaskType & task_type);

  /**
   * @brief 检查路径可行性
   */
  bool isPathFeasible(const nav_msgs::msg::Path & path);

  /**
   * @brief 碰撞检测
   */
  bool isCollisionFree(
    const geometry_msgs::msg::Pose & pose,
    bool include_bucket = true);

  /**
   * @brief 计算转弯代价
   */
  double calculateTurningCost(
    const geometry_msgs::msg::Pose & from,
    const geometry_msgs::msg::Pose & to);

  /**
   * @brief 地形适应性评估
   */
  double evaluateTerrainSuitability(const geometry_msgs::msg::Pose & pose);

private:
  // ROS2相关
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  nav2_costmap_2d::Costmap2D * costmap_2d_;
  std::string global_frame_, name_;

  // 装载机参数
  LoaderKinematics loader_kinematics_;
  
  // 规划参数
  double tolerance_;
  bool use_final_approach_orientation_;
  std::string planner_type_;  // "astar", "hybrid_astar", "rrt_star"
  
  // 工作区域相关
  nav_msgs::msg::OccupancyGrid work_zone_map_;
  std::vector<WorkPoint> work_points_;
  
  // 安全参数
  double safety_margin_;
  double obstacle_clearance_;
  bool enable_dynamic_obstacles_;
  
  // 性能参数
  double max_planning_time_;
  int max_iterations_;
  double path_resolution_;
  
  // 发布器
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr plan_publisher_;
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher_;
};

}  // namespace loader_global_planner

#endif  // LOADER_GLOBAL_PLANNER_HPP_