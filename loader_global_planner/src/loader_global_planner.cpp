#include "loader_global_planner/loader_global_planner.hpp"

#include <algorithm>
#include <cmath>
#include <queue>
#include <memory>
#include <string>
#include <vector>

#include "nav2_util/node_utils.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "tf2/utils.h"

namespace loader_global_planner
{

void LoaderGlobalPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("Failed to lock node");
  }

  name_ = name;
  tf_ = tf;
  costmap_ = costmap_ros;
  costmap_2d_ = costmap_->getCostmap();
  global_frame_ = costmap_->getGlobalFrameID();

  // 声明和获取参数
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".tolerance", rclcpp::ParameterValue(0.5));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".use_final_approach_orientation", rclcpp::ParameterValue(false));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".planner_type", rclcpp::ParameterValue("hybrid_astar"));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".safety_margin", rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".obstacle_clearance", rclcpp::ParameterValue(2.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".max_planning_time", rclcpp::ParameterValue(10.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".max_iterations", rclcpp::ParameterValue(100000));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".path_resolution", rclcpp::ParameterValue(0.1));

  // 装载机运动学参数
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".loader.max_speed", rclcpp::ParameterValue(5.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".loader.max_acceleration", rclcpp::ParameterValue(2.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".loader.max_deceleration", rclcpp::ParameterValue(3.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".loader.max_angular_speed", rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".loader.min_turning_radius", rclcpp::ParameterValue(6.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".loader.wheelbase", rclcpp::ParameterValue(3.5));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".loader.width", rclcpp::ParameterValue(2.8));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".loader.height", rclcpp::ParameterValue(3.2));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".loader.bucket_length", rclcpp::ParameterValue(2.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".loader.bucket_width", rclcpp::ParameterValue(2.5));

  // 获取参数值
  node->get_parameter(name_ + ".tolerance", tolerance_);
  node->get_parameter(name_ + ".use_final_approach_orientation", use_final_approach_orientation_);
  node->get_parameter(name_ + ".planner_type", planner_type_);
  node->get_parameter(name_ + ".safety_margin", safety_margin_);
  node->get_parameter(name_ + ".obstacle_clearance", obstacle_clearance_);
  node->get_parameter(name_ + ".max_planning_time", max_planning_time_);
  node->get_parameter(name_ + ".max_iterations", max_iterations_);
  node->get_parameter(name_ + ".path_resolution", path_resolution_);

  // 装载机参数
  node->get_parameter(name_ + ".loader.max_speed", loader_kinematics_.max_speed);
  node->get_parameter(name_ + ".loader.max_acceleration", loader_kinematics_.max_acceleration);
  node->get_parameter(name_ + ".loader.max_deceleration", loader_kinematics_.max_deceleration);
  node->get_parameter(name_ + ".loader.max_angular_speed", loader_kinematics_.max_angular_speed);
  node->get_parameter(name_ + ".loader.min_turning_radius", loader_kinematics_.min_turning_radius);
  node->get_parameter(name_ + ".loader.wheelbase", loader_kinematics_.wheelbase);
  node->get_parameter(name_ + ".loader.width", loader_kinematics_.width);
  node->get_parameter(name_ + ".loader.height", loader_kinematics_.height);
  node->get_parameter(name_ + ".loader.bucket_length", loader_kinematics_.bucket_length);
  node->get_parameter(name_ + ".loader.bucket_width", loader_kinematics_.bucket_width);

  // 前后悬计算
  loader_kinematics_.front_overhang = loader_kinematics_.bucket_length;
  loader_kinematics_.rear_overhang = 1.5;  // 默认后悬

  // 创建发布器
  plan_publisher_ = node->create_publisher<nav_msgs::msg::Path>("plan", 1);
  marker_publisher_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(
    "planning_markers", 1);

  RCLCPP_INFO(
    node->get_logger(), "LoaderGlobalPlanner configured with planner type: %s",
    planner_type_.c_str());
}

void LoaderGlobalPlanner::cleanup()
{
  RCLCPP_INFO(
    node_.lock()->get_logger(), "CleaningUp plugin %s of type LoaderGlobalPlanner",
    name_.c_str());
  plan_publisher_.reset();
  marker_publisher_.reset();
}

void LoaderGlobalPlanner::activate()
{
  RCLCPP_INFO(
    node_.lock()->get_logger(), "Activating plugin %s of type LoaderGlobalPlanner",
    name_.c_str());
  plan_publisher_->on_activate();
  marker_publisher_->on_activate();
}

void LoaderGlobalPlanner::deactivate()
{
  RCLCPP_INFO(
    node_.lock()->get_logger(), "Deactivating plugin %s of type LoaderGlobalPlanner",
    name_.c_str());
  plan_publisher_->on_deactivate();
  marker_publisher_->on_deactivate();
}

nav_msgs::msg::Path LoaderGlobalPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  nav_msgs::msg::Path path;
  path.header.stamp = node_.lock()->now();
  path.header.frame_id = global_frame_;

  // 检查起点和终点是否在有效范围内
  if (!costmap_2d_->worldToMap(start.pose.position.x, start.pose.position.y, 
                               start.pose.position.x, start.pose.position.y) ||
      !costmap_2d_->worldToMap(goal.pose.position.x, goal.pose.position.y,
                               goal.pose.position.x, goal.pose.position.y)) {
    RCLCPP_WARN(node_.lock()->get_logger(), "Start or goal position is outside the map bounds");
    return path;
  }

  // 检查起点和终点是否无碰撞
  if (!isCollisionFree(start.pose, true) || !isCollisionFree(goal.pose, true)) {
    RCLCPP_WARN(node_.lock()->get_logger(), "Start or goal position is in collision");
    return path;
  }

  // 根据配置选择规划算法
  if (planner_type_ == "astar") {
    path = planWithAStar(start, goal);
  } else if (planner_type_ == "hybrid_astar") {
    path = planWithHybridAStar(start, goal);
  } else if (planner_type_ == "rrt_star") {
    path = planWithRRTStar(start, goal);
  } else {
    RCLCPP_ERROR(node_.lock()->get_logger(), "Unknown planner type: %s", planner_type_.c_str());
    return path;
  }

  // 路径平滑
  if (!path.poses.empty()) {
    path = smoothPath(path);
  }

  // 验证路径可行性
  if (!path.poses.empty() && !isPathFeasible(path)) {
    RCLCPP_WARN(node_.lock()->get_logger(), "Generated path is not feasible for loader");
    path.poses.clear();
  }

  // 发布路径
  if (plan_publisher_->is_activated()) {
    plan_publisher_->publish(path);
  }

  return path;
}

double LoaderGlobalPlanner::calculateLoaderCost(
  const geometry_msgs::msg::Pose & pose,
  const WorkTaskType & task_type)
{
  double cost = 0.0;
  
  // 基础地形代价
  unsigned int mx, my;
  if (costmap_2d_->worldToMap(pose.position.x, pose.position.y, mx, my)) {
    unsigned char costmap_cost = costmap_2d_->getCost(mx, my);
    
    // 将costmap代价转换为规划代价
    if (costmap_cost == nav2_costmap_2d::LETHAL_OBSTACLE) {
      return std::numeric_limits<double>::infinity();
    } else if (costmap_cost == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
      cost += 1000.0;  // 高代价但不是无限大
    } else {
      cost += static_cast<double>(costmap_cost) * 0.1;
    }
  }

  // 地形适应性评估
  cost += evaluateTerrainSuitability(pose);

  // 任务特定代价
  switch (task_type) {
    case WorkTaskType::LOADING:
      // 装载作业需要更稳定的地面
      cost += evaluateStability(pose) * 50.0;
      break;
    case WorkTaskType::DUMPING:
      // 倾倒作业需要考虑倾倒角度
      cost += evaluateDumpingSuitability(pose) * 30.0;
      break;
    case WorkTaskType::TRANSPORT:
      // 运输作业优化速度
      cost += evaluateSpeedSuitability(pose) * 20.0;
      break;
    default:
      break;
  }

  // 安全裕度代价
  cost += calculateSafetyMarginCost(pose);

  return cost;
}

bool LoaderGlobalPlanner::isCollisionFree(
  const geometry_msgs::msg::Pose & pose,
  bool include_bucket)
{
  // 计算装载机的轮廓点
  std::vector<geometry_msgs::msg::Point> footprint = calculateLoaderFootprint(pose, include_bucket);
  
  // 检查每个轮廓点是否与障碍物碰撞
  for (const auto & point : footprint) {
    unsigned int mx, my;
    if (!costmap_2d_->worldToMap(point.x, point.y, mx, my)) {
      return false;  // 超出地图边界
    }
    
    unsigned char cost = costmap_2d_->getCost(mx, my);
    if (cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
      return false;  // 碰撞
    }
  }
  
  return true;
}

double LoaderGlobalPlanner::calculateTurningCost(
  const geometry_msgs::msg::Pose & from,
  const geometry_msgs::msg::Pose & to)
{
  // 计算航向角变化
  double from_yaw = tf2::getYaw(from.orientation);
  double to_yaw = tf2::getYaw(to.orientation);
  double delta_yaw = std::abs(to_yaw - from_yaw);
  
  // 规范化到[-π, π]
  while (delta_yaw > M_PI) {
    delta_yaw -= 2.0 * M_PI;
  }
  delta_yaw = std::abs(delta_yaw);
  
  // 检查转弯半径约束
  double distance = std::sqrt(
    std::pow(to.position.x - from.position.x, 2) +
    std::pow(to.position.y - from.position.y, 2));
  
  if (distance > 0 && delta_yaw > 0.1) {  // 如果有显著转弯
    double required_radius = distance / (2.0 * std::sin(delta_yaw / 2.0));
    if (required_radius < loader_kinematics_.min_turning_radius) {
      return std::numeric_limits<double>::infinity();  // 不可达
    }
  }
  
  // 转弯代价与角度变化成正比
  return delta_yaw * 10.0;
}

double LoaderGlobalPlanner::evaluateTerrainSuitability(const geometry_msgs::msg::Pose & pose)
{
  // 这里可以集成更高级的地形分析
  // 目前基于costmap的梯度来评估地形复杂度
  
  unsigned int mx, my;
  if (!costmap_2d_->worldToMap(pose.position.x, pose.position.y, mx, my)) {
    return 1000.0;  // 超出边界的高代价
  }
  
  double terrain_cost = 0.0;
  
  // 计算周围区域的代价梯度
  const int window_size = 3;
  double total_cost = 0.0;
  int valid_cells = 0;
  
  for (int dx = -window_size; dx <= window_size; ++dx) {
    for (int dy = -window_size; dy <= window_size; ++dy) {
      unsigned int nx = mx + dx;
      unsigned int ny = my + dy;
      
      if (nx < costmap_2d_->getSizeInCellsX() && ny < costmap_2d_->getSizeInCellsY()) {
        total_cost += costmap_2d_->getCost(nx, ny);
        valid_cells++;
      }
    }
  }
  
  if (valid_cells > 0) {
    double avg_cost = total_cost / valid_cells;
    terrain_cost = avg_cost * 0.1;  // 地形复杂度代价
  }
  
  return terrain_cost;
}

std::vector<geometry_msgs::msg::Point> LoaderGlobalPlanner::calculateLoaderFootprint(
  const geometry_msgs::msg::Pose & pose,
  bool include_bucket)
{
  std::vector<geometry_msgs::msg::Point> footprint;
  
  double yaw = tf2::getYaw(pose.orientation);
  double cos_yaw = std::cos(yaw);
  double sin_yaw = std::sin(yaw);
  
  // 车身四个角点
  double half_width = loader_kinematics_.width / 2.0;
  double front_length = loader_kinematics_.wheelbase / 2.0 + loader_kinematics_.front_overhang;
  double rear_length = loader_kinematics_.wheelbase / 2.0 + loader_kinematics_.rear_overhang;
  
  std::vector<std::pair<double, double>> local_points = {
    {front_length, half_width},   // 右前
    {front_length, -half_width},  // 左前
    {-rear_length, -half_width},  // 左后
    {-rear_length, half_width}    // 右后
  };
  
  // 如果包含铲斗，添加铲斗轮廓
  if (include_bucket) {
    double bucket_front = front_length + loader_kinematics_.bucket_length;
    double bucket_half_width = loader_kinematics_.bucket_width / 2.0;
    
    local_points.insert(local_points.begin(), {
      {bucket_front, bucket_half_width},   // 铲斗右前
      {bucket_front, -bucket_half_width}   // 铲斗左前
    });
  }
  
  // 转换到全局坐标系
  for (const auto & local_point : local_points) {
    geometry_msgs::msg::Point global_point;
    global_point.x = pose.position.x + local_point.first * cos_yaw - local_point.second * sin_yaw;
    global_point.y = pose.position.y + local_point.first * sin_yaw + local_point.second * cos_yaw;
    global_point.z = pose.position.z;
    footprint.push_back(global_point);
  }
  
  return footprint;
}

double LoaderGlobalPlanner::evaluateStability(const geometry_msgs::msg::Pose & pose)
{
  // 评估装载机在该位置的稳定性
  // 这里可以基于地形坡度、载重等因素
  return 0.0;  // 简化实现
}

double LoaderGlobalPlanner::evaluateDumpingSuitability(const geometry_msgs::msg::Pose & pose)
{
  // 评估倾倒作业的适宜性
  // 考虑倾倒角度、空间要求等
  return 0.0;  // 简化实现
}

double LoaderGlobalPlanner::evaluateSpeedSuitability(const geometry_msgs::msg::Pose & pose)
{
  // 评估运输速度的适宜性
  // 基于地形平整度、路面条件等
  return 0.0;  // 简化实现
}

double LoaderGlobalPlanner::calculateSafetyMarginCost(const geometry_msgs::msg::Pose & pose)
{
  // 计算安全裕度代价
  // 距离障碍物越近，代价越高
  double min_distance = std::numeric_limits<double>::max();
  
  unsigned int mx, my;
  if (!costmap_2d_->worldToMap(pose.position.x, pose.position.y, mx, my)) {
    return 1000.0;
  }
  
  // 在周围区域搜索障碍物
  int search_radius = static_cast<int>(obstacle_clearance_ / costmap_2d_->getResolution());
  
  for (int dx = -search_radius; dx <= search_radius; ++dx) {
    for (int dy = -search_radius; dy <= search_radius; ++dy) {
      unsigned int nx = mx + dx;
      unsigned int ny = my + dy;
      
      if (nx < costmap_2d_->getSizeInCellsX() && ny < costmap_2d_->getSizeInCellsY()) {
        if (costmap_2d_->getCost(nx, ny) >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
          double distance = std::sqrt(dx * dx + dy * dy) * costmap_2d_->getResolution();
          min_distance = std::min(min_distance, distance);
        }
      }
    }
  }
  
  if (min_distance < safety_margin_) {
    return 100.0 * (safety_margin_ - min_distance) / safety_margin_;
  }
  
  return 0.0;
}

void LoaderGlobalPlanner::setLoaderKinematics(const LoaderKinematics & kinematics)
{
  loader_kinematics_ = kinematics;
}

void LoaderGlobalPlanner::updateWorkZoneMap(const nav_msgs::msg::OccupancyGrid & zone_map)
{
  work_zone_map_ = zone_map;
  // 这里可以添加工作区域地图的处理逻辑
}

}  // namespace loader_global_planner

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(loader_global_planner::LoaderGlobalPlanner, nav2_core::GlobalPlanner)