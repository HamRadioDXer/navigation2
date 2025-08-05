#include "loader_global_planner/loader_global_planner.hpp"
#include <algorithm>
#include <numeric>

namespace loader_global_planner
{

std::vector<nav_msgs::msg::Path> LoaderGlobalPlanner::planMultipleTargets(
  const geometry_msgs::msg::PoseStamped & start,
  const std::vector<WorkPoint> & work_points)
{
  std::vector<nav_msgs::msg::Path> paths;
  
  if (work_points.empty()) {
    RCLCPP_WARN(node_.lock()->get_logger(), "No work points provided for multi-target planning");
    return paths;
  }
  
  // 优化工作点访问顺序
  std::vector<WorkPoint> optimized_sequence = optimizeWorkSequence(start, work_points);
  
  geometry_msgs::msg::PoseStamped current_start = start;
  
  // 为每个工作点规划路径
  for (size_t i = 0; i < optimized_sequence.size(); ++i) {
    const auto& work_point = optimized_sequence[i];
    
    if (!work_point.is_accessible) {
      RCLCPP_WARN(node_.lock()->get_logger(), 
                  "Skipping inaccessible work point in zone: %s", work_point.zone_id.c_str());
      continue;
    }
    
    geometry_msgs::msg::PoseStamped goal;
    goal.header = current_start.header;
    goal.pose = work_point.pose;
    
    // 根据任务类型调整规划参数
    adjustPlannerForTask(work_point.task_type);
    
    // 规划到工作点的路径
    nav_msgs::msg::Path path = createPlan(current_start, goal);
    
    if (path.poses.empty()) {
      RCLCPP_ERROR(node_.lock()->get_logger(), 
                   "Failed to plan path to work point %zu in zone: %s", 
                   i, work_point.zone_id.c_str());
      continue;
    }
    
    // 添加任务特定的路径后处理
    path = addTaskSpecificWaypoints(path, work_point);
    
    paths.push_back(path);
    
    // 更新下一次规划的起点
    if (!path.poses.empty()) {
      current_start.pose = path.poses.back().pose;
    }
    
    RCLCPP_INFO(node_.lock()->get_logger(), 
                "Planned path to work point %zu (%s) with %zu poses", 
                i, workTaskTypeToString(work_point.task_type).c_str(), path.poses.size());
  }
  
  // 优化整体路径连接
  paths = optimizePathConnections(paths);
  
  return paths;
}

std::vector<WorkPoint> LoaderGlobalPlanner::optimizeWorkSequence(
  const geometry_msgs::msg::PoseStamped & start,
  const std::vector<WorkPoint> & work_points)
{
  if (work_points.size() <= 1) {
    return work_points;
  }
  
  // 按任务类型和优先级分组
  std::vector<WorkPoint> loading_points, dumping_points, transport_points, other_points;
  
  for (const auto& point : work_points) {
    if (!point.is_accessible) continue;
    
    switch (point.task_type) {
      case WorkTaskType::LOADING:
        loading_points.push_back(point);
        break;
      case WorkTaskType::DUMPING:
        dumping_points.push_back(point);
        break;
      case WorkTaskType::TRANSPORT:
        transport_points.push_back(point);
        break;
      default:
        other_points.push_back(point);
        break;
    }
  }
  
  // 对每个组内按优先级排序
  auto priority_comparator = [](const WorkPoint& a, const WorkPoint& b) {
    return a.priority > b.priority;  // 高优先级在前
  };
  
  std::sort(loading_points.begin(), loading_points.end(), priority_comparator);
  std::sort(dumping_points.begin(), dumping_points.end(), priority_comparator);
  std::sort(transport_points.begin(), transport_points.end(), priority_comparator);
  std::sort(other_points.begin(), other_points.end(), priority_comparator);
  
  // 构建优化的工作序列
  std::vector<WorkPoint> optimized_sequence;
  
  // 装载机典型工作流程：装载 -> 运输 -> 倾倒 -> 返回
  while (!loading_points.empty() || !transport_points.empty() || 
         !dumping_points.empty() || !other_points.empty()) {
    
    // 优先处理装载任务
    if (!loading_points.empty()) {
      auto best_loading = findClosestWorkPoint(
        optimized_sequence.empty() ? start.pose : optimized_sequence.back().pose, 
        loading_points);
      optimized_sequence.push_back(*best_loading);
      loading_points.erase(best_loading);
    }
    
    // 然后是运输任务
    if (!transport_points.empty()) {
      auto best_transport = findClosestWorkPoint(
        optimized_sequence.back().pose, transport_points);
      optimized_sequence.push_back(*best_transport);
      transport_points.erase(best_transport);
    }
    
    // 接着是倾倒任务
    if (!dumping_points.empty()) {
      auto best_dumping = findClosestWorkPoint(
        optimized_sequence.back().pose, dumping_points);
      optimized_sequence.push_back(*best_dumping);
      dumping_points.erase(best_dumping);
    }
    
    // 最后处理其他任务
    if (!other_points.empty()) {
      auto best_other = findClosestWorkPoint(
        optimized_sequence.back().pose, other_points);
      optimized_sequence.push_back(*best_other);
      other_points.erase(best_other);
    }
  }
  
  // 使用TSP算法进一步优化（针对同类型任务）
  optimized_sequence = applyTSPOptimization(start.pose, optimized_sequence);
  
  return optimized_sequence;
}

std::vector<WorkPoint>::iterator LoaderGlobalPlanner::findClosestWorkPoint(
  const geometry_msgs::msg::Pose & reference_pose,
  std::vector<WorkPoint> & work_points)
{
  if (work_points.empty()) {
    return work_points.end();
  }
  
  auto closest = work_points.begin();
  double min_distance = calculateDistance(reference_pose, closest->pose);
  
  for (auto it = work_points.begin(); it != work_points.end(); ++it) {
    double distance = calculateDistance(reference_pose, it->pose);
    
    // 考虑优先级权重
    double weighted_distance = distance - it->priority * 10.0;  // 高优先级减少距离权重
    
    if (weighted_distance < min_distance) {
      min_distance = weighted_distance;
      closest = it;
    }
  }
  
  return closest;
}

std::vector<WorkPoint> LoaderGlobalPlanner::applyTSPOptimization(
  const geometry_msgs::msg::Pose & start_pose,
  const std::vector<WorkPoint> & work_points)
{
  if (work_points.size() <= 2) {
    return work_points;
  }
  
  // 使用近似TSP算法（最近邻居启发式）
  std::vector<WorkPoint> optimized;
  std::vector<bool> visited(work_points.size(), false);
  
  // 找到距离起点最近的工作点作为起始
  double min_dist = std::numeric_limits<double>::max();
  size_t start_idx = 0;
  
  for (size_t i = 0; i < work_points.size(); ++i) {
    double dist = calculateDistance(start_pose, work_points[i].pose);
    if (dist < min_dist) {
      min_dist = dist;
      start_idx = i;
    }
  }
  
  size_t current_idx = start_idx;
  optimized.push_back(work_points[current_idx]);
  visited[current_idx] = true;
  
  // 贪心选择最近的未访问节点
  for (size_t count = 1; count < work_points.size(); ++count) {
    double min_distance = std::numeric_limits<double>::max();
    size_t next_idx = 0;
    
    for (size_t i = 0; i < work_points.size(); ++i) {
      if (visited[i]) continue;
      
      double distance = calculateDistance(work_points[current_idx].pose, work_points[i].pose);
      
      // 任务类型连续性奖励
      if (work_points[current_idx].task_type == work_points[i].task_type) {
        distance *= 0.8;  // 20%的奖励
      }
      
      if (distance < min_distance) {
        min_distance = distance;
        next_idx = i;
      }
    }
    
    current_idx = next_idx;
    optimized.push_back(work_points[current_idx]);
    visited[current_idx] = true;
  }
  
  return optimized;
}

void LoaderGlobalPlanner::adjustPlannerForTask(const WorkTaskType & task_type)
{
  // 根据任务类型调整规划参数
  switch (task_type) {
    case WorkTaskType::LOADING:
      // 装载作业需要更精确的定位
      tolerance_ = 0.2;
      safety_margin_ = 1.5;
      break;
      
    case WorkTaskType::DUMPING:
      // 倾倒作业需要更大的安全间距
      tolerance_ = 0.3;
      safety_margin_ = 2.0;
      break;
      
    case WorkTaskType::TRANSPORT:
      // 运输作业优化速度
      tolerance_ = 0.5;
      safety_margin_ = 1.0;
      break;
      
    default:
      // 默认参数
      tolerance_ = 0.5;
      safety_margin_ = 1.0;
      break;
  }
}

nav_msgs::msg::Path LoaderGlobalPlanner::addTaskSpecificWaypoints(
  const nav_msgs::msg::Path & base_path,
  const WorkPoint & work_point)
{
  nav_msgs::msg::Path enhanced_path = base_path;
  
  if (enhanced_path.poses.empty()) {
    return enhanced_path;
  }
  
  switch (work_point.task_type) {
    case WorkTaskType::LOADING:
      enhanced_path = addLoadingApproachWaypoints(enhanced_path, work_point);
      break;
      
    case WorkTaskType::DUMPING:
      enhanced_path = addDumpingApproachWaypoints(enhanced_path, work_point);
      break;
      
    case WorkTaskType::TRANSPORT:
      enhanced_path = addTransportOptimization(enhanced_path, work_point);
      break;
      
    default:
      break;
  }
  
  return enhanced_path;
}

nav_msgs::msg::Path LoaderGlobalPlanner::addLoadingApproachWaypoints(
  const nav_msgs::msg::Path & path,
  const WorkPoint & work_point)
{
  nav_msgs::msg::Path enhanced_path = path;
  
  if (enhanced_path.poses.empty()) {
    return enhanced_path;
  }
  
  // 在目标点前添加接近点
  geometry_msgs::msg::PoseStamped approach_pose = enhanced_path.poses.back();
  
  // 计算接近方向（从目标点向后退2米）
  double target_yaw = tf2::getYaw(work_point.pose.orientation);
  approach_pose.pose.position.x = work_point.pose.position.x - 2.0 * std::cos(target_yaw);
  approach_pose.pose.position.y = work_point.pose.position.y - 2.0 * std::sin(target_yaw);
  
  // 检查接近点是否可达
  if (isCollisionFree(approach_pose.pose, true)) {
    enhanced_path.poses.insert(enhanced_path.poses.end() - 1, approach_pose);
  }
  
  // 添加装载准备姿态
  geometry_msgs::msg::PoseStamped prep_pose = enhanced_path.poses.back();
  prep_pose.pose.position.x = work_point.pose.position.x - 0.5 * std::cos(target_yaw);
  prep_pose.pose.position.y = work_point.pose.position.y - 0.5 * std::sin(target_yaw);
  
  if (isCollisionFree(prep_pose.pose, false)) {  // 不考虑铲斗，准备伸展
    enhanced_path.poses.insert(enhanced_path.poses.end() - 1, prep_pose);
  }
  
  return enhanced_path;
}

nav_msgs::msg::Path LoaderGlobalPlanner::addDumpingApproachWaypoints(
  const nav_msgs::msg::Path & path,
  const WorkPoint & work_point)
{
  nav_msgs::msg::Path enhanced_path = path;
  
  if (enhanced_path.poses.empty()) {
    return enhanced_path;
  }
  
  // 添加倾倒前的减速点
  geometry_msgs::msg::PoseStamped slowdown_pose = enhanced_path.poses.back();
  
  double target_yaw = tf2::getYaw(work_point.pose.orientation);
  slowdown_pose.pose.position.x = work_point.pose.position.x - 3.0 * std::cos(target_yaw);
  slowdown_pose.pose.position.y = work_point.pose.position.y - 3.0 * std::sin(target_yaw);
  
  if (isCollisionFree(slowdown_pose.pose, true)) {
    enhanced_path.poses.insert(enhanced_path.poses.end() - 1, slowdown_pose);
  }
  
  // 添加倾倒后的退出点
  geometry_msgs::msg::PoseStamped exit_pose;
  exit_pose.header = enhanced_path.header;
  exit_pose.pose.position.x = work_point.pose.position.x - 2.0 * std::cos(target_yaw);
  exit_pose.pose.position.y = work_point.pose.position.y - 2.0 * std::sin(target_yaw);
  exit_pose.pose.orientation = work_point.pose.orientation;
  
  if (isCollisionFree(exit_pose.pose, false)) {
    enhanced_path.poses.push_back(exit_pose);
  }
  
  return enhanced_path;
}

nav_msgs::msg::Path LoaderGlobalPlanner::addTransportOptimization(
  const nav_msgs::msg::Path & path,
  const WorkPoint & work_point)
{
  nav_msgs::msg::Path optimized_path = path;
  
  // 为运输路径添加速度提示（通过路径点间距优化）
  if (optimized_path.poses.size() > 2) {
    // 在直线段增加点间距，在转弯处减少点间距
    std::vector<geometry_msgs::msg::PoseStamped> refined_poses;
    refined_poses.push_back(optimized_path.poses[0]);
    
    for (size_t i = 1; i < optimized_path.poses.size() - 1; ++i) {
      double turning_angle = calculateTurningAngle(
        optimized_path.poses[i-1].pose,
        optimized_path.poses[i].pose,
        optimized_path.poses[i+1].pose);
      
      refined_poses.push_back(optimized_path.poses[i]);
      
      // 在转弯前添加减速点
      if (turning_angle > M_PI / 6) {  // 转弯角度大于30度
        geometry_msgs::msg::PoseStamped slowdown_pose = optimized_path.poses[i];
        // 在转弯点前插入减速点
        refined_poses.insert(refined_poses.end() - 1, slowdown_pose);
      }
    }
    
    refined_poses.push_back(optimized_path.poses.back());
    optimized_path.poses = refined_poses;
  }
  
  return optimized_path;
}

std::vector<nav_msgs::msg::Path> LoaderGlobalPlanner::optimizePathConnections(
  const std::vector<nav_msgs::msg::Path> & paths)
{
  std::vector<nav_msgs::msg::Path> optimized_paths = paths;
  
  // 优化相邻路径之间的连接
  for (size_t i = 1; i < optimized_paths.size(); ++i) {
    if (optimized_paths[i-1].poses.empty() || optimized_paths[i].poses.empty()) {
      continue;
    }
    
    geometry_msgs::msg::Pose end_pose = optimized_paths[i-1].poses.back().pose;
    geometry_msgs::msg::Pose start_pose = optimized_paths[i].poses.front().pose;
    
    // 检查是否需要连接路径
    double connection_distance = calculateDistance(end_pose, start_pose);
    
    if (connection_distance > 1.0) {  // 如果间距大于1米，添加连接路径
      nav_msgs::msg::Path connection_path = planConnectionPath(end_pose, start_pose);
      
      if (!connection_path.poses.empty()) {
        // 移除重复点并合并路径
        if (!optimized_paths[i-1].poses.empty()) {
          connection_path.poses.erase(connection_path.poses.begin());
        }
        if (!connection_path.poses.empty()) {
          connection_path.poses.pop_back();
        }
        
        // 插入连接路径
        optimized_paths[i-1].poses.insert(
          optimized_paths[i-1].poses.end(),
          connection_path.poses.begin(),
          connection_path.poses.end());
      }
    }
  }
  
  return optimized_paths;
}

nav_msgs::msg::Path LoaderGlobalPlanner::planConnectionPath(
  const geometry_msgs::msg::Pose & start_pose,
  const geometry_msgs::msg::Pose & end_pose)
{
  geometry_msgs::msg::PoseStamped start_stamped, end_stamped;
  start_stamped.header.frame_id = global_frame_;
  start_stamped.header.stamp = node_.lock()->now();
  start_stamped.pose = start_pose;
  
  end_stamped.header = start_stamped.header;
  end_stamped.pose = end_pose;
  
  // 使用简单的直线连接（在实际应用中可能需要更复杂的规划）
  return createPlan(start_stamped, end_stamped);
}

double LoaderGlobalPlanner::calculateDistance(
  const geometry_msgs::msg::Pose & pose1,
  const geometry_msgs::msg::Pose & pose2)
{
  double dx = pose2.position.x - pose1.position.x;
  double dy = pose2.position.y - pose1.position.y;
  return std::sqrt(dx * dx + dy * dy);
}

double LoaderGlobalPlanner::calculateTurningAngle(
  const geometry_msgs::msg::Pose & pose1,
  const geometry_msgs::msg::Pose & pose2,
  const geometry_msgs::msg::Pose & pose3)
{
  // 计算向量
  double v1_x = pose2.position.x - pose1.position.x;
  double v1_y = pose2.position.y - pose1.position.y;
  double v2_x = pose3.position.x - pose2.position.x;
  double v2_y = pose3.position.y - pose2.position.y;
  
  // 计算角度
  double dot_product = v1_x * v2_x + v1_y * v2_y;
  double v1_mag = std::sqrt(v1_x * v1_x + v1_y * v1_y);
  double v2_mag = std::sqrt(v2_x * v2_x + v2_y * v2_y);
  
  if (v1_mag < 1e-6 || v2_mag < 1e-6) {
    return 0.0;
  }
  
  double cos_angle = dot_product / (v1_mag * v2_mag);
  cos_angle = std::max(-1.0, std::min(1.0, cos_angle));  // 限制范围
  
  return std::acos(cos_angle);
}

std::string LoaderGlobalPlanner::workTaskTypeToString(const WorkTaskType & task_type)
{
  switch (task_type) {
    case WorkTaskType::LOADING:
      return "LOADING";
    case WorkTaskType::DUMPING:
      return "DUMPING";
    case WorkTaskType::TRANSPORT:
      return "TRANSPORT";
    case WorkTaskType::RETURN:
      return "RETURN";
    case WorkTaskType::IDLE:
      return "IDLE";
    default:
      return "UNKNOWN";
  }
}

// 工作区域地图处理功能
void LoaderGlobalPlanner::processWorkZoneMap()
{
  if (work_zone_map_.data.empty()) {
    return;
  }
  
  // 分析工作区域
  analyzeWorkZones();
  
  // 更新工作点的可访问性
  updateWorkPointAccessibility();
  
  // 生成动态障碍物预测
  generateDynamicObstaclePrediction();
}

void LoaderGlobalPlanner::analyzeWorkZones()
{
  // 基于占用栅格地图分析不同工作区域的特性
  const auto& map_data = work_zone_map_.data;
  int width = work_zone_map_.info.width;
  int height = work_zone_map_.info.height;
  double resolution = work_zone_map_.info.resolution;
  
  // 识别装载区域（通常是原料堆放区）
  std::vector<std::pair<int, int>> loading_zones;
  
  // 识别倾倒区域（通常是目标堆放区或车辆装载区）
  std::vector<std::pair<int, int>> dumping_zones;
  
  // 识别运输通道
  std::vector<std::pair<int, int>> transport_corridors;
  
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      int index = y * width + x;
      int8_t cell_value = map_data[index];
      
      // 根据地图值分类区域
      if (cell_value == 0) {  // 自由空间
        // 分析周围环境确定区域类型
        int free_neighbors = countFreeNeighbors(x, y, width, height, map_data);
        
        if (free_neighbors > 6) {  // 开阔区域，适合作为工作区
          // 进一步分析确定是装载区还是倾倒区
          if (isNearMaterialPile(x, y, width, height, map_data)) {
            loading_zones.emplace_back(x, y);
          } else if (isNearAccessRoad(x, y, width, height, map_data)) {
            dumping_zones.emplace_back(x, y);
          }
        } else if (free_neighbors > 3) {  // 通道区域
          transport_corridors.emplace_back(x, y);
        }
      }
    }
  }
  
  RCLCPP_INFO(node_.lock()->get_logger(), 
              "Analyzed work zones: %zu loading zones, %zu dumping zones, %zu transport corridors",
              loading_zones.size(), dumping_zones.size(), transport_corridors.size());
}

void LoaderGlobalPlanner::updateWorkPointAccessibility()
{
  for (auto& work_point : work_points_) {
    // 检查工作点是否在可达区域内
    unsigned int mx, my;
    if (costmap_2d_->worldToMap(work_point.pose.position.x, work_point.pose.position.y, mx, my)) {
      unsigned char cost = costmap_2d_->getCost(mx, my);
      
      if (cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
        work_point.is_accessible = false;
      } else {
        // 进一步检查装载机是否能够安全到达该点
        work_point.is_accessible = isCollisionFree(work_point.pose, true);
      }
    } else {
      work_point.is_accessible = false;
    }
  }
}

void LoaderGlobalPlanner::generateDynamicObstaclePrediction()
{
  // 基于历史数据和当前工作模式预测动态障碍物
  // 这里实现简化版本，实际应用中可能需要更复杂的机器学习模型
  
  auto current_time = node_.lock()->now();
  
  // 预测其他装载机的移动路径
  // 预测运输车辆的到达时间
  // 预测工作人员的活动区域
  
  // 更新costmap以反映预测的动态障碍物
  // 这需要与costmap插件协调实现
}

int LoaderGlobalPlanner::countFreeNeighbors(
  int x, int y, int width, int height, const std::vector<int8_t>& map_data)
{
  int free_count = 0;
  
  for (int dy = -1; dy <= 1; ++dy) {
    for (int dx = -1; dx <= 1; ++dx) {
      if (dx == 0 && dy == 0) continue;
      
      int nx = x + dx;
      int ny = y + dy;
      
      if (nx >= 0 && nx < width && ny >= 0 && ny < height) {
        int index = ny * width + nx;
        if (map_data[index] == 0) {  // 自由空间
          free_count++;
        }
      }
    }
  }
  
  return free_count;
}

bool LoaderGlobalPlanner::isNearMaterialPile(
  int x, int y, int width, int height, const std::vector<int8_t>& map_data)
{
  // 检查周围是否有原料堆（高占用值区域）
  const int search_radius = 5;
  
  for (int dy = -search_radius; dy <= search_radius; ++dy) {
    for (int dx = -search_radius; dx <= search_radius; ++dx) {
      int nx = x + dx;
      int ny = y + dy;
      
      if (nx >= 0 && nx < width && ny >= 0 && ny < height) {
        int index = ny * width + nx;
        if (map_data[index] > 50) {  // 高占用值，可能是原料堆
          return true;
        }
      }
    }
  }
  
  return false;
}

bool LoaderGlobalPlanner::isNearAccessRoad(
  int x, int y, int width, int height, const std::vector<int8_t>& map_data)
{
  // 检查是否靠近道路（连续的自由空间）
  const int road_width_threshold = 3;
  
  // 检查水平方向
  int horizontal_free = 0;
  for (int dx = -road_width_threshold; dx <= road_width_threshold; ++dx) {
    int nx = x + dx;
    if (nx >= 0 && nx < width) {
      int index = y * width + nx;
      if (map_data[index] == 0) {
        horizontal_free++;
      }
    }
  }
  
  // 检查垂直方向
  int vertical_free = 0;
  for (int dy = -road_width_threshold; dy <= road_width_threshold; ++dy) {
    int ny = y + dy;
    if (ny >= 0 && ny < height) {
      int index = ny * width + x;
      if (map_data[index] == 0) {
        vertical_free++;
      }
    }
  }
  
  return (horizontal_free >= road_width_threshold * 2 || 
          vertical_free >= road_width_threshold * 2);
}

}  // namespace loader_global_planner