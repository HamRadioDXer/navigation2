#include "loader_global_planner/loader_global_planner.hpp"
#include <queue>
#include <unordered_set>
#include <random>
#include <algorithm>

namespace loader_global_planner
{

// Hybrid A* 节点结构
struct HybridNode
{
  double x, y, theta;
  double g_cost, h_cost;
  std::shared_ptr<HybridNode> parent;
  int grid_x, grid_y, theta_idx;
  
  double f_cost() const { return g_cost + h_cost; }
  
  std::string getKey() const {
    return std::to_string(grid_x) + "_" + std::to_string(grid_y) + "_" + std::to_string(theta_idx);
  }
};

// A* 节点结构
struct AStarNode
{
  int x, y;
  double g_cost, h_cost;
  std::shared_ptr<AStarNode> parent;
  
  double f_cost() const { return g_cost + h_cost; }
  
  std::string getKey() const {
    return std::to_string(x) + "_" + std::to_string(y);
  }
};

// RRT* 节点结构
struct RRTNode
{
  double x, y, theta;
  double cost;
  std::shared_ptr<RRTNode> parent;
  std::vector<std::shared_ptr<RRTNode>> children;
};

// 比较器
struct HybridNodeComparator
{
  bool operator()(const std::shared_ptr<HybridNode>& a, const std::shared_ptr<HybridNode>& b) const {
    return a->f_cost() > b->f_cost();
  }
};

struct AStarNodeComparator
{
  bool operator()(const std::shared_ptr<AStarNode>& a, const std::shared_ptr<AStarNode>& b) const {
    return a->f_cost() > b->f_cost();
  }
};

nav_msgs::msg::Path LoaderGlobalPlanner::planWithHybridAStar(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  nav_msgs::msg::Path path;
  path.header = start.header;
  
  // 离散化参数
  const double xy_resolution = 0.5;  // 位置分辨率
  const double theta_resolution = M_PI / 8;  // 角度分辨率（22.5度）
  const int theta_size = static_cast<int>(2 * M_PI / theta_resolution);
  
  // 运动原语（考虑装载机的运动约束）
  std::vector<std::tuple<double, double, double>> motion_primitives;
  
  // 前进动作
  for (int steering = -2; steering <= 2; ++steering) {
    double steer_angle = steering * 0.5;  // 转向角度
    double arc_length = 1.0;  // 弧长
    
    // 计算终点位置（基于bicycle模型）
    double dx = arc_length * std::cos(steer_angle);
    double dy = arc_length * std::sin(steer_angle);
    double dtheta = arc_length * std::tan(steer_angle) / loader_kinematics_.wheelbase;
    
    motion_primitives.emplace_back(dx, dy, dtheta);
  }
  
  // 后退动作（转向角度相反）
  for (int steering = -1; steering <= 1; ++steering) {
    double steer_angle = steering * 0.5;
    double arc_length = -0.8;  // 后退距离较短
    
    double dx = arc_length * std::cos(steer_angle);
    double dy = arc_length * std::sin(steer_angle);
    double dtheta = arc_length * std::tan(steer_angle) / loader_kinematics_.wheelbase;
    
    motion_primitives.emplace_back(dx, dy, dtheta);
  }
  
  // 初始化起始和目标状态
  auto start_node = std::make_shared<HybridNode>();
  start_node->x = start.pose.position.x;
  start_node->y = start.pose.position.y;
  start_node->theta = tf2::getYaw(start.pose.orientation);
  start_node->g_cost = 0.0;
  start_node->h_cost = calculateHeuristicCost(start.pose, goal.pose);
  start_node->parent = nullptr;
  start_node->grid_x = static_cast<int>(start_node->x / xy_resolution);
  start_node->grid_y = static_cast<int>(start_node->y / xy_resolution);
  start_node->theta_idx = static_cast<int>((start_node->theta + M_PI) / theta_resolution) % theta_size;
  
  double goal_x = goal.pose.position.x;
  double goal_y = goal.pose.position.y;
  double goal_theta = tf2::getYaw(goal.pose.orientation);
  
  // 优先队列和访问集合
  std::priority_queue<std::shared_ptr<HybridNode>, 
                      std::vector<std::shared_ptr<HybridNode>>, 
                      HybridNodeComparator> open_set;
  std::unordered_set<std::string> closed_set;
  std::unordered_map<std::string, std::shared_ptr<HybridNode>> all_nodes;
  
  open_set.push(start_node);
  all_nodes[start_node->getKey()] = start_node;
  
  auto start_time = std::chrono::steady_clock::now();
  int iterations = 0;
  
  while (!open_set.empty() && iterations < max_iterations_) {
    // 检查时间限制
    auto current_time = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(current_time - start_time);
    if (elapsed.count() > max_planning_time_) {
      RCLCPP_WARN(node_.lock()->get_logger(), "Hybrid A* planning timeout");
      break;
    }
    
    auto current = open_set.top();
    open_set.pop();
    
    // 检查是否已经访问过
    if (closed_set.find(current->getKey()) != closed_set.end()) {
      continue;
    }
    closed_set.insert(current->getKey());
    
    // 检查是否到达目标
    double dist_to_goal = std::sqrt(
      std::pow(current->x - goal_x, 2) + std::pow(current->y - goal_y, 2));
    double angle_diff = std::abs(current->theta - goal_theta);
    while (angle_diff > M_PI) angle_diff -= 2 * M_PI;
    angle_diff = std::abs(angle_diff);
    
    if (dist_to_goal < tolerance_ && angle_diff < M_PI / 6) {
      // 重构路径
      path = reconstructHybridPath(current);
      RCLCPP_INFO(node_.lock()->get_logger(), 
                  "Hybrid A* found path with %zu poses in %d iterations", 
                  path.poses.size(), iterations);
      return path;
    }
    
    // 扩展邻居节点
    for (const auto& primitive : motion_primitives) {
      auto neighbor = std::make_shared<HybridNode>();
      
      // 应用运动原语
      double dx = std::get<0>(primitive);
      double dy = std::get<1>(primitive);
      double dtheta = std::get<2>(primitive);
      
      neighbor->x = current->x + dx * std::cos(current->theta) - dy * std::sin(current->theta);
      neighbor->y = current->y + dx * std::sin(current->theta) + dy * std::cos(current->theta);
      neighbor->theta = current->theta + dtheta;
      
      // 规范化角度
      while (neighbor->theta > M_PI) neighbor->theta -= 2 * M_PI;
      while (neighbor->theta < -M_PI) neighbor->theta += 2 * M_PI;
      
      neighbor->grid_x = static_cast<int>(neighbor->x / xy_resolution);
      neighbor->grid_y = static_cast<int>(neighbor->y / xy_resolution);
      neighbor->theta_idx = static_cast<int>((neighbor->theta + M_PI) / theta_resolution) % theta_size;
      
      // 检查边界和碰撞
      geometry_msgs::msg::Pose neighbor_pose;
      neighbor_pose.position.x = neighbor->x;
      neighbor_pose.position.y = neighbor->y;
      neighbor_pose.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0, 0, 1), neighbor->theta));
      
      if (!isCollisionFree(neighbor_pose, true)) {
        continue;
      }
      
      // 计算代价
      double motion_cost = std::sqrt(dx * dx + dy * dy) + std::abs(dtheta) * 2.0;
      if (dx < 0) motion_cost *= 1.5;  // 后退惩罚
      
      neighbor->g_cost = current->g_cost + motion_cost + 
                        calculateLoaderCost(neighbor_pose, WorkTaskType::TRANSPORT);
      neighbor->h_cost = calculateHeuristicCost(neighbor_pose, goal.pose);
      neighbor->parent = current;
      
      std::string neighbor_key = neighbor->getKey();
      
      // 检查是否已经在closed set中
      if (closed_set.find(neighbor_key) != closed_set.end()) {
        continue;
      }
      
      // 检查是否有更好的路径
      auto existing = all_nodes.find(neighbor_key);
      if (existing != all_nodes.end()) {
        if (neighbor->g_cost < existing->second->g_cost) {
          existing->second->g_cost = neighbor->g_cost;
          existing->second->parent = current;
        }
      } else {
        all_nodes[neighbor_key] = neighbor;
        open_set.push(neighbor);
      }
    }
    
    iterations++;
  }
  
  RCLCPP_WARN(node_.lock()->get_logger(), "Hybrid A* failed to find path");
  return path;
}

nav_msgs::msg::Path LoaderGlobalPlanner::planWithAStar(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  nav_msgs::msg::Path path;
  path.header = start.header;
  
  // 网格分辨率
  double resolution = costmap_2d_->getResolution();
  
  // 将世界坐标转换为网格坐标
  unsigned int start_x, start_y, goal_x, goal_y;
  if (!costmap_2d_->worldToMap(start.pose.position.x, start.pose.position.y, start_x, start_y) ||
      !costmap_2d_->worldToMap(goal.pose.position.x, goal.pose.position.y, goal_x, goal_y)) {
    return path;
  }
  
  // 8连通邻居
  std::vector<std::pair<int, int>> neighbors = {
    {-1, -1}, {-1, 0}, {-1, 1},
    {0, -1},           {0, 1},
    {1, -1},  {1, 0},  {1, 1}
  };
  
  // 初始化起始节点
  auto start_node = std::make_shared<AStarNode>();
  start_node->x = start_x;
  start_node->y = start_y;
  start_node->g_cost = 0.0;
  start_node->h_cost = std::sqrt(std::pow(goal_x - start_x, 2) + std::pow(goal_y - start_y, 2));
  start_node->parent = nullptr;
  
  std::priority_queue<std::shared_ptr<AStarNode>, 
                      std::vector<std::shared_ptr<AStarNode>>, 
                      AStarNodeComparator> open_set;
  std::unordered_set<std::string> closed_set;
  std::unordered_map<std::string, std::shared_ptr<AStarNode>> all_nodes;
  
  open_set.push(start_node);
  all_nodes[start_node->getKey()] = start_node;
  
  while (!open_set.empty()) {
    auto current = open_set.top();
    open_set.pop();
    
    if (closed_set.find(current->getKey()) != closed_set.end()) {
      continue;
    }
    closed_set.insert(current->getKey());
    
    // 检查是否到达目标
    if (current->x == goal_x && current->y == goal_y) {
      path = reconstructAStarPath(current, resolution);
      return path;
    }
    
    // 扩展邻居
    for (const auto& neighbor_offset : neighbors) {
      int nx = current->x + neighbor_offset.first;
      int ny = current->y + neighbor_offset.second;
      
      // 边界检查
      if (nx < 0 || nx >= static_cast<int>(costmap_2d_->getSizeInCellsX()) ||
          ny < 0 || ny >= static_cast<int>(costmap_2d_->getSizeInCellsY())) {
        continue;
      }
      
      // 障碍物检查
      if (costmap_2d_->getCost(nx, ny) >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
        continue;
      }
      
      auto neighbor = std::make_shared<AStarNode>();
      neighbor->x = nx;
      neighbor->y = ny;
      
      // 计算移动代价
      double move_cost = (neighbor_offset.first != 0 && neighbor_offset.second != 0) ? 
                         std::sqrt(2.0) : 1.0;
      
      neighbor->g_cost = current->g_cost + move_cost + 
                        costmap_2d_->getCost(nx, ny) * 0.01;
      neighbor->h_cost = std::sqrt(std::pow(goal_x - nx, 2) + std::pow(goal_y - ny, 2));
      neighbor->parent = current;
      
      std::string neighbor_key = neighbor->getKey();
      
      if (closed_set.find(neighbor_key) != closed_set.end()) {
        continue;
      }
      
      auto existing = all_nodes.find(neighbor_key);
      if (existing != all_nodes.end()) {
        if (neighbor->g_cost < existing->second->g_cost) {
          existing->second->g_cost = neighbor->g_cost;
          existing->second->parent = current;
        }
      } else {
        all_nodes[neighbor_key] = neighbor;
        open_set.push(neighbor);
      }
    }
  }
  
  return path;
}

nav_msgs::msg::Path LoaderGlobalPlanner::planWithRRTStar(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  nav_msgs::msg::Path path;
  path.header = start.header;
  
  // RRT*参数
  const int max_iterations = 5000;
  const double step_size = 1.0;
  const double goal_sample_rate = 0.1;
  const double search_radius = 3.0;
  
  // 随机数生成器
  std::random_device rd;
  std::mt19937 gen(rd());
  std::uniform_real_distribution<> dis(0.0, 1.0);
  
  // 获取地图边界
  double map_width = costmap_2d_->getSizeInCellsX() * costmap_2d_->getResolution();
  double map_height = costmap_2d_->getSizeInCellsY() * costmap_2d_->getResolution();
  double origin_x = costmap_2d_->getOriginX();
  double origin_y = costmap_2d_->getOriginY();
  
  std::uniform_real_distribution<> x_dis(origin_x, origin_x + map_width);
  std::uniform_real_distribution<> y_dis(origin_y, origin_y + map_height);
  std::uniform_real_distribution<> theta_dis(-M_PI, M_PI);
  
  // 初始化树
  std::vector<std::shared_ptr<RRTNode>> tree;
  auto root = std::make_shared<RRTNode>();
  root->x = start.pose.position.x;
  root->y = start.pose.position.y;
  root->theta = tf2::getYaw(start.pose.orientation);
  root->cost = 0.0;
  root->parent = nullptr;
  tree.push_back(root);
  
  double goal_x = goal.pose.position.x;
  double goal_y = goal.pose.position.y;
  double goal_theta = tf2::getYaw(goal.pose.orientation);
  
  std::shared_ptr<RRTNode> goal_node = nullptr;
  
  for (int i = 0; i < max_iterations; ++i) {
    // 采样
    double sample_x, sample_y, sample_theta;
    if (dis(gen) < goal_sample_rate) {
      sample_x = goal_x;
      sample_y = goal_y;
      sample_theta = goal_theta;
    } else {
      sample_x = x_dis(gen);
      sample_y = y_dis(gen);
      sample_theta = theta_dis(gen);
    }
    
    // 找到最近的节点
    auto nearest = findNearestRRTNode(tree, sample_x, sample_y, sample_theta);
    
    // 朝向采样点扩展
    auto new_node = extendRRTNode(nearest, sample_x, sample_y, sample_theta, step_size);
    
    if (!new_node) continue;
    
    // 检查碰撞
    geometry_msgs::msg::Pose new_pose;
    new_pose.position.x = new_node->x;
    new_pose.position.y = new_node->y;
    new_pose.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0, 0, 1), new_node->theta));
    
    if (!isCollisionFree(new_pose, true)) continue;
    
    // RRT*重连
    std::vector<std::shared_ptr<RRTNode>> nearby_nodes = findNearbyRRTNodes(tree, new_node, search_radius);
    
    // 选择最佳父节点
    auto best_parent = nearest;
    double best_cost = nearest->cost + calculateRRTDistance(nearest, new_node);
    
    for (const auto& nearby : nearby_nodes) {
      double cost = nearby->cost + calculateRRTDistance(nearby, new_node);
      if (cost < best_cost && isRRTPathValid(nearby, new_node)) {
        best_parent = nearby;
        best_cost = cost;
      }
    }
    
    new_node->parent = best_parent;
    new_node->cost = best_cost;
    best_parent->children.push_back(new_node);
    tree.push_back(new_node);
    
    // 重连附近节点
    for (const auto& nearby : nearby_nodes) {
      double cost_through_new = new_node->cost + calculateRRTDistance(new_node, nearby);
      if (cost_through_new < nearby->cost && isRRTPathValid(new_node, nearby)) {
        // 移除旧的父子关系
        if (nearby->parent) {
          auto& siblings = nearby->parent->children;
          siblings.erase(std::remove(siblings.begin(), siblings.end(), nearby), siblings.end());
        }
        
        // 建立新的父子关系
        nearby->parent = new_node;
        nearby->cost = cost_through_new;
        new_node->children.push_back(nearby);
        
        // 更新子树代价
        updateRRTSubtreeCosts(nearby);
      }
    }
    
    // 检查是否接近目标
    double dist_to_goal = std::sqrt(
      std::pow(new_node->x - goal_x, 2) + std::pow(new_node->y - goal_y, 2));
    
    if (dist_to_goal < tolerance_) {
      if (!goal_node || new_node->cost < goal_node->cost) {
        goal_node = new_node;
      }
    }
  }
  
  // 重构路径
  if (goal_node) {
    path = reconstructRRTPath(goal_node);
  }
  
  return path;
}

nav_msgs::msg::Path LoaderGlobalPlanner::smoothPath(const nav_msgs::msg::Path & raw_path)
{
  if (raw_path.poses.size() < 3) {
    return raw_path;
  }
  
  nav_msgs::msg::Path smoothed_path = raw_path;
  
  // B样条平滑
  const int iterations = 3;
  const double smoothing_weight = 0.3;
  
  for (int iter = 0; iter < iterations; ++iter) {
    std::vector<geometry_msgs::msg::PoseStamped> new_poses = smoothed_path.poses;
    
    for (size_t i = 1; i < new_poses.size() - 1; ++i) {
      // 平滑位置
      double prev_x = smoothed_path.poses[i-1].pose.position.x;
      double curr_x = smoothed_path.poses[i].pose.position.x;
      double next_x = smoothed_path.poses[i+1].pose.position.x;
      
      double prev_y = smoothed_path.poses[i-1].pose.position.y;
      double curr_y = smoothed_path.poses[i].pose.position.y;
      double next_y = smoothed_path.poses[i+1].pose.position.y;
      
      new_poses[i].pose.position.x = curr_x + smoothing_weight * 
        ((prev_x + next_x) / 2.0 - curr_x);
      new_poses[i].pose.position.y = curr_y + smoothing_weight * 
        ((prev_y + next_y) / 2.0 - curr_y);
      
      // 确保平滑后的点仍然无碰撞
      if (!isCollisionFree(new_poses[i].pose, true)) {
        new_poses[i] = smoothed_path.poses[i];  // 保持原位置
      }
    }
    
    smoothed_path.poses = new_poses;
  }
  
  // 重新计算方向角
  for (size_t i = 0; i < smoothed_path.poses.size() - 1; ++i) {
    double dx = smoothed_path.poses[i+1].pose.position.x - smoothed_path.poses[i].pose.position.x;
    double dy = smoothed_path.poses[i+1].pose.position.y - smoothed_path.poses[i].pose.position.y;
    double yaw = std::atan2(dy, dx);
    
    smoothed_path.poses[i].pose.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0, 0, 1), yaw));
  }
  
  // 最后一个点保持目标方向
  if (!smoothed_path.poses.empty()) {
    smoothed_path.poses.back().pose.orientation = raw_path.poses.back().pose.orientation;
  }
  
  return smoothed_path;
}

bool LoaderGlobalPlanner::isPathFeasible(const nav_msgs::msg::Path & path)
{
  if (path.poses.size() < 2) {
    return false;
  }
  
  // 检查路径中每个点的可行性
  for (const auto& pose_stamped : path.poses) {
    if (!isCollisionFree(pose_stamped.pose, true)) {
      return false;
    }
  }
  
  // 检查相邻点之间的转弯半径约束
  for (size_t i = 1; i < path.poses.size(); ++i) {
    double turning_cost = calculateTurningCost(
      path.poses[i-1].pose, path.poses[i].pose);
    
    if (std::isinf(turning_cost)) {
      return false;
    }
  }
  
  return true;
}

// 辅助函数实现
double LoaderGlobalPlanner::calculateHeuristicCost(
  const geometry_msgs::msg::Pose & current,
  const geometry_msgs::msg::Pose & goal)
{
  double dx = goal.position.x - current.position.x;
  double dy = goal.position.y - current.position.y;
  double distance = std::sqrt(dx * dx + dy * dy);
  
  // 考虑角度差异
  double current_yaw = tf2::getYaw(current.orientation);
  double goal_yaw = tf2::getYaw(goal.orientation);
  double angle_diff = std::abs(goal_yaw - current_yaw);
  while (angle_diff > M_PI) angle_diff -= 2 * M_PI;
  angle_diff = std::abs(angle_diff);
  
  return distance + angle_diff * 2.0;
}

nav_msgs::msg::Path LoaderGlobalPlanner::reconstructHybridPath(
  std::shared_ptr<HybridNode> goal_node)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = node_.lock()->now();
  
  std::vector<std::shared_ptr<HybridNode>> nodes;
  auto current = goal_node;
  
  while (current) {
    nodes.push_back(current);
    current = current->parent;
  }
  
  std::reverse(nodes.begin(), nodes.end());
  
  for (const auto& node : nodes) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = node->x;
    pose.pose.position.y = node->y;
    pose.pose.position.z = 0.0;
    pose.pose.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0, 0, 1), node->theta));
    
    path.poses.push_back(pose);
  }
  
  return path;
}

nav_msgs::msg::Path LoaderGlobalPlanner::reconstructAStarPath(
  std::shared_ptr<AStarNode> goal_node,
  double resolution)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = node_.lock()->now();
  
  std::vector<std::shared_ptr<AStarNode>> nodes;
  auto current = goal_node;
  
  while (current) {
    nodes.push_back(current);
    current = current->parent;
  }
  
  std::reverse(nodes.begin(), nodes.end());
  
  for (const auto& node : nodes) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    
    double world_x, world_y;
    costmap_2d_->mapToWorld(node->x, node->y, world_x, world_y);
    
    pose.pose.position.x = world_x;
    pose.pose.position.y = world_y;
    pose.pose.position.z = 0.0;
    pose.pose.orientation.w = 1.0;  // 方向在后处理中计算
    
    path.poses.push_back(pose);
  }
  
  return path;
}

nav_msgs::msg::Path LoaderGlobalPlanner::reconstructRRTPath(
  std::shared_ptr<RRTNode> goal_node)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = node_.lock()->now();
  
  std::vector<std::shared_ptr<RRTNode>> nodes;
  auto current = goal_node;
  
  while (current) {
    nodes.push_back(current);
    current = current->parent;
  }
  
  std::reverse(nodes.begin(), nodes.end());
  
  for (const auto& node : nodes) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = node->x;
    pose.pose.position.y = node->y;
    pose.pose.position.z = 0.0;
    pose.pose.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0, 0, 1), node->theta));
    
    path.poses.push_back(pose);
  }
  
  return path;
}

// RRT*辅助函数
std::shared_ptr<RRTNode> LoaderGlobalPlanner::findNearestRRTNode(
  const std::vector<std::shared_ptr<RRTNode>>& tree,
  double x, double y, double theta)
{
  std::shared_ptr<RRTNode> nearest = tree[0];
  double min_dist = calculateRRTDistance(nearest, x, y, theta);
  
  for (const auto& node : tree) {
    double dist = calculateRRTDistance(node, x, y, theta);
    if (dist < min_dist) {
      min_dist = dist;
      nearest = node;
    }
  }
  
  return nearest;
}

std::shared_ptr<RRTNode> LoaderGlobalPlanner::extendRRTNode(
  std::shared_ptr<RRTNode> from,
  double to_x, double to_y, double to_theta,
  double step_size)
{
  double dx = to_x - from->x;
  double dy = to_y - from->y;
  double dtheta = to_theta - from->theta;
  
  // 规范化角度差
  while (dtheta > M_PI) dtheta -= 2 * M_PI;
  while (dtheta < -M_PI) dtheta += 2 * M_PI;
  
  double dist = std::sqrt(dx * dx + dy * dy);
  
  if (dist < 1e-6) return nullptr;
  
  double ratio = std::min(step_size / dist, 1.0);
  
  auto new_node = std::make_shared<RRTNode>();
  new_node->x = from->x + dx * ratio;
  new_node->y = from->y + dy * ratio;
  new_node->theta = from->theta + dtheta * ratio;
  
  // 规范化角度
  while (new_node->theta > M_PI) new_node->theta -= 2 * M_PI;
  while (new_node->theta < -M_PI) new_node->theta += 2 * M_PI;
  
  return new_node;
}

double LoaderGlobalPlanner::calculateRRTDistance(
  std::shared_ptr<RRTNode> from,
  std::shared_ptr<RRTNode> to)
{
  return calculateRRTDistance(from, to->x, to->y, to->theta);
}

double LoaderGlobalPlanner::calculateRRTDistance(
  std::shared_ptr<RRTNode> from,
  double to_x, double to_y, double to_theta)
{
  double dx = to_x - from->x;
  double dy = to_y - from->y;
  double dtheta = to_theta - from->theta;
  
  while (dtheta > M_PI) dtheta -= 2 * M_PI;
  while (dtheta < -M_PI) dtheta += 2 * M_PI;
  
  return std::sqrt(dx * dx + dy * dy) + std::abs(dtheta) * 2.0;
}

std::vector<std::shared_ptr<RRTNode>> LoaderGlobalPlanner::findNearbyRRTNodes(
  const std::vector<std::shared_ptr<RRTNode>>& tree,
  std::shared_ptr<RRTNode> node,
  double radius)
{
  std::vector<std::shared_ptr<RRTNode>> nearby;
  
  for (const auto& tree_node : tree) {
    if (tree_node == node) continue;
    
    if (calculateRRTDistance(tree_node, node) <= radius) {
      nearby.push_back(tree_node);
    }
  }
  
  return nearby;
}

bool LoaderGlobalPlanner::isRRTPathValid(
  std::shared_ptr<RRTNode> from,
  std::shared_ptr<RRTNode> to)
{
  // 简化的路径验证，在实际应用中应该更细致
  const int steps = 10;
  
  for (int i = 0; i <= steps; ++i) {
    double t = static_cast<double>(i) / steps;
    
    geometry_msgs::msg::Pose intermediate_pose;
    intermediate_pose.position.x = from->x + t * (to->x - from->x);
    intermediate_pose.position.y = from->y + t * (to->y - from->y);
    
    double intermediate_theta = from->theta + t * (to->theta - from->theta);
    intermediate_pose.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0, 0, 1), intermediate_theta));
    
    if (!isCollisionFree(intermediate_pose, true)) {
      return false;
    }
  }
  
  return true;
}

void LoaderGlobalPlanner::updateRRTSubtreeCosts(std::shared_ptr<RRTNode> node)
{
  for (auto& child : node->children) {
    child->cost = node->cost + calculateRRTDistance(node, child);
    updateRRTSubtreeCosts(child);
  }
}

}  // namespace loader_global_planner