#include "loader_global_planner/kinematics_models.hpp"
#include <iostream>
#include <vector>
#include <chrono>

namespace loader_global_planner
{

/**
 * @brief Hybrid A*算法中的运动学差异演示
 */
class HybridAStarComparison
{
public:
  /**
   * @brief 阿克曼模型的状态扩展
   */
  std::vector<std::tuple<double, double, double>> expandAckermannNode(
    double x, double y, double theta, const AckermannModel& model)
  {
    std::vector<std::tuple<double, double, double>> successors;
    
    // 离散化的控制输入
    std::vector<double> velocities = {-1.0, 1.0, 2.0};  // 3个速度档位
    std::vector<double> steer_angles = {-0.5, 0.0, 0.5}; // 3个转向角
    
    double dt = 1.0;  // 时间步长
    
    for (double v : velocities) {
      for (double delta : steer_angles) {
        double next_x, next_y, next_theta;
        model.updateState(v, delta, dt, x, y, theta, next_x, next_y, next_theta);
        
        successors.emplace_back(next_x, next_y, next_theta);
      }
    }
    
    std::cout << "阿克曼模型生成 " << successors.size() << " 个后继状态" << std::endl;
    return successors;
  }
  
  /**
   * @brief 装载机模型的状态扩展
   */
  std::vector<std::tuple<double, double, double, double>> expandLoaderNode(
    double x, double y, double theta, double phi, const ArticulatedLoaderModel& model)
  {
    std::vector<std::tuple<double, double, double, double>> successors;
    
    // 装载机的控制输入（更复杂）
    std::vector<double> velocities = {-0.8, 0.8, 1.5};  // 速度较低
    std::vector<double> articulation_rates = {-0.3, 0.0, 0.3}; // 铰接角速率
    
    double dt = 1.0;
    
    for (double v : velocities) {
      for (double art_rate : articulation_rates) {
        double next_x, next_y, next_theta, next_phi;
        model.updateSimplifiedState(v, art_rate, dt, x, y, theta, phi,
                                   next_x, next_y, next_theta, next_phi);
        
        successors.emplace_back(next_x, next_y, next_theta, next_phi);
      }
    }
    
    std::cout << "装载机模型生成 " << successors.size() << " 个后继状态" << std::endl;
    return successors;
  }
};

/**
 * @brief 路径平滑算法的差异
 */
class PathSmoothingComparison
{
public:
  /**
   * @brief 阿克曼模型的路径平滑
   * 只需要考虑 (x, y, θ) 三维状态
   */
  std::vector<std::tuple<double, double, double>> smoothAckermannPath(
    const std::vector<std::tuple<double, double, double>>& raw_path,
    const AckermannModel& model)
  {
    std::vector<std::tuple<double, double, double>> smoothed_path = raw_path;
    
    // 简单的B样条平滑
    for (int iter = 0; iter < 3; ++iter) {
      for (size_t i = 1; i < smoothed_path.size() - 1; ++i) {
        auto [x_prev, y_prev, theta_prev] = smoothed_path[i-1];
        auto [x_curr, y_curr, theta_curr] = smoothed_path[i];
        auto [x_next, y_next, theta_next] = smoothed_path[i+1];
        
        // 位置平滑
        double smooth_x = 0.25 * x_prev + 0.5 * x_curr + 0.25 * x_next;
        double smooth_y = 0.25 * y_prev + 0.5 * y_curr + 0.25 * y_next;
        
        // 角度平滑（考虑角度连续性）
        double smooth_theta = 0.25 * theta_prev + 0.5 * theta_curr + 0.25 * theta_next;
        
        smoothed_path[i] = {smooth_x, smooth_y, smooth_theta};
      }
    }
    
    return smoothed_path;
  }
  
  /**
   * @brief 装载机模型的路径平滑
   * 需要考虑 (x, y, θ, φ) 四维状态，约束更复杂
   */
  std::vector<std::tuple<double, double, double, double>> smoothLoaderPath(
    const std::vector<std::tuple<double, double, double, double>>& raw_path,
    const ArticulatedLoaderModel& model)
  {
    std::vector<std::tuple<double, double, double, double>> smoothed_path = raw_path;
    
    // 更复杂的约束平滑
    for (int iter = 0; iter < 5; ++iter) {  // 需要更多迭代
      for (size_t i = 1; i < smoothed_path.size() - 1; ++i) {
        auto [x_prev, y_prev, theta_prev, phi_prev] = smoothed_path[i-1];
        auto [x_curr, y_curr, theta_curr, phi_curr] = smoothed_path[i];
        auto [x_next, y_next, theta_next, phi_next] = smoothed_path[i+1];
        
        // 位置平滑
        double smooth_x = 0.25 * x_prev + 0.5 * x_curr + 0.25 * x_next;
        double smooth_y = 0.25 * y_prev + 0.5 * y_curr + 0.25 * y_next;
        
        // 角度平滑
        double smooth_theta = 0.25 * theta_prev + 0.5 * theta_curr + 0.25 * theta_next;
        double smooth_phi = 0.25 * phi_prev + 0.5 * phi_curr + 0.25 * phi_next;
        
        // 约束检查：铰接角限制
        smooth_phi = std::max(-model.max_articulation_angle,
                             std::min(model.max_articulation_angle, smooth_phi));
        
        // 约束检查：运动学一致性
        double phi_rate = (phi_next - phi_prev) / 2.0;  // 简化的角速率
        if (std::abs(phi_rate) > 0.5) {  // 角速率限制
          smooth_phi = phi_curr;  // 保持原值
        }
        
        smoothed_path[i] = {smooth_x, smooth_y, smooth_theta, smooth_phi};
      }
    }
    
    return smoothed_path;
  }
};

/**
 * @brief 碰撞检测的差异
 */
class CollisionCheckingComparison
{
public:
  /**
   * @brief 阿克曼模型的碰撞检测
   * 车身是刚体，形状简单
   */
  bool checkAckermannCollision(double x, double y, double theta,
                              const AckermannModel& model,
                              const std::vector<std::vector<int>>& costmap)
  {
    // 计算车身四个角点
    double half_length = model.wheelbase / 2.0;
    double half_width = model.track_width / 2.0;
    
    std::vector<std::pair<double, double>> corners = {
      {half_length, half_width}, {half_length, -half_width},
      {-half_length, -half_width}, {-half_length, half_width}
    };
    
    // 旋转并平移到全局坐标
    for (auto& corner : corners) {
      double rotated_x = corner.first * cos(theta) - corner.second * sin(theta) + x;
      double rotated_y = corner.first * sin(theta) + corner.second * cos(theta) + y;
      
      // 检查costmap
      int grid_x = static_cast<int>(rotated_x);
      int grid_y = static_cast<int>(rotated_y);
      
      if (grid_x >= 0 && grid_x < costmap.size() && 
          grid_y >= 0 && grid_y < costmap[0].size()) {
        if (costmap[grid_x][grid_y] > 50) {  // 障碍物阈值
          return true;  // 碰撞
        }
      }
    }
    
    return false;  // 无碰撞
  }
  
  /**
   * @brief 装载机模型的碰撞检测
   * 需要考虑前后车架的相对位置和铲斗
   */
  bool checkLoaderCollision(double x, double y, double theta, double phi,
                           const ArticulatedLoaderModel& model,
                           const std::vector<std::vector<int>>& costmap)
  {
    // 后车架碰撞检测
    std::vector<std::pair<double, double>> rear_corners = {
      {model.rear_wheelbase/2, model.vehicle_width/2},
      {model.rear_wheelbase/2, -model.vehicle_width/2},
      {-model.rear_wheelbase/2, -model.vehicle_width/2},
      {-model.rear_wheelbase/2, model.vehicle_width/2}
    };
    
    // 前车架碰撞检测（考虑铰接角）
    double front_theta = theta + phi;  // 前车架的绝对朝向
    double hitch_x = x + model.hitch_length * cos(theta);
    double hitch_y = y + model.hitch_length * sin(theta);
    
    std::vector<std::pair<double, double>> front_corners = {
      {model.front_wheelbase/2, model.vehicle_width/2},
      {model.front_wheelbase/2, -model.vehicle_width/2},
      {-model.front_wheelbase/2, -model.vehicle_width/2},
      {-model.front_wheelbase/2, model.vehicle_width/2}
    };
    
    // 铲斗碰撞检测
    double bucket_x = hitch_x + model.bucket_length * cos(front_theta);
    double bucket_y = hitch_y + model.bucket_length * sin(front_theta);
    
    // 检查所有部件（代码简化，实际需要更详细的检查）
    auto checkPart = [&](double part_x, double part_y) {
      int grid_x = static_cast<int>(part_x);
      int grid_y = static_cast<int>(part_y);
      
      if (grid_x >= 0 && grid_x < costmap.size() && 
          grid_y >= 0 && grid_y < costmap[0].size()) {
        return costmap[grid_x][grid_y] > 50;
      }
      return false;
    };
    
    // 检查关键点
    if (checkPart(x, y) || checkPart(hitch_x, hitch_y) || checkPart(bucket_x, bucket_y)) {
      return true;  // 碰撞
    }
    
    return false;  // 无碰撞
  }
};

/**
 * @brief 性能对比测试
 */
void performanceComparison()
{
  std::cout << "\n=== 算法性能对比 ===" << std::endl;
  
  // 创建模型实例
  AckermannModel ackermann{3.0, 1.8, 0.6};  // 轴距3m，轮距1.8m，最大转向角35°
  ArticulatedLoaderModel loader{
    1.8, 2.0, 1.2, 1.0, 1.5, 2.8, 2.0,  // 几何参数
    M_PI/4, 5.0, 2.0                      // 约束参数
  };
  
  // 状态扩展性能测试
  auto start_time = std::chrono::high_resolution_clock::now();
  
  HybridAStarComparison hybrid_test;
  
  // 阿克曼模型测试
  for (int i = 0; i < 1000; ++i) {
    auto successors = hybrid_test.expandAckermannNode(0, 0, 0, ackermann);
  }
  
  auto ackermann_time = std::chrono::high_resolution_clock::now();
  
  // 装载机模型测试
  for (int i = 0; i < 1000; ++i) {
    auto successors = hybrid_test.expandLoaderNode(0, 0, 0, 0, loader);
  }
  
  auto loader_time = std::chrono::high_resolution_clock::now();
  
  // 计算时间差
  auto ackermann_duration = std::chrono::duration_cast<std::chrono::microseconds>(
    ackermann_time - start_time);
  auto loader_duration = std::chrono::duration_cast<std::chrono::microseconds>(
    loader_time - ackermann_time);
  
  std::cout << "状态扩展性能 (1000次):" << std::endl;
  std::cout << "  阿克曼模型: " << ackermann_duration.count() << " μs" << std::endl;
  std::cout << "  装载机模型: " << loader_duration.count() << " μs" << std::endl;
  std::cout << "  装载机模型耗时约为阿克曼模型的 " 
            << static_cast<double>(loader_duration.count()) / ackermann_duration.count() 
            << " 倍" << std::endl;
}

/**
 * @brief 运动能力对比
 */
void mobilityComparison()
{
  std::cout << "\n=== 运动能力对比 ===" << std::endl;
  
  AckermannModel ackermann{3.0, 1.8, 0.6};
  ArticulatedLoaderModel loader{
    1.8, 2.0, 1.2, 1.0, 1.5, 2.8, 2.0,
    M_PI/4, 5.0, 2.0
  };
  
  // 转弯半径对比
  double ackermann_radius = ackermann.getTurningRadius(ackermann.max_steer_angle);
  double loader_radius = loader.getMinTurningRadius();
  
  std::cout << "最小转弯半径:" << std::endl;
  std::cout << "  阿克曼模型: " << ackermann_radius << " m" << std::endl;
  std::cout << "  装载机模型: " << loader_radius << " m" << std::endl;
  
  // 机动性分析
  std::cout << "\n机动性特点:" << std::endl;
  std::cout << "  阿克曼模型:" << std::endl;
  std::cout << "    + 高速稳定性好" << std::endl;
  std::cout << "    + 路径预测简单" << std::endl;
  std::cout << "    - 转弯半径大" << std::endl;
  std::cout << "    - 狭窄空间机动性差" << std::endl;
  
  std::cout << "  装载机模型:" << std::endl;
  std::cout << "    + 转弯半径小" << std::endl;
  std::cout << "    + 可原地转向" << std::endl;
  std::cout << "    + 适应复杂地形" << std::endl;
  std::cout << "    - 控制复杂" << std::endl;
  std::cout << "    - 路径规划计算量大" << std::endl;
}

}  // namespace loader_global_planner

int main()
{
  using namespace loader_global_planner;
  
  std::cout << "装载机与阿克曼运动学模型对比分析" << std::endl;
  std::cout << "======================================" << std::endl;
  
  // 运动能力对比
  mobilityComparison();
  
  // 性能对比
  performanceComparison();
  
  // 算法复杂度分析
  std::cout << "\n=== 算法复杂度分析 ===" << std::endl;
  std::cout << "状态空间维度:" << std::endl;
  std::cout << "  阿克曼模型: 3D (x, y, θ)" << std::endl;
  std::cout << "  装载机模型: 4D (x, y, θ, φ) 或 5D (x, y, θ₁, θ₂, φ)" << std::endl;
  
  std::cout << "\n控制输入:" << std::endl;
  std::cout << "  阿克曼模型: 2D (v, δ)" << std::endl;
  std::cout << "  装载机模型: 3D (v₁, v₂, φ̇) 或简化为 2D (v, φ̇)" << std::endl;
  
  std::cout << "\n约束复杂度:" << std::endl;
  std::cout << "  阿克曼模型: 转向角限制，简单运动学约束" << std::endl;
  std::cout << "  装载机模型: 铰接角限制，前后轮协调，多段车身碰撞检测" << std::endl;
  
  return 0;
}