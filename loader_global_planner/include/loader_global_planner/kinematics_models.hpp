#ifndef KINEMATICS_MODELS_HPP_
#define KINEMATICS_MODELS_HPP_

#include <cmath>

namespace loader_global_planner
{

/**
 * @brief 标准阿克曼运动学模型
 * 适用于前轮转向的乘用车
 */
struct AckermannModel
{
  double wheelbase;        // 轴距 L
  double track_width;      // 轮距
  double max_steer_angle;  // 最大转向角
  
  /**
   * @brief 阿克曼运动学方程
   * @param v 线速度
   * @param delta 前轮转向角
   * @param dt 时间步长
   * @param x, y, theta 当前状态
   * @param next_x, next_y, next_theta 下一状态
   */
  void updateState(double v, double delta, double dt,
                   double x, double y, double theta,
                   double& next_x, double& next_y, double& next_theta)
  {
    // 阿克曼模型运动学方程
    double beta = std::atan(std::tan(delta) / 2.0);  // 滑移角
    
    next_x = x + v * std::cos(theta + beta) * dt;
    next_y = y + v * std::sin(theta + beta) * dt;
    next_theta = theta + (v / wheelbase) * std::sin(beta) * dt;
    
    // 角度归一化
    while (next_theta > M_PI) next_theta -= 2 * M_PI;
    while (next_theta < -M_PI) next_theta += 2 * M_PI;
  }
  
  /**
   * @brief 计算转弯半径
   */
  double getTurningRadius(double steer_angle)
  {
    if (std::abs(steer_angle) < 1e-6) {
      return std::numeric_limits<double>::infinity();
    }
    return wheelbase / std::tan(std::abs(steer_angle));
  }
};

/**
 * @brief 铰接式装载机运动学模型
 * 前后车架通过铰接点连接，具有不同的运动特性
 */
struct ArticulatedLoaderModel
{
  // 几何参数
  double front_wheelbase;    // 前车架轴距 L1
  double rear_wheelbase;     // 后车架轴距 L2
  double hitch_length;       // 铰接点到后轴距离 a
  double front_overhang;     // 前悬长度
  double rear_overhang;      // 后悬长度
  double vehicle_width;      // 车身宽度
  double bucket_length;      // 铲斗长度
  
  // 约束参数
  double max_articulation_angle;  // 最大铰接角 ±45°
  double max_speed;
  double max_acceleration;
  
  /**
   * @brief 铰接式装载机运动学方程
   * @param v1 前车架速度
   * @param v2 后车架速度  
   * @param phi 铰接角（前车架相对后车架的角度）
   * @param dt 时间步长
   * @param x, y, theta1, theta2 当前状态（后车架位置，前后车架朝向）
   */
  void updateState(double v1, double v2, double phi, double dt,
                   double x, double y, double theta1, double theta2,
                   double& next_x, double& next_y, 
                   double& next_theta1, double& next_theta2)
  {
    // 铰接式车辆运动学方程（基于后车架作为参考）
    
    // 后车架运动（驱动轮在后）
    next_x = x + v2 * std::cos(theta2) * dt;
    next_y = y + v2 * std::sin(theta2) * dt;
    
    // 后车架角速度
    double omega2 = (v1 * std::cos(phi) - v2) / hitch_length;
    next_theta2 = theta2 + omega2 * dt;
    
    // 前车架角速度
    double omega1 = v1 * std::sin(phi) / front_wheelbase + omega2;
    next_theta1 = theta1 + omega1 * dt;
    
    // 角度归一化
    while (next_theta1 > M_PI) next_theta1 -= 2 * M_PI;
    while (next_theta1 < -M_PI) next_theta1 += 2 * M_PI;
    while (next_theta2 > M_PI) next_theta2 -= 2 * M_PI;
    while (next_theta2 < -M_PI) next_theta2 += 2 * M_PI;
  }
  
  /**
   * @brief 简化的单一状态更新（用于路径规划）
   * 假设前后车架协调运动
   */
  void updateSimplifiedState(double v, double articulation_rate, double dt,
                           double x, double y, double theta, double phi,
                           double& next_x, double& next_y, 
                           double& next_theta, double& next_phi)
  {
    // 更新铰接角
    next_phi = phi + articulation_rate * dt;
    
    // 限制铰接角范围
    next_phi = std::max(-max_articulation_angle, 
                       std::min(max_articulation_angle, next_phi));
    
    // 等效转弯半径（简化模型）
    double equivalent_wheelbase = (front_wheelbase + rear_wheelbase + hitch_length) / 2.0;
    double equivalent_steer_angle = std::atan(2 * std::sin(next_phi) / 
                                            (2 + hitch_length / equivalent_wheelbase));
    
    // 使用等效阿克曼模型更新位置
    next_x = x + v * std::cos(theta) * dt;
    next_y = y + v * std::sin(theta) * dt;
    
    if (std::abs(equivalent_steer_angle) > 1e-6) {
      next_theta = theta + (v / equivalent_wheelbase) * std::tan(equivalent_steer_angle) * dt;
    } else {
      next_theta = theta;
    }
    
    // 角度归一化
    while (next_theta > M_PI) next_theta -= 2 * M_PI;
    while (next_theta < -M_PI) next_theta += 2 * M_PI;
  }
  
  /**
   * @brief 计算装载机的最小转弯半径
   */
  double getMinTurningRadius()
  {
    // 基于最大铰接角计算
    double equivalent_wheelbase = (front_wheelbase + rear_wheelbase + hitch_length) / 2.0;
    double max_equivalent_steer = std::atan(2 * std::sin(max_articulation_angle) / 
                                          (2 + hitch_length / equivalent_wheelbase));
    return equivalent_wheelbase / std::tan(max_equivalent_steer);
  }
  
  /**
   * @brief 检查运动约束
   */
  bool isMotionValid(double v1, double v2, double phi)
  {
    // 检查铰接角限制
    if (std::abs(phi) > max_articulation_angle) {
      return false;
    }
    
    // 检查速度限制
    if (std::abs(v1) > max_speed || std::abs(v2) > max_speed) {
      return false;
    }
    
    // 检查前后轮速度协调性（防止轮胎打滑）
    double speed_ratio = std::abs(v1 / (v2 + 1e-6));
    if (speed_ratio > 2.0 || speed_ratio < 0.5) {
      return false;  // 速度差异过大
    }
    
    return true;
  }
};

/**
 * @brief 运动原语生成器
 * 为不同的运动模型生成离散的运动动作
 */
class MotionPrimitiveGenerator
{
public:
  /**
   * @brief 为阿克曼模型生成运动原语
   */
  static std::vector<std::tuple<double, double, double>> 
  generateAckermannPrimitives(const AckermannModel& model, double time_step)
  {
    std::vector<std::tuple<double, double, double>> primitives;
    
    // 速度档位
    std::vector<double> speeds = {-2.0, -1.0, 0.0, 1.0, 2.0, 3.0};
    
    // 转向角度
    std::vector<double> steer_angles = {
      -model.max_steer_angle, -model.max_steer_angle * 0.5, 0.0,
      model.max_steer_angle * 0.5, model.max_steer_angle
    };
    
    for (double v : speeds) {
      for (double delta : steer_angles) {
        double dx = v * std::cos(delta * 0.5) * time_step;
        double dy = v * std::sin(delta * 0.5) * time_step;
        double dtheta = (v / model.wheelbase) * std::tan(delta) * time_step;
        
        primitives.emplace_back(dx, dy, dtheta);
      }
    }
    
    return primitives;
  }
  
  /**
   * @brief 为装载机模型生成运动原语
   */
  static std::vector<std::tuple<double, double, double>>
  generateLoaderPrimitives(const ArticulatedLoaderModel& model, double time_step)
  {
    std::vector<std::tuple<double, double, double>> primitives;
    
    // 速度档位（装载机通常速度较低）
    std::vector<double> speeds = {-1.5, -0.8, 0.0, 0.8, 1.5, 2.5};
    
    // 铰接角速率
    std::vector<double> articulation_rates = {
      -0.5, -0.25, 0.0, 0.25, 0.5  // rad/s
    };
    
    for (double v : speeds) {
      for (double art_rate : articulation_rates) {
        // 使用简化模型计算运动增量
        double equivalent_wheelbase = (model.front_wheelbase + model.rear_wheelbase + 
                                     model.hitch_length) / 2.0;
        
        // 预估铰接角变化
        double delta_phi = art_rate * time_step;
        double equivalent_steer = std::atan(2 * std::sin(delta_phi) / 
                                          (2 + model.hitch_length / equivalent_wheelbase));
        
        double dx = v * time_step;
        double dy = 0.0;  // 假设初始方向为x轴
        double dtheta = (v / equivalent_wheelbase) * std::tan(equivalent_steer) * time_step;
        
        primitives.emplace_back(dx, dy, dtheta);
      }
    }
    
    return primitives;
  }
};

/**
 * @brief 运动学模型比较工具
 */
class KinematicsComparison
{
public:
  /**
   * @brief 比较两种模型的转弯性能
   */
  static void compareModels(const AckermannModel& ackermann, 
                          const ArticulatedLoaderModel& loader)
  {
    std::cout << "=== 运动学模型对比 ===" << std::endl;
    
    // 转弯半径对比
    double ackermann_min_radius = ackermann.getTurningRadius(ackermann.max_steer_angle);
    double loader_min_radius = loader.getMinTurningRadius();
    
    std::cout << "最小转弯半径:" << std::endl;
    std::cout << "  阿克曼模型: " << ackermann_min_radius << " m" << std::endl;
    std::cout << "  装载机模型: " << loader_min_radius << " m" << std::endl;
    
    // 机动性对比
    std::cout << "机动性特点:" << std::endl;
    std::cout << "  阿克曼模型: 前轮转向，转弯半径固定" << std::endl;
    std::cout << "  装载机模型: 铰接转向，可零半径转弯" << std::endl;
    
    // 约束对比
    std::cout << "主要约束:" << std::endl;
    std::cout << "  阿克曼模型: 最大转向角 " << ackermann.max_steer_angle * 180 / M_PI << "°" << std::endl;
    std::cout << "  装载机模型: 最大铰接角 " << loader.max_articulation_angle * 180 / M_PI << "°" << std::endl;
  }
};

}  // namespace loader_global_planner

#endif  // KINEMATICS_MODELS_HPP_