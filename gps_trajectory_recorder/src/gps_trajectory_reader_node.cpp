#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include "gps_trajectory_recorder/msg/gps_trajectory_point.hpp"
#include "gps_trajectory_recorder/msg/gps_trajectory.hpp"

#include <fstream>
#include <yaml-cpp/yaml.h>
#include <filesystem>
#include <cmath>
#include <algorithm>

class GPSTrajectoryReader : public rclcpp::Node
{
public:
    GPSTrajectoryReader() : Node("gps_trajectory_reader")
    {
        // 声明参数
        this->declare_parameter("trajectory_file", "");
        this->declare_parameter("trajectory_directory", "trajectories");
        this->declare_parameter("publish_frequency", 10.0);
        this->declare_parameter("lookahead_distance", 2.0);  // 前瞻距离
        this->declare_parameter("goal_tolerance", 0.5);      // 目标点容差
        this->declare_parameter("auto_load_latest", true);   // 自动加载最新轨迹
        this->declare_parameter("loop_trajectory", false);   // 循环播放轨迹
        this->declare_parameter("reverse_trajectory", false); // 反向播放轨迹

        // 获取参数
        trajectory_file_ = this->get_parameter("trajectory_file").as_string();
        trajectory_directory_ = this->get_parameter("trajectory_directory").as_string();
        publish_frequency_ = this->get_parameter("publish_frequency").as_double();
        lookahead_distance_ = this->get_parameter("lookahead_distance").as_double();
        goal_tolerance_ = this->get_parameter("goal_tolerance").as_double();
        auto_load_latest_ = this->get_parameter("auto_load_latest").as_bool();
        loop_trajectory_ = this->get_parameter("loop_trajectory").as_bool();
        reverse_trajectory_ = this->get_parameter("reverse_trajectory").as_bool();

        // 初始化变量
        trajectory_loaded_ = false;
        current_target_index_ = 0;
        is_following_ = false;
        trajectory_completed_ = false;

        // 发布话题
        target_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/target_pose", 10);

        target_velocity_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
            "/target_velocity", 10);

        path_pub_ = this->create_publisher<nav_msgs::msg::Path>(
            "/trajectory_path", 10);

        trajectory_pub_ = this->create_publisher<gps_trajectory_recorder::msg::GPSTrajectory>(
            "/loaded_trajectory", 10);

        current_target_index_pub_ = this->create_publisher<std_msgs::msg::Int32>(
            "/current_target_index", 10);

        // 服务
        load_trajectory_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "/load_trajectory",
            std::bind(&GPSTrajectoryReader::loadTrajectoryCallback, this,
                     std::placeholders::_1, std::placeholders::_2));

        start_following_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "/start_trajectory_following",
            std::bind(&GPSTrajectoryReader::startFollowingCallback, this,
                     std::placeholders::_1, std::placeholders::_2));

        stop_following_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "/stop_trajectory_following",
            std::bind(&GPSTrajectoryReader::stopFollowingCallback, this,
                     std::placeholders::_1, std::placeholders::_2));

        reset_trajectory_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "/reset_trajectory",
            std::bind(&GPSTrajectoryReader::resetTrajectoryCallback, this,
                     std::placeholders::_1, std::placeholders::_2));

        set_target_index_srv_ = this->create_service<std_srvs::srv::SetBool>(
            "/set_target_index",
            std::bind(&GPSTrajectoryReader::setTargetIndexCallback, this,
                     std::placeholders::_1, std::placeholders::_2));

        // 订阅当前位置
        current_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/current_pose", 10,
            std::bind(&GPSTrajectoryReader::currentPoseCallback, this, std::placeholders::_1));

        // 定时器
        publish_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / publish_frequency_)),
            std::bind(&GPSTrajectoryReader::publishTimerCallback, this));

        // 自动加载轨迹
        if (auto_load_latest_) {
            loadLatestTrajectory();
        } else if (!trajectory_file_.empty()) {
            loadTrajectoryFromFile(trajectory_file_);
        }

        RCLCPP_INFO(this->get_logger(), "GPS Trajectory Reader initialized");
        RCLCPP_INFO(this->get_logger(), "Publish frequency: %.1f Hz", publish_frequency_);
        RCLCPP_INFO(this->get_logger(), "Lookahead distance: %.2f m", lookahead_distance_);
        RCLCPP_INFO(this->get_logger(), "Goal tolerance: %.2f m", goal_tolerance_);
    }

private:
    void loadLatestTrajectory()
    {
        try {
            std::filesystem::path traj_dir(trajectory_directory_);
            if (!std::filesystem::exists(traj_dir)) {
                RCLCPP_WARN(this->get_logger(), "Trajectory directory does not exist: %s", 
                           trajectory_directory_.c_str());
                return;
            }

            // 查找最新的轨迹文件
            std::filesystem::file_time_type latest_time{};
            std::string latest_file;

            for (const auto& entry : std::filesystem::directory_iterator(traj_dir)) {
                if (entry.is_regular_file() && entry.path().extension() == ".yaml") {
                    auto file_time = entry.last_write_time();
                    if (file_time > latest_time) {
                        latest_time = file_time;
                        latest_file = entry.path().string();
                    }
                }
            }

            if (!latest_file.empty()) {
                loadTrajectoryFromFile(latest_file);
                RCLCPP_INFO(this->get_logger(), "Auto-loaded latest trajectory: %s", latest_file.c_str());
            } else {
                RCLCPP_WARN(this->get_logger(), "No trajectory files found in directory: %s", 
                           trajectory_directory_.c_str());
            }

        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Failed to auto-load trajectory: %s", e.what());
        }
    }

    bool loadTrajectoryFromFile(const std::string& filename)
    {
        try {
            YAML::Node config = YAML::LoadFile(filename);
            
            // 清空当前轨迹
            current_trajectory_.points.clear();
            
            // 加载轨迹信息
            if (config["trajectory_info"]) {
                auto info = config["trajectory_info"];
                current_trajectory_.trajectory_name = info["name"].as<std::string>();
                current_trajectory_.description = info["description"].as<std::string>();
                current_trajectory_.total_points = info["total_points"].as<uint32_t>();
                current_trajectory_.total_distance = info["total_distance"].as<double>();
                current_trajectory_.total_duration = info["total_duration"].as<double>();
                current_trajectory_.wheel_base = info["wheel_base"].as<float>();
                current_trajectory_.max_steering_angle = info["max_steering_angle"].as<float>();
                current_trajectory_.max_velocity = info["max_velocity"].as<float>();
                current_trajectory_.average_velocity = info["average_velocity"].as<float>();
                current_trajectory_.max_recorded_velocity = info["max_recorded_velocity"].as<float>();
            }

            // 加载边界信息
            if (config["bounds"]) {
                auto bounds = config["bounds"];
                current_trajectory_.min_latitude = bounds["min_latitude"].as<double>();
                current_trajectory_.max_latitude = bounds["max_latitude"].as<double>();
                current_trajectory_.min_longitude = bounds["min_longitude"].as<double>();
                current_trajectory_.max_longitude = bounds["max_longitude"].as<double>();
            }

            // 加载轨迹点
            if (config["trajectory_points"]) {
                for (const auto& point_yaml : config["trajectory_points"]) {
                    gps_trajectory_recorder::msg::GPSTrajectoryPoint point;
                    
                    point.sequence_id = point_yaml["sequence_id"].as<uint32_t>();
                    point.latitude = point_yaml["latitude"].as<double>();
                    point.longitude = point_yaml["longitude"].as<double>();
                    point.altitude = point_yaml["altitude"].as<double>();
                    point.gps_quality = point_yaml["gps_quality"].as<uint8_t>();
                    point.hdop = point_yaml["hdop"].as<float>();
                    
                    // 速度信息
                    if (point_yaml["velocity"]) {
                        auto vel = point_yaml["velocity"];
                        point.velocity.linear.x = vel["linear_x"].as<double>();
                        point.velocity.linear.y = vel["linear_y"].as<double>();
                        point.velocity.angular.z = vel["angular_z"].as<double>();
                    }
                    
                    point.steering_angle = point_yaml["steering_angle"].as<float>();
                    point.odometry_distance = point_yaml["odometry_distance"].as<double>();
                    point.wheel_base = current_trajectory_.wheel_base;
                    
                    current_trajectory_.points.push_back(point);
                }
            }

            // 如果需要反向轨迹
            if (reverse_trajectory_) {
                std::reverse(current_trajectory_.points.begin(), current_trajectory_.points.end());
                // 重新分配序号
                for (size_t i = 0; i < current_trajectory_.points.size(); ++i) {
                    current_trajectory_.points[i].sequence_id = i;
                }
            }

            trajectory_loaded_ = true;
            current_target_index_ = 0;
            trajectory_completed_ = false;

            // 设置轨迹头信息
            current_trajectory_.header.stamp = this->now();
            current_trajectory_.header.frame_id = "map";

            // 发布轨迹
            trajectory_pub_->publish(current_trajectory_);
            publishPath();

            RCLCPP_INFO(this->get_logger(), "Trajectory loaded successfully: %s", 
                       current_trajectory_.trajectory_name.c_str());
            RCLCPP_INFO(this->get_logger(), "Total points: %u, Distance: %.2f m, Duration: %.2f s",
                       current_trajectory_.total_points, 
                       current_trajectory_.total_distance,
                       current_trajectory_.total_duration);

            return true;

        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Failed to load trajectory from %s: %s", 
                        filename.c_str(), e.what());
            return false;
        }
    }

    void publishPath()
    {
        if (!trajectory_loaded_ || current_trajectory_.points.empty()) {
            return;
        }

        nav_msgs::msg::Path path;
        path.header.stamp = this->now();
        path.header.frame_id = "map";

        for (const auto& point : current_trajectory_.points) {
            geometry_msgs::msg::PoseStamped pose_stamped;
            pose_stamped.header = path.header;
            
            // 将GPS坐标转换为局部坐标 (这里简化处理，实际应用中需要更精确的坐标转换)
            pose_stamped.pose.position.x = (point.longitude - current_trajectory_.min_longitude) * 111320.0;
            pose_stamped.pose.position.y = (point.latitude - current_trajectory_.min_latitude) * 110540.0;
            pose_stamped.pose.position.z = point.altitude;
            
            // 设置朝向 (基于速度方向)
            double yaw = std::atan2(point.velocity.linear.y, point.velocity.linear.x);
            pose_stamped.pose.orientation.z = std::sin(yaw * 0.5);
            pose_stamped.pose.orientation.w = std::cos(yaw * 0.5);
            
            path.poses.push_back(pose_stamped);
        }

        path_pub_->publish(path);
    }

    void currentPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        current_pose_ = *msg;
        current_pose_received_ = true;

        if (is_following_ && trajectory_loaded_) {
            updateTargetPoint();
        }
    }

    void updateTargetPoint()
    {
        if (current_trajectory_.points.empty() || trajectory_completed_) {
            return;
        }

        // 找到最近的轨迹点
        size_t closest_index = findClosestPoint();
        
        // 基于前瞻距离找到目标点
        size_t target_index = findLookaheadPoint(closest_index);
        
        current_target_index_ = target_index;

        // 检查是否到达轨迹终点
        if (target_index >= current_trajectory_.points.size() - 1) {
            if (loop_trajectory_) {
                current_target_index_ = 0;  // 重新开始
            } else {
                trajectory_completed_ = true;
                is_following_ = false;
                RCLCPP_INFO(this->get_logger(), "Trajectory following completed!");
                return;
            }
        }
    }

    size_t findClosestPoint()
    {
        if (current_trajectory_.points.empty() || !current_pose_received_) {
            return 0;
        }

        double min_distance = std::numeric_limits<double>::max();
        size_t closest_index = current_target_index_;

        // 从当前目标点附近开始搜索，避免回退
        size_t search_start = std::max(0, static_cast<int>(current_target_index_) - 5);
        size_t search_end = std::min(current_trajectory_.points.size(), current_target_index_ + 20);

        for (size_t i = search_start; i < search_end; ++i) {
            double distance = calculateDistance2D(current_trajectory_.points[i]);
            if (distance < min_distance) {
                min_distance = distance;
                closest_index = i;
            }
        }

        return closest_index;
    }

    size_t findLookaheadPoint(size_t start_index)
    {
        if (current_trajectory_.points.empty()) {
            return 0;
        }

        for (size_t i = start_index; i < current_trajectory_.points.size(); ++i) {
            double distance = calculateDistance2D(current_trajectory_.points[i]);
            if (distance >= lookahead_distance_) {
                return i;
            }
        }

        // 如果没有找到足够远的点，返回最后一个点
        return current_trajectory_.points.size() - 1;
    }

    double calculateDistance2D(const gps_trajectory_recorder::msg::GPSTrajectoryPoint& point)
    {
        // 简化的2D距离计算 (实际应用中需要更精确的GPS坐标转换)
        double dx = (point.longitude - current_trajectory_.min_longitude) * 111320.0 - current_pose_.pose.position.x;
        double dy = (point.latitude - current_trajectory_.min_latitude) * 110540.0 - current_pose_.pose.position.y;
        return std::sqrt(dx * dx + dy * dy);
    }

    void publishTimerCallback()
    {
        if (!is_following_ || !trajectory_loaded_ || trajectory_completed_) {
            return;
        }

        if (current_target_index_ >= current_trajectory_.points.size()) {
            return;
        }

        // 发布目标位姿
        publishTargetPose();
        
        // 发布目标速度
        publishTargetVelocity();
        
        // 发布当前目标索引
        std_msgs::msg::Int32 index_msg;
        index_msg.data = current_target_index_;
        current_target_index_pub_->publish(index_msg);
    }

    void publishTargetPose()
    {
        if (current_target_index_ >= current_trajectory_.points.size()) {
            return;
        }

        const auto& target_point = current_trajectory_.points[current_target_index_];
        
        geometry_msgs::msg::PoseStamped target_pose;
        target_pose.header.stamp = this->now();
        target_pose.header.frame_id = "map";
        
        // GPS坐标转换为局部坐标
        target_pose.pose.position.x = (target_point.longitude - current_trajectory_.min_longitude) * 111320.0;
        target_pose.pose.position.y = (target_point.latitude - current_trajectory_.min_latitude) * 110540.0;
        target_pose.pose.position.z = target_point.altitude;
        
        // 计算朝向 (基于下一个点的方向)
        if (current_target_index_ < current_trajectory_.points.size() - 1) {
            const auto& next_point = current_trajectory_.points[current_target_index_ + 1];
            double dx = (next_point.longitude - target_point.longitude) * 111320.0;
            double dy = (next_point.latitude - target_point.latitude) * 110540.0;
            double yaw = std::atan2(dy, dx);
            
            target_pose.pose.orientation.z = std::sin(yaw * 0.5);
            target_pose.pose.orientation.w = std::cos(yaw * 0.5);
        } else {
            // 最后一个点，保持当前朝向
            target_pose.pose.orientation.w = 1.0;
        }
        
        target_pose_pub_->publish(target_pose);
    }

    void publishTargetVelocity()
    {
        if (current_target_index_ >= current_trajectory_.points.size()) {
            return;
        }

        const auto& target_point = current_trajectory_.points[current_target_index_];
        target_velocity_pub_->publish(target_point.velocity);
    }

    // 服务回调函数
    void loadTrajectoryCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        (void)request;
        
        if (trajectory_file_.empty()) {
            loadLatestTrajectory();
        } else {
            if (loadTrajectoryFromFile(trajectory_file_)) {
                response->success = true;
                response->message = "Trajectory loaded successfully: " + current_trajectory_.trajectory_name;
            } else {
                response->success = false;
                response->message = "Failed to load trajectory";
            }
        }
    }

    void startFollowingCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        (void)request;
        
        if (!trajectory_loaded_) {
            response->success = false;
            response->message = "No trajectory loaded";
            return;
        }

        if (is_following_) {
            response->success = false;
            response->message = "Already following trajectory";
            return;
        }

        is_following_ = true;
        trajectory_completed_ = false;
        response->success = true;
        response->message = "Started trajectory following";
        
        RCLCPP_INFO(this->get_logger(), "Started trajectory following: %s", 
                   current_trajectory_.trajectory_name.c_str());
    }

    void stopFollowingCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        (void)request;
        
        is_following_ = false;
        response->success = true;
        response->message = "Stopped trajectory following";
        
        RCLCPP_INFO(this->get_logger(), "Stopped trajectory following");
    }

    void resetTrajectoryCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        (void)request;
        
        current_target_index_ = 0;
        trajectory_completed_ = false;
        response->success = true;
        response->message = "Trajectory reset to start";
        
        RCLCPP_INFO(this->get_logger(), "Trajectory reset to start");
    }

    void setTargetIndexCallback(
        const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
        std::shared_ptr<std_srvs::srv::SetBool::Response> response)
    {
        // 这里使用SetBool服务的data字段作为索引值的简化处理
        // 实际应用中可能需要自定义服务类型
        size_t new_index = request->data ? 1 : 0;  // 简化处理
        
        if (trajectory_loaded_ && new_index < current_trajectory_.points.size()) {
            current_target_index_ = new_index;
            trajectory_completed_ = false;
            response->success = true;
            response->message = "Target index set to: " + std::to_string(new_index);
        } else {
            response->success = false;
            response->message = "Invalid target index or no trajectory loaded";
        }
    }

    // 成员变量
    std::string trajectory_file_;
    std::string trajectory_directory_;
    double publish_frequency_;
    double lookahead_distance_;
    double goal_tolerance_;
    bool auto_load_latest_;
    bool loop_trajectory_;
    bool reverse_trajectory_;

    bool trajectory_loaded_;
    size_t current_target_index_;
    bool is_following_;
    bool trajectory_completed_;
    bool current_pose_received_ = false;

    geometry_msgs::msg::PoseStamped current_pose_;
    gps_trajectory_recorder::msg::GPSTrajectory current_trajectory_;

    // ROS2接口
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pose_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr target_velocity_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<gps_trajectory_recorder::msg::GPSTrajectory>::SharedPtr trajectory_pub_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr current_target_index_pub_;

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr current_pose_sub_;

    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr load_trajectory_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_following_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_following_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_trajectory_srv_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr set_target_index_srv_;

    rclcpp::TimerBase::SharedPtr publish_timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<GPSTrajectoryReader>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}