#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "gps_trajectory_recorder/msg/gps_trajectory_point.hpp"
#include "gps_trajectory_recorder/msg/gps_trajectory.hpp"

#include <fstream>
#include <sstream>
#include <iomanip>
#include <filesystem>
#include <cmath>

class GPSTrajectoryRecorder : public rclcpp::Node
{
public:
    GPSTrajectoryRecorder() : Node("gps_trajectory_recorder")
    {
        // 声明参数
        this->declare_parameter("trajectory_name", "default_trajectory");
        this->declare_parameter("output_directory", "trajectories");
        this->declare_parameter("recording_frequency", 10.0);
        this->declare_parameter("wheel_base", 2.7);  // 默认轴距2.7米
        this->declare_parameter("max_steering_angle", 0.6);  // 默认最大转向角
        this->declare_parameter("max_velocity", 15.0);  // 默认最大速度
        this->declare_parameter("min_gps_quality", 1);  // 最小GPS质量要求
        this->declare_parameter("auto_start_recording", false);

        // 获取参数
        trajectory_name_ = this->get_parameter("trajectory_name").as_string();
        output_directory_ = this->get_parameter("output_directory").as_string();
        recording_frequency_ = this->get_parameter("recording_frequency").as_double();
        wheel_base_ = this->get_parameter("wheel_base").as_double();
        max_steering_angle_ = this->get_parameter("max_steering_angle").as_double();
        max_velocity_ = this->get_parameter("max_velocity").as_double();
        min_gps_quality_ = this->get_parameter("min_gps_quality").as_int();
        auto_start_recording_ = this->get_parameter("auto_start_recording").as_bool();

        // 初始化变量
        is_recording_ = auto_start_recording_;
        sequence_id_ = 0;
        total_distance_ = 0.0;
        last_valid_position_set_ = false;

        // 创建输出目录
        std::filesystem::create_directories(output_directory_);

        // 订阅话题
        gps_sub_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(
            "/gps/fix", 10,
            std::bind(&GPSTrajectoryRecorder::gpsCallback, this, std::placeholders::_1));

        velocity_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10,
            std::bind(&GPSTrajectoryRecorder::velocityCallback, this, std::placeholders::_1));

        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10,
            std::bind(&GPSTrajectoryRecorder::odomCallback, this, std::placeholders::_1));

        steering_sub_ = this->create_subscription<std_msgs::msg::Float32>(
            "/steering_angle", 10,
            std::bind(&GPSTrajectoryRecorder::steeringCallback, this, std::placeholders::_1));

        // 发布话题
        trajectory_pub_ = this->create_publisher<gps_trajectory_recorder::msg::GPSTrajectory>(
            "/gps_trajectory", 10);

        current_point_pub_ = this->create_publisher<gps_trajectory_recorder::msg::GPSTrajectoryPoint>(
            "/current_gps_point", 10);

        // 服务
        start_recording_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "/start_gps_recording",
            std::bind(&GPSTrajectoryRecorder::startRecordingCallback, this,
                     std::placeholders::_1, std::placeholders::_2));

        stop_recording_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "/stop_gps_recording",
            std::bind(&GPSTrajectoryRecorder::stopRecordingCallback, this,
                     std::placeholders::_1, std::placeholders::_2));

        save_trajectory_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "/save_gps_trajectory",
            std::bind(&GPSTrajectoryRecorder::saveTrajectoryCallback, this,
                     std::placeholders::_1, std::placeholders::_2));

        // 定时器
        recording_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / recording_frequency_)),
            std::bind(&GPSTrajectoryRecorder::recordingTimerCallback, this));

        // 初始化轨迹
        initializeTrajectory();

        RCLCPP_INFO(this->get_logger(), "GPS Trajectory Recorder initialized");
        RCLCPP_INFO(this->get_logger(), "Trajectory name: %s", trajectory_name_.c_str());
        RCLCPP_INFO(this->get_logger(), "Recording frequency: %.1f Hz", recording_frequency_);
        RCLCPP_INFO(this->get_logger(), "Auto start recording: %s", 
                   auto_start_recording_ ? "true" : "false");
    }

private:
    void initializeTrajectory()
    {
        current_trajectory_.header.stamp = this->now();
        current_trajectory_.header.frame_id = "map";
        current_trajectory_.trajectory_name = trajectory_name_;
        current_trajectory_.description = "GPS trajectory recorded for Ackermann chassis";
        current_trajectory_.start_time = this->now();
        current_trajectory_.wheel_base = wheel_base_;
        current_trajectory_.max_steering_angle = max_steering_angle_;
        current_trajectory_.max_velocity = max_velocity_;
        current_trajectory_.points.clear();
        
        // 重置统计信息
        sequence_id_ = 0;
        total_distance_ = 0.0;
        last_valid_position_set_ = false;
    }

    void gpsCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg)
    {
        current_gps_fix_ = *msg;
        gps_received_ = true;
    }

    void velocityCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        current_velocity_ = *msg;
        velocity_received_ = true;
    }

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        current_odom_ = *msg;
        odom_received_ = true;
    }

    void steeringCallback(const std_msgs::msg::Float32::SharedPtr msg)
    {
        current_steering_angle_ = msg->data;
        steering_received_ = true;
    }

    void recordingTimerCallback()
    {
        if (!is_recording_ || !gps_received_) {
            return;
        }

        // 检查GPS质量
        if (current_gps_fix_.status.status < min_gps_quality_) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                "GPS quality too low: %d (minimum: %d)",
                                current_gps_fix_.status.status, min_gps_quality_);
            return;
        }

        // 创建轨迹点
        gps_trajectory_recorder::msg::GPSTrajectoryPoint point;
        
        // 填充时间戳
        point.header.stamp = this->now();
        point.header.frame_id = "gps";
        
        // GPS坐标
        point.latitude = current_gps_fix_.latitude;
        point.longitude = current_gps_fix_.longitude;
        point.altitude = current_gps_fix_.altitude;
        
        // GPS质量信息
        point.gps_quality = current_gps_fix_.status.status;
        point.satellites = 0;  // NavSatFix没有直接提供卫星数量
        point.hdop = static_cast<float>(current_gps_fix_.position_covariance[0]);
        
        // 车辆状态
        if (velocity_received_) {
            point.velocity = current_velocity_;
        }
        
        if (steering_received_) {
            point.steering_angle = current_steering_angle_;
        }
        
        point.wheel_base = wheel_base_;
        
        // 里程计信息
        if (odom_received_) {
            point.pose = current_odom_.pose.pose;
            
            // 计算累计距离
            if (last_valid_position_set_) {
                double distance = calculateDistance(
                    last_valid_latitude_, last_valid_longitude_,
                    point.latitude, point.longitude);
                total_distance_ += distance;
            }
            
            point.odometry_distance = total_distance_;
        }
        
        // 序号和描述
        point.sequence_id = sequence_id_++;
        point.description = "";
        
        // 更新最后有效位置
        last_valid_latitude_ = point.latitude;
        last_valid_longitude_ = point.longitude;
        last_valid_position_set_ = true;
        
        // 添加到轨迹
        current_trajectory_.points.push_back(point);
        
        // 发布当前点
        current_point_pub_->publish(point);
        
        // 更新轨迹统计信息
        updateTrajectoryStatistics();
        
        RCLCPP_DEBUG(this->get_logger(), 
                    "Recorded point %u: lat=%.6f, lon=%.6f, alt=%.2f",
                    point.sequence_id, point.latitude, point.longitude, point.altitude);
    }

    void updateTrajectoryStatistics()
    {
        if (current_trajectory_.points.empty()) {
            return;
        }

        current_trajectory_.total_points = current_trajectory_.points.size();
        current_trajectory_.total_distance = total_distance_;
        
        // 计算时长
        auto start_time = rclcpp::Time(current_trajectory_.start_time);
        auto current_time = this->now();
        current_trajectory_.total_duration = (current_time - start_time).seconds();
        
        // 计算平均速度
        if (current_trajectory_.total_duration > 0) {
            current_trajectory_.average_velocity = 
                current_trajectory_.total_distance / current_trajectory_.total_duration;
        }
        
        // 计算边界和其他统计信息
        calculateBounds();
        calculateStatistics();
    }

    void calculateBounds()
    {
        if (current_trajectory_.points.empty()) {
            return;
        }

        auto& points = current_trajectory_.points;
        current_trajectory_.min_latitude = points[0].latitude;
        current_trajectory_.max_latitude = points[0].latitude;
        current_trajectory_.min_longitude = points[0].longitude;
        current_trajectory_.max_longitude = points[0].longitude;
        current_trajectory_.min_altitude = points[0].altitude;
        current_trajectory_.max_altitude = points[0].altitude;

        for (const auto& point : points) {
            current_trajectory_.min_latitude = std::min(current_trajectory_.min_latitude, point.latitude);
            current_trajectory_.max_latitude = std::max(current_trajectory_.max_latitude, point.latitude);
            current_trajectory_.min_longitude = std::min(current_trajectory_.min_longitude, point.longitude);
            current_trajectory_.max_longitude = std::max(current_trajectory_.max_longitude, point.longitude);
            current_trajectory_.min_altitude = std::min(current_trajectory_.min_altitude, point.altitude);
            current_trajectory_.max_altitude = std::max(current_trajectory_.max_altitude, point.altitude);
        }
    }

    void calculateStatistics()
    {
        if (current_trajectory_.points.empty()) {
            return;
        }

        float max_vel = 0.0;
        float total_vel = 0.0;
        float total_accuracy = 0.0;
        int valid_vel_count = 0;

        for (const auto& point : current_trajectory_.points) {
            // 计算速度统计
            float speed = std::sqrt(
                point.velocity.linear.x * point.velocity.linear.x +
                point.velocity.linear.y * point.velocity.linear.y);
            
            if (speed > 0.01) {  // 忽略极小速度
                total_vel += speed;
                valid_vel_count++;
                max_vel = std::max(max_vel, speed);
            }
            
            // GPS精度统计
            total_accuracy += point.hdop;
        }

        if (valid_vel_count > 0) {
            current_trajectory_.average_velocity = total_vel / valid_vel_count;
        }
        
        current_trajectory_.max_recorded_velocity = max_vel;
        current_trajectory_.average_gps_accuracy = total_accuracy / current_trajectory_.points.size();
    }

    double calculateDistance(double lat1, double lon1, double lat2, double lon2)
    {
        // 使用Haversine公式计算两点间距离
        const double R = 6371000.0;  // 地球半径（米）
        
        double lat1_rad = lat1 * M_PI / 180.0;
        double lat2_rad = lat2 * M_PI / 180.0;
        double dlat = (lat2 - lat1) * M_PI / 180.0;
        double dlon = (lon2 - lon1) * M_PI / 180.0;
        
        double a = std::sin(dlat/2) * std::sin(dlat/2) +
                  std::cos(lat1_rad) * std::cos(lat2_rad) *
                  std::sin(dlon/2) * std::sin(dlon/2);
        
        double c = 2 * std::atan2(std::sqrt(a), std::sqrt(1-a));
        
        return R * c;
    }

    void startRecordingCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        (void)request;  // 未使用的参数
        
        if (is_recording_) {
            response->success = false;
            response->message = "Recording is already active";
        } else {
            is_recording_ = true;
            initializeTrajectory();
            response->success = true;
            response->message = "GPS trajectory recording started";
            RCLCPP_INFO(this->get_logger(), "GPS trajectory recording started");
        }
    }

    void stopRecordingCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        (void)request;  // 未使用的参数
        
        if (!is_recording_) {
            response->success = false;
            response->message = "Recording is not active";
        } else {
            is_recording_ = false;
            current_trajectory_.end_time = this->now();
            updateTrajectoryStatistics();
            
            response->success = true;
            response->message = "GPS trajectory recording stopped. Points recorded: " + 
                              std::to_string(current_trajectory_.points.size());
            
            RCLCPP_INFO(this->get_logger(), "GPS trajectory recording stopped. %u points recorded",
                       current_trajectory_.total_points);
        }
    }

    void saveTrajectoryCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        (void)request;  // 未使用的参数
        
        if (current_trajectory_.points.empty()) {
            response->success = false;
            response->message = "No trajectory data to save";
            return;
        }

        try {
            // 生成文件名
            auto now = std::chrono::system_clock::now();
            auto time_t = std::chrono::system_clock::to_time_t(now);
            std::stringstream ss;
            ss << output_directory_ << "/" << trajectory_name_ << "_"
               << std::put_time(std::localtime(&time_t), "%Y%m%d_%H%M%S") << ".yaml";
            
            std::string filename = ss.str();
            
            // 保存为YAML格式
            saveTrajectoryToYAML(filename);
            
            // 发布完整轨迹
            trajectory_pub_->publish(current_trajectory_);
            
            response->success = true;
            response->message = "Trajectory saved to: " + filename;
            
            RCLCPP_INFO(this->get_logger(), "Trajectory saved to: %s", filename.c_str());
            
        } catch (const std::exception& e) {
            response->success = false;
            response->message = "Failed to save trajectory: " + std::string(e.what());
            RCLCPP_ERROR(this->get_logger(), "Failed to save trajectory: %s", e.what());
        }
    }

    void saveTrajectoryToYAML(const std::string& filename)
    {
        std::ofstream file(filename);
        if (!file.is_open()) {
            throw std::runtime_error("Cannot open file: " + filename);
        }

        // 写入YAML格式的轨迹数据
        file << "# GPS Trajectory Data for Ackermann Chassis\n";
        file << "trajectory_info:\n";
        file << "  name: \"" << current_trajectory_.trajectory_name << "\"\n";
        file << "  description: \"" << current_trajectory_.description << "\"\n";
        file << "  total_points: " << current_trajectory_.total_points << "\n";
        file << "  total_distance: " << current_trajectory_.total_distance << "\n";
        file << "  total_duration: " << current_trajectory_.total_duration << "\n";
        file << "  wheel_base: " << current_trajectory_.wheel_base << "\n";
        file << "  max_steering_angle: " << current_trajectory_.max_steering_angle << "\n";
        file << "  max_velocity: " << current_trajectory_.max_velocity << "\n";
        file << "  average_velocity: " << current_trajectory_.average_velocity << "\n";
        file << "  max_recorded_velocity: " << current_trajectory_.max_recorded_velocity << "\n";
        
        file << "bounds:\n";
        file << "  min_latitude: " << std::fixed << std::setprecision(8) << current_trajectory_.min_latitude << "\n";
        file << "  max_latitude: " << std::fixed << std::setprecision(8) << current_trajectory_.max_latitude << "\n";
        file << "  min_longitude: " << std::fixed << std::setprecision(8) << current_trajectory_.min_longitude << "\n";
        file << "  max_longitude: " << std::fixed << std::setprecision(8) << current_trajectory_.max_longitude << "\n";
        
        file << "trajectory_points:\n";
        for (const auto& point : current_trajectory_.points) {
            file << "  - sequence_id: " << point.sequence_id << "\n";
            file << "    timestamp: " << point.header.stamp.sec << "." << point.header.stamp.nanosec << "\n";
            file << "    latitude: " << std::fixed << std::setprecision(8) << point.latitude << "\n";
            file << "    longitude: " << std::fixed << std::setprecision(8) << point.longitude << "\n";
            file << "    altitude: " << std::fixed << std::setprecision(3) << point.altitude << "\n";
            file << "    gps_quality: " << static_cast<int>(point.gps_quality) << "\n";
            file << "    hdop: " << point.hdop << "\n";
            file << "    velocity:\n";
            file << "      linear_x: " << point.velocity.linear.x << "\n";
            file << "      linear_y: " << point.velocity.linear.y << "\n";
            file << "      angular_z: " << point.velocity.angular.z << "\n";
            file << "    steering_angle: " << point.steering_angle << "\n";
            file << "    odometry_distance: " << point.odometry_distance << "\n";
        }

        file.close();
    }

    // 成员变量
    std::string trajectory_name_;
    std::string output_directory_;
    double recording_frequency_;
    double wheel_base_;
    double max_steering_angle_;
    double max_velocity_;
    int min_gps_quality_;
    bool auto_start_recording_;

    bool is_recording_;
    uint32_t sequence_id_;
    double total_distance_;
    bool last_valid_position_set_;
    double last_valid_latitude_;
    double last_valid_longitude_;

    // 当前数据
    sensor_msgs::msg::NavSatFix current_gps_fix_;
    geometry_msgs::msg::Twist current_velocity_;
    nav_msgs::msg::Odometry current_odom_;
    float current_steering_angle_;

    // 数据接收标志
    bool gps_received_ = false;
    bool velocity_received_ = false;
    bool odom_received_ = false;
    bool steering_received_ = false;

    // 当前轨迹
    gps_trajectory_recorder::msg::GPSTrajectory current_trajectory_;

    // ROS2接口
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr velocity_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr steering_sub_;

    rclcpp::Publisher<gps_trajectory_recorder::msg::GPSTrajectory>::SharedPtr trajectory_pub_;
    rclcpp::Publisher<gps_trajectory_recorder::msg::GPSTrajectoryPoint>::SharedPtr current_point_pub_;

    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_recording_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_recording_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_trajectory_srv_;

    rclcpp::TimerBase::SharedPtr recording_timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<GPSTrajectoryRecorder>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}