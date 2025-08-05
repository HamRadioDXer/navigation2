#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include "loader_global_planner/loader_global_planner.hpp"

class LoaderPlannerDemo : public rclcpp::Node
{
public:
  LoaderPlannerDemo() : Node("loader_planner_demo")
  {
    // 创建发布器
    goal_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("goal_pose", 10);
    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("demo_markers", 10);
    
    // 创建定时器，定期发送演示目标
    timer_ = this->create_wall_timer(
      std::chrono::seconds(10),
      std::bind(&LoaderPlannerDemo::publishDemoGoals, this));
    
    RCLCPP_INFO(this->get_logger(), "装载机路径规划演示节点已启动");
    
    // 创建演示工作点
    createDemoWorkPoints();
    
    // 发布工作区域标记
    publishWorkZoneMarkers();
  }

private:
  void createDemoWorkPoints()
  {
    // 装载点 - 原料堆附近
    loader_global_planner::WorkPoint loading_point1;
    loading_point1.pose.position.x = 10.0;
    loading_point1.pose.position.y = 5.0;
    loading_point1.pose.position.z = 0.0;
    loading_point1.pose.orientation.w = 1.0;
    loading_point1.task_type = loader_global_planner::WorkTaskType::LOADING;
    loading_point1.priority = 1.0;
    loading_point1.is_accessible = true;
    loading_point1.zone_id = "loading_zone_1";
    demo_work_points_.push_back(loading_point1);
    
    // 装载点2
    loader_global_planner::WorkPoint loading_point2;
    loading_point2.pose.position.x = 15.0;
    loading_point2.pose.position.y = 8.0;
    loading_point2.pose.position.z = 0.0;
    loading_point2.pose.orientation.w = 1.0;
    loading_point2.task_type = loader_global_planner::WorkTaskType::LOADING;
    loading_point2.priority = 0.8;
    loading_point2.is_accessible = true;
    loading_point2.zone_id = "loading_zone_2";
    demo_work_points_.push_back(loading_point2);
    
    // 倾倒点 - 运输车辆装载区
    loader_global_planner::WorkPoint dumping_point1;
    dumping_point1.pose.position.x = 25.0;
    dumping_point1.pose.position.y = 15.0;
    dumping_point1.pose.position.z = 0.0;
    dumping_point1.pose.orientation.w = 1.0;
    dumping_point1.task_type = loader_global_planner::WorkTaskType::DUMPING;
    dumping_point1.priority = 1.0;
    dumping_point1.is_accessible = true;
    dumping_point1.zone_id = "dumping_zone_1";
    demo_work_points_.push_back(dumping_point1);
    
    // 倾倒点2
    loader_global_planner::WorkPoint dumping_point2;
    dumping_point2.pose.position.x = 30.0;
    dumping_point2.pose.position.y = 12.0;
    dumping_point2.pose.position.z = 0.0;
    dumping_point2.pose.orientation.w = 1.0;
    dumping_point2.task_type = loader_global_planner::WorkTaskType::DUMPING;
    dumping_point2.priority = 0.9;
    dumping_point2.is_accessible = true;
    dumping_point2.zone_id = "dumping_zone_2";
    demo_work_points_.push_back(dumping_point2);
    
    // 运输点 - 中转区域
    loader_global_planner::WorkPoint transport_point;
    transport_point.pose.position.x = 20.0;
    transport_point.pose.position.y = 10.0;
    transport_point.pose.position.z = 0.0;
    transport_point.pose.orientation.w = 1.0;
    transport_point.task_type = loader_global_planner::WorkTaskType::TRANSPORT;
    transport_point.priority = 0.7;
    transport_point.is_accessible = true;
    transport_point.zone_id = "transport_zone_1";
    demo_work_points_.push_back(transport_point);
    
    RCLCPP_INFO(this->get_logger(), "已创建 %zu 个演示工作点", demo_work_points_.size());
  }
  
  void publishDemoGoals()
  {
    static int goal_index = 0;
    
    if (demo_work_points_.empty()) {
      return;
    }
    
    // 循环发送不同的目标点
    const auto& work_point = demo_work_points_[goal_index % demo_work_points_.size()];
    
    geometry_msgs::msg::PoseStamped goal_msg;
    goal_msg.header.stamp = this->get_clock()->now();
    goal_msg.header.frame_id = "map";
    goal_msg.pose = work_point.pose;
    
    goal_pub_->publish(goal_msg);
    
    RCLCPP_INFO(this->get_logger(), 
                "发送目标点 %d: %s 任务 at (%.1f, %.1f)",
                goal_index + 1,
                taskTypeToString(work_point.task_type).c_str(),
                work_point.pose.position.x,
                work_point.pose.position.y);
    
    goal_index++;
  }
  
  void publishWorkZoneMarkers()
  {
    visualization_msgs::msg::MarkerArray marker_array;
    
    for (size_t i = 0; i < demo_work_points_.size(); ++i) {
      const auto& work_point = demo_work_points_[i];
      
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = "map";
      marker.header.stamp = this->get_clock()->now();
      marker.ns = "work_zones";
      marker.id = i;
      marker.type = visualization_msgs::msg::Marker::CYLINDER;
      marker.action = visualization_msgs::msg::Marker::ADD;
      
      marker.pose = work_point.pose;
      marker.scale.x = 4.0;  // 工作区域直径
      marker.scale.y = 4.0;
      marker.scale.z = 0.5;  // 高度
      
      // 根据任务类型设置颜色
      switch (work_point.task_type) {
        case loader_global_planner::WorkTaskType::LOADING:
          marker.color.r = 0.0; marker.color.g = 1.0; marker.color.b = 0.0; // 绿色
          break;
        case loader_global_planner::WorkTaskType::DUMPING:
          marker.color.r = 1.0; marker.color.g = 0.0; marker.color.b = 0.0; // 红色
          break;
        case loader_global_planner::WorkTaskType::TRANSPORT:
          marker.color.r = 0.0; marker.color.g = 0.0; marker.color.b = 1.0; // 蓝色
          break;
        default:
          marker.color.r = 1.0; marker.color.g = 1.0; marker.color.b = 0.0; // 黄色
          break;
      }
      marker.color.a = 0.3;  // 透明度
      
      marker.lifetime = rclcpp::Duration::from_seconds(0);  // 永久显示
      
      marker_array.markers.push_back(marker);
      
      // 添加文本标签
      visualization_msgs::msg::Marker text_marker;
      text_marker.header = marker.header;
      text_marker.ns = "work_zone_labels";
      text_marker.id = i;
      text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      text_marker.action = visualization_msgs::msg::Marker::ADD;
      
      text_marker.pose = work_point.pose;
      text_marker.pose.position.z += 1.0;  // 在工作区域上方显示文本
      
      text_marker.scale.z = 1.0;  // 文本大小
      text_marker.color.r = 1.0;
      text_marker.color.g = 1.0;
      text_marker.color.b = 1.0;
      text_marker.color.a = 1.0;
      
      text_marker.text = taskTypeToString(work_point.task_type) + 
                        " Zone " + std::to_string(i + 1);
      text_marker.lifetime = rclcpp::Duration::from_seconds(0);
      
      marker_array.markers.push_back(text_marker);
    }
    
    marker_pub_->publish(marker_array);
    
    RCLCPP_INFO(this->get_logger(), "已发布工作区域可视化标记");
  }
  
  std::string taskTypeToString(loader_global_planner::WorkTaskType task_type)
  {
    switch (task_type) {
      case loader_global_planner::WorkTaskType::LOADING:
        return "LOADING";
      case loader_global_planner::WorkTaskType::DUMPING:
        return "DUMPING";
      case loader_global_planner::WorkTaskType::TRANSPORT:
        return "TRANSPORT";
      case loader_global_planner::WorkTaskType::RETURN:
        return "RETURN";
      case loader_global_planner::WorkTaskType::IDLE:
        return "IDLE";
      default:
        return "UNKNOWN";
    }
  }

private:
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  
  std::vector<loader_global_planner::WorkPoint> demo_work_points_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  
  auto node = std::make_shared<LoaderPlannerDemo>();
  
  RCLCPP_INFO(node->get_logger(), "装载机路径规划演示程序开始运行...");
  RCLCPP_INFO(node->get_logger(), "演示包含以下功能:");
  RCLCPP_INFO(node->get_logger(), "- 多种任务类型的工作点");
  RCLCPP_INFO(node->get_logger(), "- 自动目标点发送");
  RCLCPP_INFO(node->get_logger(), "- 工作区域可视化");
  RCLCPP_INFO(node->get_logger(), "- 任务优化排序");
  
  rclcpp::spin(node);
  rclcpp::shutdown();
  
  return 0;
}