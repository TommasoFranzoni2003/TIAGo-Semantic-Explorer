// OPTIONAL TASK 2 - Frontier Goal Selection
// AI used in explanation of frontier selection process and to support code development
#pragma once

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <utility>

class SelectFrontierGoalBehavior : public BT::SyncActionNode
{
public:
  SelectFrontierGoalBehavior(
    const std::string & name,
    const BT::NodeConfig & config,
    const BT::RosNodeParams & params);

  static BT::PortsList providedPorts()
  {
    return {
        /* input: 
          - /map -> the currently already explored map
          - reached_threshold -> threshold that defines when a new frontier is reached
          - min_obstacle_clearance -> threshod of distance we want to keep to occupied places
          - failed_goal -> tracking failed selected goals so they don't get chosen again
          - goal_timeout_sec -> timeout in sec before blacklisting an unreached frontier 
          - stal_timeout_sec -> timeout in sec without moving before blacklisting
          - goal_topic -> "goal_pose" topic for NAV2
        output: 
          - frontier_goal -> next frontier cell we want to reach is written to blackboard
        // leads to this cycle: choose frontier -> move to frontier --> stop at 45cm before frontier -> reevaluate where to move
      */
      BT::InputPort<std::string>("map_topic", "/map", "OccupancyGrid topic"),
      BT::InputPort<double>("reach_threshold", 0.35, "Distance (m) to consider current frontier reached"),
      BT::InputPort<double>("min_obstacle_clearance", 0.35, "Minimum clearance (m) from occupied cells"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("failed_goal", "Optional pose of a goal that failed navigation"),
      BT::InputPort<double>("goal_timeout_sec", 20.0, "Timeout (s) before blacklisting an unreached frontier"),
      BT::InputPort<std::string>("goal_topic", "/goal_pose", "Nav2 goal_pose topic"),
      BT::InputPort<double>("stall_timeout_sec", 5.0, "Max time (s) without moving before blacklisting"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("frontier_goal")
    };
  }

  BT::NodeStatus tick() override;

private:
  // needed in the cpp to get newest map as subscriber
  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  
  // checks neighbours to see if one is unknown and could be explored
  bool hasUnknownNeighbor(const nav_msgs::msg::OccupancyGrid & grid, int mx, int my) const;
  
  // checks if any cells are "out of bounds" or "occupied"
  bool isSafeFromObstacles(
    const nav_msgs::msg::OccupancyGrid & grid, int mx, int my, int clearance_cells) const;
  // converts discrete map coordinates from the cell map to continuous world coordinates in meters
  geometry_msgs::msg::PoseStamped gridToPoseStamped(
    const nav_msgs::msg::OccupancyGrid & grid, int mx, int my) const;

  // shared ROS2 node used to create subscriptions etc. 
  rclcpp::Node::SharedPtr node_;
  // map_sub holds the /map subscriber and tracks topics that are subscribed to
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  std::string subscribed_topic_;
  
  // buffer and listener used to get tiago live pose
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  
  // stores the most recent occupancy grid received from map
  // map mutex protects latest map so subscription callback and tick dont race on memorz access
  std::mutex map_mutex_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
  
  // has active goal and active goal make sure we only have one frontier goal at a time
  // only will be changed if goal reached or invalidated
  // failed goals stores goals that were out of reach and should not be picked again
  bool has_active_goal_ = false;
  geometry_msgs::msg::PoseStamped active_goal_;
  std::vector<std::pair<double, double>> failed_goals_;
  rclcpp::Time goal_start_time_;

  // Tracks if the same nearby frontier is picked repeatedly without succeeding (3-check rule)
  geometry_msgs::msg::PoseStamped last_candidate_goal_;
  bool has_last_candidate_goal_ = false;
  int stalled_checks_ = 0;

  // Publisher to "/goal_pose" (Nav2)
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  std::string published_goal_topic_;

  // Anti-stall tracking (last pose where TIAGo actually moved>=0.10m)
  double last_progress_x_ = 0.0;
  double last_progress_y_ = 0.0;
  rclcpp::Time last_progress_time_;
};