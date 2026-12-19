// OPTIONAL TASK 1

// Used AI tool for:
//  - understanding deeper the Tutorial 10 (Wheels & Trajectory Gen) and BT documentation
//  - supporting code development and debugging

#pragma once

// Imports needed as can be seen in Tutorial of trajectory on slide 27
#include <Eigen/Dense>
#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <cmath>
#include <memory>
#include <string>

class CustomNavigateBehavior : public BT::SyncActionNode
{
public:
  CustomNavigateBehavior(
    const std::string & name,
    const BT::NodeConfig & config,
    const BT::RosNodeParams & params);
  
  /* Getting the ports to make sure we get correct input (static method)
    Input ports:
      - target_pose: pose of the object selected as target
      - cmd_vel_topic: ROS2 topic on which the node must publish `geometry_msgs::msg::Twist` messages to control the wheels of Tiago
      - distance_threshold: threshold below which the robot is considered to have reached the target
  */
  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("target_pose"),
      BT::InputPort<std::string>("cmd_vel_topic", "/mobile_base_controller/cmd_vel_unstamped", "Velocity topic"), //mobile_base_controller= controller low-level of Tiago, cmd_vel_unstamped= velocity control channel (without header)
      BT::InputPort<double>("distance_threshold", 0.35, "Arrival tolerance in meters")
    };
  }

  BT::NodeStatus tick() override;

/* Quaternion = complex number in 3D on which: 
                  - imaginary-part (vector) = (x,y,z) = defines in 3D the coordinates through which the axis of rotation passes
                  - real-part (scalar) = w = how much the object rotates around the axes defined by the imaginary part
  We use the quaternion of the robot (=orientation) to extract rotation matrix R(2x2), used to compute:
    - distance d between Tiago and the target (Tiago position error)
    - angle theta between Tiago's orientation and the target (Tiago orientation error)
*/
private:
  Eigen::Matrix2d q2Rot2D(const geometry_msgs::msg::Quaternion & q) const;
  void publishTwist(double lin_x, double ang_z);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  geometry_msgs::msg::PoseStamped target_pose_;
  
  // threshold and gain values => TOTUNE
  double distance_threshold_ = 0.35;
  double kvx_ = 0.5;
  double kwz_ = 1.1;
};