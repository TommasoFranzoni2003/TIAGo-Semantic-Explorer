// OPTIONAL TASK 1

// Used AI tool for:
//  - understanding deeper the Tutorial 10 (Wheels & Trajectory Gen) and BT documentation
//  - supporting code development and debugging

#include "tiago_the_explorer/behaviours/custom_navigate_behaviour.hpp"
#include <algorithm>
#include <cmath>
#include <string>
#include <chrono>
#include <thread>
#include <behaviortree_ros2/plugins.hpp>
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"

// Constructor method
CustomNavigateBehavior::CustomNavigateBehavior(
  const std::string & name,
  const BT::NodeConfig & config,
  const BT::RosNodeParams & params)
: BT::SyncActionNode(name, config), node_(params.nh)
{
  // Set up tf2 listener once so onRunning() can look up TIAGo's live pose
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
}

/* Control Loop => adjust Tiago's velocity to reach the target
  After getting all the necessary information from the blackboard, steps:
    1) Read the current pose of the robot (wrt "map" frame)
    2) Compute the pose error (wrt "map" frame)
    3) Transform the pose error from the "map" frame into Tiago's frame
    4) Compute the position and angular errors
    5) Compute the adjusted Tiago's velocity to reach the target
*/
BT::NodeStatus CustomNavigateBehavior::tick()
{
  // Exit cleanly from RetryUntilSuccessful on Ctrl+C
  if (!rclcpp::ok()) {
    publishTwist(0.0, 0.0);
    return BT::NodeStatus::SUCCESS;
  }

  // Get the target pose from the blackboard (+ safety check)
  if (!getInput("target_pose", target_pose_)) {
    RCLCPP_ERROR(node_->get_logger(), "Missing target_pose input port");
    return BT::NodeStatus::FAILURE;
  }

  // Get the topic on which to publish the speed command to "be issued" to Tiago
  // Make sure a valid "cmd_vel" topic is provided before creating publisher
  std::string cmd_vel_topic;
  if (!getInput("cmd_vel_topic", cmd_vel_topic) || cmd_vel_topic.empty()) {
    RCLCPP_ERROR(node_->get_logger(), "Missing or empty cmd_vel_topic input port");
    return BT::NodeStatus::FAILURE;
  }

  // Create the publisher for cmd_vel topic (if not already created)
  if (!cmd_vel_pub_)
    cmd_vel_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, 10);

  // Get the distance threshold 
  if (!getInput("distance_threshold", distance_threshold_))
    distance_threshold_ = 0.35; //= default values if not given in the blackboard

  // --- Step 1) Get Tiago current pose in "map" frame ---
  geometry_msgs::msg::TransformStamped tf_map_tiago;
  try {
    tf_map_tiago = tf_buffer_->lookupTransform("map", "base_footprint", tf2::TimePointZero);
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,"TF lookup failed: %s", ex.what());
    publishTwist(0.0, 0.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    return BT::NodeStatus::FAILURE;
  }

  // --- Step 2) Compute the pose error ---

  // Compute the pose of Tiago wrt w frame (="map")
  Eigen::Vector2d tiago_w(tf_map_tiago.transform.translation.x, tf_map_tiago.transform.translation.y);
  
  // Compute the pose of the target wrt w frame (="map")
  Eigen::Vector2d target_w(target_pose_.pose.position.x, target_pose_.pose.position.y);

  // Error (delta)= difference between target's pose and Tiago's pose
  Eigen::Vector2d delta_pose_w = target_w - tiago_w;

  // Compute the distance between the target and tiago (=norm of delta)
  const double distance = delta_pose_w.norm();

  // Check if the distance is already less than the established proximity threshold
  if (distance <= distance_threshold_) { 
    publishTwist(0.0, 0.0);

    // Reach it! => EXIT
    return BT::NodeStatus::SUCCESS;
  }

  // --- Step 3) Transform the pose error from the "map" frame into Tiago's frame using the 2D rotation matrix from the quaternion ---

  // Extract the 2x2 rotation matrix from Tiago's quaternion and invert it
  Eigen::Matrix2d Rtiago_w = q2Rot2D(tf_map_tiago.transform.rotation);
  Eigen::Matrix2d Rw_tiago = Rtiago_w.inverse();

  // Compute the pose error in Tiago's frame
  Eigen::Vector2d delta_pose_tiago = Rw_tiago * delta_pose_w;

  // --- Step 4) Compute the position and angular errors ---
  double position_error = (distance <= distance_threshold_) ? 0.0 : distance;
  double theta = std::atan2(delta_pose_tiago(1), delta_pose_tiago(0));

  // --- Step 5) Compute the adjusted Tiago's velocity to reach the target ---
  double lin_x = std::clamp(kvx_ * position_error * std::max(0.0, std::cos(theta)), 0.0, 0.6); //it rotates almost in place until it’s pointed at the target => it accelerates in a straight line
  double ang_z = std::clamp(kwz_ * theta, -1.2, 1.2);

  publishTwist(lin_x, ang_z);

  // Pace the RetryUntilSuccessful loop at about 20 Hz
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  return BT::NodeStatus::FAILURE;
}


// Go from the quaternion to the 2x2 rotation matrix to transform the movement instructions from "map" to Tiago's frame
Eigen::Matrix2d CustomNavigateBehavior::q2Rot2D(const geometry_msgs::msg::Quaternion & q) const
{
  // Get the quaternion
  tf2::Quaternion tf_q(q.x, q.y, q.z, q.w);

  // Compute euler angles from the quaternion  
  double roll = 0.0, pitch = 0.0, yaw = 0.0;
  tf2::Matrix3x3(tf_q).getRPY(roll, pitch, yaw);

  // Define the rotation matrix (2D) by using the euler angles
  Eigen::Matrix2d rot;
  rot << std::cos(yaw), -std::sin(yaw),
         std::sin(yaw),  std::cos(yaw);
  return rot;
}

// Publish the control law for Tiago to reach the target
void CustomNavigateBehavior::publishTwist(double lin_x, double ang_z)
{

  // Safety check
  if (!cmd_vel_pub_) return;
  
  // Publish velocity command
  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = lin_x;
  cmd.angular.z = ang_z;
  cmd_vel_pub_->publish(cmd);
}

// Registration of the plugin 
CreateRosNodePlugin(CustomNavigateBehavior, "CustomNavigateBehavior");