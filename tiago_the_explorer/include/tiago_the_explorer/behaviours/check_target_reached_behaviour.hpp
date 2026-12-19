// TASK 4 Behavior 3: check if the target has been reached 

// Used AI tool for:
//  - understanding deeper the BT documentation (https://behaviortree.dev/docs/category/tutorials-basic)
//  - understanding the logic of the existing behavior (store_object_poses_behaviour.hpp)
//  - supporting code development and debugging

// Prevents the compiler from including this .h multiple times in the compilation 
#pragma once

#include <memory>
#include <string>
#include <cmath>

#include <behaviortree_ros2/bt_action_node.hpp>
#include <behaviortree_cpp/action_node.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

using namespace BT;

// Action node that check if the robot has reached the target imposed
class CheckTargetReachedBehavior : public BT::SyncActionNode
{
public:

    // Constructor method -> mandatory signature required by CreateRosNodePlugin(...)
    CheckTargetReachedBehavior(
        const std::string& name,            // label of the behavior defined (in this case "check_target_reached_behavior")
        const BT::NodeConfig& conf,         // link with the ports of the blackboard used  
        const BT::RosNodeParams& params);   // ROS2 parameters 

    // Defines the ports used: target_pose [input] and distance_threshold[fixed label]                 
    static BT::PortsList providedPorts();

    // Executes selection logic each time the node is ticked/invoked in the BT
    BT::NodeStatus tick() override;

private:
    rclcpp::Node::SharedPtr node;

    // Buffer storing TF after have received transforms
    std::unique_ptr<tf2_ros::Buffer> tf_buffer;

    // Listener to the topic in which the transforms are sent
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;

    // Computes the 2-DIM euclidean distance between two points (DEFAULT implementation)
    static double eucledian_distance_2D(const geometry_msgs::msg::Point& p1, const geometry_msgs::msg::Point& p2){
        return std::hypot(p1.x - p2.x, p1.y - p2.y);
    }

};