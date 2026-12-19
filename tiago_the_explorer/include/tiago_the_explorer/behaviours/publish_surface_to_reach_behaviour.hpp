/*  TASK 2 - FINAL PROJECT
    Header of the behaviour that compute the pose of the target to reach and send it to NAV2

    See:
        - behaviour PublishTargetPoseBehavior done in Assignment 4 (re-use and re-adapt it)
        - https://www.behaviortree.dev/docs/tutorial-basics/tutorial_02_basic_ports/ for bidirectional ports

    Use AI for:
        - support about understanding the difference about this case and the case in assignment 4 for reaching the target
        - support for re-adapt the exsting code and debugging
*/

// Prevents the compiler from including this .h multiple times in the compilation 
#pragma once

#include <memory>
#include <string>

#include <behaviortree_ros2/ros_node_params.hpp>
#include <behaviortree_cpp/action_node.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

class PublishSurfaceToReachBehavior : public BT::SyncActionNode
{
public:
    PublishSurfaceToReachBehavior(
        const std::string& name,
        const BT::NodeConfig& conf,
        const BT::RosNodeParams& params);

    // Defines topic_name(I), predicted_surface(I), checked_surfaces(I/O) and target_surface_pose(O) ports
    static BT::PortsList providedPorts();

    // Looks up the target's pose, publishes it as a goal and stores it on the blackboard every time the node is ticked in the behavior tree
    BT::NodeStatus tick() override;

private:
    rclcpp::Node::SharedPtr node_;

    // Pointer to the TF buffer, that stores transforms computed
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    
    // Pointer to the TF listener, that subscribes to the TF topic and writes the transforms in to the buffer
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Pointer to publisher that sends PoseStamped messages 
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
};