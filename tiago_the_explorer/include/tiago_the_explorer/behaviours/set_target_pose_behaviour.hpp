// OPTIONAL TASK 1

// Based on publish_target_pose_behaviour.cpp

// Used AI tool for supporting code development and debugging

#pragma once

#include <memory>
#include <string>
#include <behaviortree_ros2/ros_node_params.hpp>
#include <behaviortree_cpp/action_node.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

// Action node that finds the pose of the next object to patrol to
class SetTargetPoseBehavior : public BT::SyncActionNode
{
public:
    SetTargetPoseBehavior(
        const std::string& name,
        const BT::NodeConfig& conf,
        const BT::RosNodeParams& params);

    // Defines target_name and target_pose ports
    static BT::PortsList providedPorts();

    // Looks up the target's pose and stores it on the blackboard
    BT::NodeStatus tick() override;

private:
    rclcpp::Node::SharedPtr node_;

    // Pointer to the TF buffer, that stores transforms
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    
    // Pointer to the TF listener, that subscribes to the TF topic and writes the transforms in to the buffer
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};