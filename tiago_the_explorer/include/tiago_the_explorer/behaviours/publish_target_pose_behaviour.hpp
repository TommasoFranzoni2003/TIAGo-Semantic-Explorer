// TASK 4 Behavior 2: publish on the topic the pose of the target object, selected previously

// This code was developed using the turtorials found on: https://behaviortree.dev/docs/tutorial-basics/tutorial_02_basic_ports
// Some parts were copied from the previously created behaviour select_next_target_behaviour.hpp
// Additionally some help from Claude AI was used to help with some of the c++ syntax

// Prevents the compiler from including this .h multiple times in the compilation 
#pragma once

#include <memory>
#include <string>

#include <behaviortree_ros2/bt_action_node.hpp>
#include <behaviortree_cpp/action_node.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

// Action node that finds the pose of the next object to patrol to
class PublishTargetPoseBehavior : public BT::SyncActionNode
{
public:
    PublishTargetPoseBehavior(
        const std::string& name,
        const BT::NodeConfig& conf,
        const BT::RosNodeParams& params);

    // Defines target_name, topic_name and target_pose ports
    static BT::PortsList providedPorts();

    // Looks up the target's pose, publishes it as a goal and stores it on the blackboard every time the node is ticked in the behavior tree
    BT::NodeStatus tick() override;

private:
    rclcpp::Node::SharedPtr node_;

    // Pointer to the TF buffer, that stores transforms
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    
    // Pointer to the TF listener, that subscribes to the TF topic and writes the transforms in to the buffer
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Pointer to publisher that sends PoseStamped messages 
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
};