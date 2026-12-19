/* TASK 2 - FINAL PROJECT

    Header file of the behavior that checks if Tiago has reached the furniture/surface where the target object is located.

    See:
        - CheckTargetReachedBehavior from Assignment 4 (reuse and adapt)

    Used AI for:
        - Clarify the difference between reaching the target object (Assignment 4) and reaching the candidate furniture/surface (Task 2)
        - Define how to connect and sequence this behavior with CheckTargetReachedBehavior and PublishSurfaceToReachBehavior
        - Generic debugging
*/

#pragma once

#include <string>
#include <vector>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>
#include <rclcpp/rclcpp.hpp>
#include "robot_swiss_knife_msgs/msg/fluent.hpp"

using namespace BT;

// Action node that check if the robot has reached the furniture imposed
class CheckTargetOnSurfaceBehavior : public BT::SyncActionNode
{
public:

    // Constructor method -> mandatory signature required by CreateRosNodePlugin(...)
    CheckTargetOnSurfaceBehavior(
        const std::string& name,            // label of the behavior defined
        const BT::NodeConfig& conf,         // link with the ports of the blackboard used  
        const BT::RosNodeParams& params);   // ROS2 parameters 

    // Defines the ports used: target_object[I], predicted_surface[I], scene_symbol[I] and checked_surfaces[I/O]       
    static BT::PortsList providedPorts();

    // Executes selection logic each time the node is ticked/invoked in the BT
    BT::NodeStatus tick() override;

private:
    rclcpp::Node::SharedPtr node;

};