// TASK 4 Behavior 1: select the next object as target

// Used AI tool for:
//  - understanding deeper the BT documentation (https://behaviortree.dev/docs/category/tutorials-basic)
//  - understanding the logic of the existing behavior (store_object_poses_behaviour.hpp)
//  - supporting code development and debugging

// Prevents the compiler from including this .h multiple times in the compilation 
#pragma once

#include <string>
#include <vector>

#include <behaviortree_ros2/bt_action_node.hpp>
#include <behaviortree_cpp/action_node.h>
#include <rclcpp/rclcpp.hpp>

// Action node that selects the next object name (target) to patrol to 
class SelectNextTargetBehavior : public BT::SyncActionNode
{
public:

    // Constructor method -> mandatory signature required by CreateRosNodePlugin(...)
    SelectNextTargetBehavior(
        const std::string& name,            // label of the behavior defined (in this case "select_next_target_behavior")
        const BT::NodeConfig& conf,         // link with the ports of the blackboard used  
        const BT::RosNodeParams& params);   // ROS2 parameters 

    // Defines objects_to_patrol and target_name ports
    static BT::PortsList providedPorts();

    // Executes selection logic each time the node is ticked/invoked in the BT
    BT::NodeStatus tick() override;

private:
    // this basicallz means that everything done here is actually connected to the behavior tree ros2 node
    rclcpp::Node::SharedPtr node_;

    // used to go through the objects in like loop
    size_t current_index_{0};

    // used to split "bowl;coke_can" into a list of object names
    static std::vector<std::string> parseObjectList(const std::string& raw_list);
};