/* TASK 3 - FINAL PROJECT

    Header file of the behavior that checks if Tiago's camera can detect the target object

    See:
        - Python script "camera_perception_node.py" to understand how use the topic

    Used AI for:
        - Exploring a dedicated approach to resolving bugs related to exclusive access
        - General debugging
*/

#pragma once
#include <behaviortree_ros2/bt_action_node.hpp>
#include <behaviortree_cpp/action_node.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <mutex>
#include <string>

using namespace BT;

// Action node that check if the robot's camera has detected the target object
class CheckObjectSeenInCamera : public BT::SyncActionNode
{
public:

    // Constructor method -> mandatory signature required by CreateRosNodePlugin(...)
    CheckObjectSeenInCamera(
        const std::string& name,            // label of the behavior defined
        const BT::NodeConfig& conf,         // link with the ports of the blackboard used  
        const BT::RosNodeParams& params);   // ROS2 parameters 

    // Defines the ports used: target_object[I]
    static BT::PortsList providedPorts();

    // Executes selection logic each time the node is ticked/invoked in the BT
    BT::NodeStatus tick() override;

private:
    rclcpp::Node::SharedPtr node;

    // Define the subscriber to the topic on which the list of objects detected is sent 
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscriber;

    // Define a node dedicate to spin_some() for sleep the thread
    rclcpp::Node::SharedPtr internal_node;

    // Define the elements to read in exclusive and safety way the list of objects detected
    std::mutex mutex;
    std::string latest_detected;
    rclcpp::Time last_msg_time;
};