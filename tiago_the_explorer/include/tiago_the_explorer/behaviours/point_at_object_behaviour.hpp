/* TASK 3 - FINAL PROJECT

    Header file of the behavior that, when Tiago finds the target object on the furniture, points to it for few seconds, before moving to the next item

    See:
        - https://moveit.picknik.ai/main/api/html/follow__joint__trajectory__controller__handle_8cpp_source.html
        - https://docs.ros.org/en/noetic/api/control_msgs/html/action/FollowJointTrajectory.html
        - https://docs.ros.org/en/noetic/api/trajectory_msgs/html/msg/JointTrajectoryPoint.html
        - https://cyberbotics.com/doc/guide/tiago-steel?version=R2023a

    Use AI for:
        - Finding Tiago's arm joint rest positions using `ros2 topic echo /joint_states --once`
        - Setting target joint rotation angles for Tiago's arm
        - Understanding how to construct messages and service requests to point accurately at the object
        - General support for refining and debugging the code
*/

#pragma once

#include <string>
#include <vector>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>
#include <rclcpp/rclcpp.hpp>
#include <memory>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <rclcpp_action/rclcpp_action.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include "tiago_the_explorer/msg/object.hpp"
#include <geometry_msgs/msg/pose_stamped.hpp>

using namespace BT;

// Action node that imposes to Tiago to point the target object found on the furniture
class PointAtObjectBehavior : public BT::SyncActionNode
{
public:

    // Constructor method -> mandatory signature required by CreateRosNodePlugin(...)
    PointAtObjectBehavior(
        const std::string& name,            // label of the behavior defined
        const BT::NodeConfig& conf,         // link with the ports of the blackboard used  
        const BT::RosNodeParams& params);   // ROS2 parameters 

    // Defines the ports used: target_object[I], latest_object[I]     
    static BT::PortsList providedPorts();

    // Executes selection logic each time the node is ticked/invoked in the BT
    BT::NodeStatus tick() override;

private:
    rclcpp::Node::SharedPtr node;

    // Pointer to the TF buffer, that stores transforms
    std::unique_ptr<tf2_ros::Buffer> tf_buffer;
    
    // Pointer to the TF listener, that subscribes to the TF topic and writes the transforms in to the buffer
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;

    // Pointer to comunicate to the server that allows to control Tiago's arm
    rclcpp_action::Client<control_msgs::action::FollowJointTrajectory>::SharedPtr arm_Tiago_client;

    // Publisher to stop NAV2 patrolling before moving the arm
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr stop_nav_publisher;

    // Utility function to compute the points of the Tiago's joints to reach in the pointing process
    trajectory_msgs::msg::JointTrajectoryPoint createTrajectoryPoint(const std::vector<double> &positions, int time_from_start_sec) const;
};