// OPTIONAL TASK 1

// Based on publish_target_pose_behaviour.cpp

// Used AI tool for supporting code development and debugging

#include "tiago_the_explorer/behaviours/set_target_pose_behaviour.hpp"

#include <behaviortree_ros2/plugins.hpp>

// Setting up the constructor
SetTargetPoseBehavior::SetTargetPoseBehavior(
    const std::string& name,
    const BT::NodeConfig& conf,
    const BT::RosNodeParams& params)
    : BT::SyncActionNode(name, conf), node_(params.nh) 
{
    // Creates the TF buffer 
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock()); //use the Gazebo-simulation time instead OS's one
    
    // Creates the listener that subscribes to the TF topic and writes them into the buffer
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
}

// Setting up the ports
BT::PortsList SetTargetPoseBehavior::providedPorts()
{
    // Input ports: 
    //  - target_name holds the name of the target the robot should go to next from the blackboard
    // Output port: 
    //  - target_pose holds the pose of the targeted object (the position and orientation of the object)
    return {
        BT::InputPort<std::string>("target_name"),
        BT::OutputPort<geometry_msgs::msg::PoseStamped>("target_pose")
    };
}

// Publish the pose of the target object previously selected
BT::NodeStatus SetTargetPoseBehavior::tick()
{
    // Create 2 empty strings
    std::string target_name;
    
    // If the target name is missing or invalid, a warning gets logged and a FAILURE is returned.
    if (!this->getInput("target_name", target_name)) {
        RCLCPP_WARN(
            this->node_->get_logger(),
            "[%s] Missing or invalid input port 'target_name'",
            this->name().c_str());
        return BT::NodeStatus::FAILURE;  
    }

    // Creates variable t that can hold messages of type TransformStamped, which describes the pose of an objects frame compared to another.
    geometry_msgs::msg::TransformStamped t;
    
    // It looks up the position of an object and stores its position relative to "map" in t.
    try {
        t= tf_buffer_->lookupTransform("map", target_name, tf2::TimePointZero);
    }
    // If the position of the object is not in the buffer an exception is thrown. 
    // That exception is then caught and a FAILURE is returned.
    catch (const tf2::TransformException& ex) {
        RCLCPP_ERROR(node_->get_logger(), "Could not find frame %s: %s", target_name.c_str(), ex.what());
        return BT::NodeStatus::FAILURE;
    }

    // Creates a variable of type PoseStamped
    geometry_msgs::msg::PoseStamped goal;

    // Set the frame the coordinates are measured in, in this case in relation to "map"
    goal.header.frame_id = "map";

    // Sets timestamp to the current time
    goal.header.stamp = node_->get_clock()->now();

    // Copy the x and y cooridnates and the rotation of the objects frame. Z is set to 0 as drives on a flat floor
    goal.pose.position.x = t.transform.translation.x;
    goal.pose.position.y = t.transform.translation.y;
    goal.pose.position.z = 0.0;
    goal.pose.orientation = t.transform.rotation;

    // Adds the goal to the blackboard
    this->setOutput("target_pose", goal);

    // Log message
    RCLCPP_INFO(node_->get_logger(), "Target %s set on the port of the blackboard at (%.2f, %.2f)",
                target_name.c_str(), goal.pose.position.x, goal.pose.position.y);

    // The goal was published successfully
    return BT::NodeStatus::SUCCESS;
}

// Register this class as a BehaviorTree.ROS2 plugin matching the XML tag name
CreateRosNodePlugin(SetTargetPoseBehavior, "SetTargetPoseBehavior");