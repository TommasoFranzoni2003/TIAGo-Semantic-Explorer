// TASK 4 Behavior 3: check if the target has been reached 

// Used AI tool for:
//  - understanding deeper the BT documentation (https://behaviortree.dev/docs/category/tutorials-basic)
//  - understanding the logic of the existing behavior (store_object_poses_behaviour.cpp)
//  - supporting code development and debugging

// Include the header file with the signature of the method of this behaviour
#include "tiago_the_explorer/behaviours/check_target_reached_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>
// DEBUG
#include <sstream>
#include "robot_swiss_knife_msgs/msg/fluent.hpp"

CheckTargetReachedBehavior::CheckTargetReachedBehavior(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf), node(params.nh)
{
    // Create a temporal cache that stores the TF tree for the node in question => providing the clock of the node, so that Gazebo-time is used instead of the OS-time
    this->tf_buffer = std::make_unique<tf2_ros::Buffer>(this->node->get_clock());
    
    // Instantiate the listener of the TF tree updates => it will store all the updates into the buffer previously initialized
    this->tf_listener = std::make_shared<tf2_ros::TransformListener>(*this->tf_buffer);

    // Overall, a single node has a listener for receiving updates from other nodes (stored in a buffer)

}

// Declares the blackboard ports for the behaviour tree used
PortsList CheckTargetReachedBehavior::providedPorts()
{
    // Input port: target_pose, distance_threshold, stop_on_arrival (task 3)
    // Output port: none
    return { 
        BT::InputPort<geometry_msgs::msg::PoseStamped>("target_pose"),
        BT::InputPort<double>("distance_threshold"),
    };
}

// Check if the target object has been reached or not
NodeStatus CheckTargetReachedBehavior::tick()
{

    /*  Steps:
            1) Get the current position of the robot
            2) Read the pose of the target object and the distance threshold to satisfy
            3) Compute the eucledian distance from the position of the robot and the target one
            4) Check if the distance computed is below the threshold imposed
    */

    // Step 1) Get the current pose of the robot (wrt "map" frame)
    geometry_msgs::msg::TransformStamped robot_trans;
    
    try {
        // Extract the current position of the robot from the TF stored in the buffer (updated from the listener)
        robot_trans= tf_buffer->lookupTransform("map", "base_link", tf2::TimePointZero);
    
    }catch (const tf2::TransformException& ex) {

        // ERROR: cannot find the element and/or the frame => FAILURE
        RCLCPP_ERROR(this->node->get_logger(),"[%s] Could not transform base_link to map: %s",this->name().c_str(),ex.what());
        return NodeStatus::FAILURE;
    }

    // "Extract" the position of the robot for the future comparison
    geometry_msgs::msg::Point robot_position;
    robot_position.x= robot_trans.transform.translation.x;
    robot_position.y= robot_trans.transform.translation.y;
    robot_position.z= robot_trans.transform.translation.z;

    // Step 2) Read the pose of the target object and the threshold from the blackboard
    geometry_msgs::msg::PoseStamped target_pose;
    double distance_threshold; 

    // Read from the port + safety check that the values used are effectively stored into the ports used
    if (!this->getInput("target_pose", target_pose) || !this->getInput("distance_threshold", distance_threshold)) {
        
        // ERROR: ports empty => FAILURE
        RCLCPP_ERROR(this->node->get_logger(),"[%s] Missing or invalid input port 'target_pose' or 'distance_threshold'",this->name().c_str());
        return BT::NodeStatus::FAILURE;  
    }

    // Step 3) Compute the eucledian distance using the utility method of the class
    double distance= CheckTargetReachedBehavior::eucledian_distance_2D(target_pose.pose.position, robot_position);

    // Step 4) Check if the distance between the robot and the target is > the threshold
    if(distance>distance_threshold){
        // distance > threshold => robot has not already reached the target
        RCLCPP_INFO_THROTTLE(
            this->node->get_logger(),
            *this->node->get_clock(),
            2000,
            "[%s] Current distance: %.3f m (threshold: %.2f m) - still moving toward target",
            this->name().c_str(),
            distance,
            distance_threshold
        );
        return BT::NodeStatus::FAILURE;
    }

    /*// DEBUG: print scene_symbols
        std::string predicted_surface;
        std::vector<robot_swiss_knife_msgs::msg::Fluent> facts_detected;
        if (this->getInput("scene_symbols", facts_detected) && this->getInput("predicted_surface", predicted_surface)) {
            std::stringstream symbols_ss;
            for (const auto &fact : facts_detected) {
                symbols_ss << fact.name << "(";
                for (size_t i = 0; i < fact.params.size(); ++i) {
                    symbols_ss << fact.params[i].value;
                    if (i + 1 < fact.params.size()) symbols_ss << ", ";
                }
                symbols_ss << ")=" << fact.value << " | ";
            }
            RCLCPP_INFO_THROTTLE(
                this->node->get_logger(),
                *this->node->get_clock(),
                2000,
                "[%s] scene_symbols (%zu): %s - predicted_surface: %s",
                this->name().c_str(),
                facts_detected.size(),
                symbols_ss.str().empty() ? "<EMPTY>" : symbols_ss.str().c_str(),
                predicted_surface.c_str()
            );
        } else {
            RCLCPP_WARN_THROTTLE(
                this->node->get_logger(),
                *this->node->get_clock(),
                2000,
                "[%s] Could not read 'scene_symbols' from blackboard",
                this->name().c_str()
            );
        }
    //STOP DEBUG */

    // HERE: Robot has reached the target => stop
    RCLCPP_INFO(this->node->get_logger(),"[%s] Current distance: %.3f m - Robot has reached the target! SUCCESS",this->name().c_str(),distance);
    return NodeStatus::SUCCESS;
}

// Register this class as a BehaviorTree.ROS2 plugin matching the XML tag name
CreateRosNodePlugin(CheckTargetReachedBehavior, "CheckTargetReachedBehavior");