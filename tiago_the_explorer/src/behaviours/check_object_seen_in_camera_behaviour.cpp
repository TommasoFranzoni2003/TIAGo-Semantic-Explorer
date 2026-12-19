/* TASK 3 - FINAL PROJECT

    Header file of the behavior that checks if Tiago's camera can detect the target object

    See:
        - Python script "camera_perception_node.py" to understand how use the topic

    Used AI for:
        - Exploring a dedicated approach to resolving bugs related to exclusive access 
        - Polling to have the image stability/confirmation
        - General debugging
*/

#include "tiago_the_explorer/behaviours/check_object_seen_in_camera_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>
#include <chrono>
#include <sstream>
#include <thread>

// Constructor
CheckObjectSeenInCamera::CheckObjectSeenInCamera(const std::string& name, const NodeConfig& conf, const RosNodeParams& params): SyncActionNode(name, conf), node(params.nh)
{
    // Create an internal node to invoke a spin method() and link it to the subscriber
    internal_node= std::make_shared<rclcpp::Node>(name+ "_sub_node");

    // Creates the subscriber to the topic with OpenCV perception node
    subscriber= internal_node->create_subscription<std_msgs::msg::String>(
        "/perception/detected_objects", // topic for the objects
        10,
        /* Callback function, executed when the subscriver publishes the list of objects
            Obtain exclusive access to the shared list of detected objects and store it in the instance variable
        */
        [this](const std_msgs::msg::String::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mutex);
            latest_detected= msg->data;
            last_msg_time= internal_node->now();

            // HERE: unlock()
        }
    );
}

// Declares the blackboard ports for the behaviour tree used
PortsList CheckObjectSeenInCamera::providedPorts()
{
    /* Input ports:
        - target_object: target object that we are looking for
    */
    return { 
        InputPort<std::string>("target_object"),
    };
}

/* Check if the images is detected in the robot's camera

    Steps:
        1) Read the target object to detect from the blackboard
        2) Poll for up to 3s, waiting for visual confirmation
        3) Extract the objects to the list returned
        4) Check if the target object is in that list
*/
NodeStatus CheckObjectSeenInCamera::tick()
{

    // ---- 1) Read the target object to detect from the related port ----
    std::string target_object;
    if (!getInput("target_object", target_object) || target_object.empty()) {

        //not found in the port => ERROR!
        RCLCPP_ERROR(node->get_logger(), "[%s] Missing input port 'target_object'", name().c_str());
        return BT::NodeStatus::FAILURE;
    }

    // Free the list of latest detected object before recompute it
    {
        std::lock_guard<std::mutex> lock(mutex);
        latest_detected.clear();
    }

    // ---- 2) Poll for up to 70*100ms= 7s, waiting for visual confirmation ----
    std::string detected_copy;
    
    for(int i=0; i<70; ++i){ 

        // Force the reading of new messages received on '/perception/detected_objects'
        rclcpp::spin_some(internal_node);

        {
            // Obtain the exclusive access and read the last objects detected by the camera
            std::lock_guard<std::mutex> lock(mutex);
            detected_copy= latest_detected;

            // HERE: unlock()
        }

        // ---- 3) Extract the objects to the list returned ----

        // Split comma-separated list (e.g.: 'coke_can,beer')
        std::stringstream ss(detected_copy);
        std::string item;
        while(std::getline(ss, item, ',')){

            // ---- 4) Check if the target object is in that list ----
            if(item==target_object){
                RCLCPP_INFO(node->get_logger(),"[%s] Visual confirmation OK: camera sees '%s'", name().c_str(), target_object.c_str());
                return BT::NodeStatus::SUCCESS;
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    // HERE: Object not found => FAILURE!
    RCLCPP_WARN(node->get_logger(),"[%s] Camera did NOT detect '%s' within 3s (last seen: '%s')",name().c_str(), target_object.c_str(), latest_detected.c_str());
    return BT::NodeStatus::FAILURE;
}


// Register this class as a BehaviorTree.ROS2 plugin matching the XML tag name
CreateRosNodePlugin(CheckObjectSeenInCamera, "CheckObjectSeenInCamera");