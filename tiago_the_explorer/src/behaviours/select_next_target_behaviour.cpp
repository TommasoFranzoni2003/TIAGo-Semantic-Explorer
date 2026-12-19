// TASK 4 Behavior 1: select the next object as target

// Used AI tool for:
//  - understanding deeper the BT documentation (https://behaviortree.dev/docs/category/tutorials-basic)
//  - understanding the logic of the existing behavior (store_object_poses_behaviour.cpp)
//  - supporting code development and debugging

// Include the header file with the signature of the method of this behaviour
#include "tiago_the_explorer/behaviours/select_next_target_behaviour.hpp"

#include <sstream>
#include <behaviortree_ros2/plugins.hpp>

// Setting up the constructor
SelectNextTargetBehavior::SelectNextTargetBehavior(
    const std::string& name,
    const BT::NodeConfig& conf,
    const BT::RosNodeParams& params)
: BT::SyncActionNode(name, conf), node_(params.nh) // Initialize and link the current action node into the BT
{ // Empty constructor => don't need to initialize anything...
}


// Setting up the ports
BT::PortsList SelectNextTargetBehavior::providedPorts()
{
    // Input port: semicolon-separated list of object names (e.g., "bowl;coke_can")
    // Output port: chosen target object name written to the blackboard
    return {
        BT::InputPort<std::string>("objects_to_patrol"),
        BT::OutputPort<std::string>("target_name")
    };
}

// function to actually split up the list of potential targetts
std::vector<std::string> SelectNextTargetBehavior::parseObjectList(const std::string& raw_list)
{
    std::vector<std::string> objects;
    std::stringstream ss(raw_list);
    std::string item;

    // split string at ';' 
    while (std::getline(ss, item, ';')) {
        const auto start = item.find_first_not_of(" \t\r\n");
        if (start == std::string::npos) {
            continue;
        }
        const auto end = item.find_last_not_of(" \t\r\n");
        objects.push_back(item.substr(start, end - start + 1));
    }

    return objects;
}

BT::NodeStatus SelectNextTargetBehavior::tick()
{
    // 1. read the object list from the 'objects_to_patrol' input port
    // if the reasing doesn+t work --> Failure
    std::string raw_objects;
    if (!this->getInput("objects_to_patrol", raw_objects)) {
        RCLCPP_WARN(
            this->node_->get_logger(),
            "[%s] Missing or invalid input port 'objects_to_patrol'",
            this->name().c_str());
        return BT::NodeStatus::FAILURE;
    }

    // 2. parse into individual object names
    // if the list is empty -->  Failure
    const std::vector<std::string> objects = parseObjectList(raw_objects);
    if (objects.empty()) {
        RCLCPP_WARN(
            this->node_->get_logger(),
            "[%s] 'objects_to_patrol' is empty",
            this->name().c_str());
        return BT::NodeStatus::FAILURE;
    }

    // 3. pick the next object in cycle order and advance the counter
    // Compute a valid index for the current iteration; this handles cases where the object list changes length over time
    const size_t idx = current_index_ % objects.size(); // index of the current object % N of objects => sure to be in the interval 0 - (N-1)
    const std::string selected_target = objects[idx]; //select idx-th object in the list
    current_index_ = (idx + 1) % objects.size(); //update the "global" counter for the current iteration

    // 4. write the selected object name to the blackboard via 'target_name'
    // setOutput writes to the blackboard
    if (!this->setOutput("target_name", selected_target)) {
        RCLCPP_WARN(
            this->node_->get_logger(),
            "[%s] Failed to set output port 'target_name'",
            this->name().c_str());
        return BT::NodeStatus::FAILURE;
    }

    RCLCPP_INFO(
        this->node_->get_logger(),
        "[%s] Selected next patrol target: '%s'",
        this->name().c_str(),
        selected_target.c_str());

    return BT::NodeStatus::SUCCESS;
}

// Register this class as a BehaviorTree.ROS2 plugin matching the XML tag name
CreateRosNodePlugin(SelectNextTargetBehavior, "SelectNextTargetBehavior");