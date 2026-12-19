/* TASK 2 - FINAL PROJECT

    Cpp file of the behavior that checks if Tiago has reached the furniture/surface where the target object is located.

    See:
        - CheckTargetReachedBehavior from Assignment 4 (reuse and adapt)

    Used AI for:
        - Clarify the difference between reaching the target object (Assignment 4) and reaching the candidate furniture/surface (Task 2)
        - Define how to connect and sequence this behavior with CheckTargetReachedBehavior and PublishSurfaceToReachBehavior
        - Generic debugging
*/

// Include the header file with the signature of the method of this behaviour
#include "tiago_the_explorer/behaviours/check_target_on_surface_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>
#include <sstream>

CheckTargetOnSurfaceBehavior::CheckTargetOnSurfaceBehavior(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf), node(params.nh){}

// Declares the blackboard ports for the behaviour tree used
PortsList CheckTargetOnSurfaceBehavior::providedPorts()
{
    /* Input ports:
        - target_object: target object that must be detect on the furniture
        - predicted_surface: target furniture on which the object should be located
        - scene_symbols: list of facts detected
       Bidirectional port:
        - checked_surfaces: list of surfaces already checked  
    */
    return { 
        BT::InputPort<std::string>("target_object"),
        BT::InputPort<std::string>("predicted_surface"),
        BT::InputPort<std::vector<robot_swiss_knife_msgs::msg::Fluent>>("scene_symbols"),
        BT::BidirectionalPort<std::string>("checked_surfaces"),
    };
}

// Check if the target is on the furniture or not
NodeStatus CheckTargetOnSurfaceBehavior::tick()
{

    /*  Steps:
            1) Read the target_object and predicted_surface to analyze
            2) Search the predicate on(target_object, predicted_surface) on the list
            3) Check if the predicate on(target_object, predicted_surface) is satisfied:
                yes => SUCCESS
                no  => add predicted_surface in checked_surfaces list
    */

    // ---- Step 1) Read the target_object and predicted_surface to analyze (+ all the other ports) ----
    
    // Define 3 empty strings and a Fluent array
    std::string target_object, predicted_surface, checked_surfaces;
    std::vector<robot_swiss_knife_msgs::msg::Fluent> facts_detected;

    // Read from the port + safety check that the values used are effectively stored into the ports used
    if (!this->getInput("target_object", target_object) || !this->getInput("predicted_surface", predicted_surface) || !this->getInput("scene_symbols", facts_detected)){
        
        // ERROR: ports empty => FAILURE
        RCLCPP_ERROR(this->node->get_logger(),"[%s] Missing or invalid input port 'target_object', 'predicted_surface' or 'scene_symbol'",this->name().c_str());
        return BT::NodeStatus::FAILURE;  
    }

    // Read the list of checked surfaces (can be empty, e.g.: first iteration)
    this->getInput("checked_surfaces", checked_surfaces);

    // Check that the furniture provided is not empty
    if(target_object.empty() || predicted_surface.empty()){
        RCLCPP_ERROR(node->get_logger(), "No surface provided");
        return BT::NodeStatus::FAILURE;
    }

    // Define the stream to read the chars of predicted_surface
    std::stringstream ss(checked_surfaces);
    std::string surface_item;

    // Iterate on each item separated by ';' of checked_surfaces
    while(std::getline(ss, surface_item, ';')){
        // Check if the furniture is in the string-list
        if (surface_item == predicted_surface) {
            RCLCPP_WARN(node->get_logger(), "[%s] Surface '%s' already checked!",this->name().c_str(), predicted_surface.c_str());
            return BT::NodeStatus::FAILURE;
        }
    }

    // ---- Step 2) Search the predicate on(target_object, predicted_surface) on the list ----

    bool is_fact_found= false; 

    // Iterate through each fact detected
    for(const auto &fact: facts_detected){
        
        // Check if the current predicate is 'on(target_object, predicted_surface)'
        if(fact.name=="on" && !fact.params.empty() && fact.params.front().value==target_object && fact.value==predicted_surface){
            is_fact_found= true; 
            break;
        }
    }

    // ---- Step 3) Check if the predicate 'on(target_object, predicted_surface)' is satisfied ----
    if(is_fact_found){
        // Target object is on the furniture => SUCCESS
        RCLCPP_INFO(node->get_logger(), "[%s] Found '%s' on '%s'! SUCCESS", this->name().c_str(), target_object.c_str(), predicted_surface.c_str());
        return BT::NodeStatus::SUCCESS;
    }else{
        // Target object is NOT on the furniture => FAILURE
        
        // Add the surface in checked_surfaces
        if(!checked_surfaces.empty())
            checked_surfaces+= ';';
        checked_surfaces+= predicted_surface;
        this->setOutput("checked_surfaces", checked_surfaces);
        
        RCLCPP_WARN(node->get_logger(), "[%s] Object '%s' is not on '%s' (added to checked_surfaces)",this->name().c_str(), target_object.c_str(), predicted_surface.c_str());
        return BT::NodeStatus::FAILURE;
    }
}

// Register this class as a BehaviorTree.ROS2 plugin matching the XML tag name
CreateRosNodePlugin(CheckTargetOnSurfaceBehavior, "CheckTargetOnSurfaceBehavior");