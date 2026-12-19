/*  TASK 2 - FINAL PROJECT

    Header file of the behavior that queries '/predict_placement_surface' server
    => select the most probable unchecked furniture where the target object is located
*/
#pragma once

#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "robot_swiss_knife_msgs/msg/fluent.hpp"
#include "tiago_the_explorer/msg/object.hpp"
#include "tiago_the_explorer/srv/predict_placement_surface.hpp"

// Service client node that sends discovered candidate surfaces (+their features) to the learning node (server)
class PredictSurfaceBehavior : public BT::SyncActionNode
{
public:
    using PredictSrv = tiago_the_explorer::srv::PredictPlacementSurface;

    // Constructor
    PredictSurfaceBehavior(
        const std::string& name,
        const BT::NodeConfig& conf,
        const BT::RosNodeParams& params);

    // Ports: service_name[I], target_object[I], latest_objects[I], scene_symbols[I], inferred_symbols[I], checked_surfaces[I], predicted_surface[O]
    static BT::PortsList providedPorts();

    // Build the request, call '/predict_placement_surface' synchronously on a private node, and write predicted_surface
    BT::NodeStatus tick() override;

private:
    // Build the PredictPlacementSurface request from blackboard inputs and TF
    bool buildRequest(PredictSrv::Request::SharedPtr& request);

    // Load class hierarchy and individual classes from '.owl' file
    bool loadOntology(const std::string& ontology_path);

    // Check direct or inherited ontology class membership => return true <=> class_name is child of parent_name
    bool isSubclassOf(const std::string& class_name, const std::string& parent_name) const;

    // Extract local names from '.owl' file
    static std::string extractLocalName(const char* iri);

    // Extract each checked surface, by splitting the string-list checked_surfaces (separator = ';')
    static std::vector<std::string> parseCheckedSurfaces(const std::string& checked_surfaces);

    // Main BT ROS node (used for logging and clock)
    rclcpp::Node::SharedPtr ros_node_;

    // Dedicated private ROS node + client so spin_until_future_complete never deadlocks bt_action_server
    rclcpp::Node::SharedPtr service_node_;
    rclcpp::Client<PredictSrv>::SharedPtr client_;
    std::string current_service_name_;

    // TF listener (+ related buffer) used to filter only candidate surfaces discovered and reachable in '/map' frame
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Cached ontology metadata loaded once in the constructor
    bool ontology_loaded_{false};
    std::unordered_map<std::string, std::unordered_set<std::string>> class_parents_;
    std::unordered_map<std::string, std::string> individual_classes_;
};