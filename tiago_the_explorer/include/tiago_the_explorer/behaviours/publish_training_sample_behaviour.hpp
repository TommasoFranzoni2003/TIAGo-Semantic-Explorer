/*
 * Goal:
 * Declare a behavior-tree node that passively collects target/surface training
 * rows while TIAGO explores near surfaces.
 *
 * What happens:
 * 1. The behavior tree provides full Gazebo state and the objects TIAGO has encountered.
 * 2. This class reads target objects and class names from the ontology.
 * 3. It labels each exact target/surface pair using Gazebo bounding boxes.
 * 4. It uses encountered objects and Prolog facts as context, not hidden Gazebo objects.
 * 5. It publishes each target/surface pair once for the learning node.
 *
 * AI-use note:
 * AI assistance was used to help in explanation, analysis and development of the code. 
 */
#pragma once
#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>
#include <rclcpp/rclcpp.hpp>
#include "robot_swiss_knife_msgs/msg/fluent.hpp"
#include "std_msgs/msg/string.hpp"
#include "tiago_the_explorer/msg/object.hpp"
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

// This behavior creates training rows from the surfaces TIAGO has encountered.
class PublishTrainingSampleBehaviour : public BT::SyncActionNode
{
public:
    // The behavior needs a name, blackboard settings, and the shared ROS node
    PublishTrainingSampleBehaviour(
        const std::string& name,
        const BT::NodeConfig& config,
        const BT::RosNodeParams& params);

    // The behavior reads complete Gazebo state and the current nearby scene.
    static BT::PortsList providedPorts();

    // runs when the behavior tree ticks this node
    BT::NodeStatus tick() override;

private:
    // This is the ROS node used to publish the training rows
    rclcpp::Node::SharedPtr node_;

    // The publisher sends comma-separated rows for the Python learner.
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr sample_publisher_;

    // These maps hold object types and class inheritance read from the ontology.
    std::unordered_map<std::string, std::string> individual_classes_;
    std::unordered_map<std::string, std::unordered_set<std::string>> class_parents_;
    std::unordered_set<std::string> exploration_targets_;

    // This stops the same target/surface example being sent on every tree tick.
    std::unordered_set<std::string> published_sample_keys_;

    // Prolog emits each inference only once, so keep its facts for later checks.
    std::vector<robot_swiss_knife_msgs::msg::Fluent> accumulated_inferences_;
    std::unordered_set<std::string> accumulated_inference_keys_;

    // This records whether the ontology was loaded successfully at startup.
    bool ontology_loaded_{false};

    // These helpers read ontology types and check inherited class membership.
    bool loadOntology(const std::string& ontology_path);
    bool isSubclassOf(const std::string& class_name, const std::string& parent_name) const;
    static std::string extractLocalName(const char* iri);

    // This makes text safe to place inside a comma-separated row.
    static std::string escapeCsvField(const std::string& value);
};