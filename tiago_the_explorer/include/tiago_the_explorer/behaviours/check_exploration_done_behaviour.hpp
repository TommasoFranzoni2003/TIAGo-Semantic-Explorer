#ifndef DONE_EXPLORATION_CHECKER_BEHAVIOUR_HPP
#define DONE_EXPLORATION_CHECKER_BEHAVIOUR_HPP

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>
#include <string>
#include <vector>

#include "robot_swiss_knife_msgs/srv/get_fluent_assertions.hpp"
#include "robot_swiss_knife_msgs/msg/fluent.hpp"

using namespace std::placeholders;
using namespace std::chrono_literals;
using namespace BT;

/**
 * A behaviour for interacting with a service of type robot_swiss_knife_msgs::srv::GetFluentAssertions.
 */
class CheckExplorationDoneBehaviour : public SyncActionNode
{
public:
    CheckExplorationDoneBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * kb_fluent_assertion_srv_name (std::string)
    *     * ontology_file (std::string, relative to this package's share directory)
     */
    static PortsList providedPorts();

    NodeStatus tick() override;
private:
    bool load_targets_from_ontology(const std::string& ontology_path);
    static std::string extract_local_name(const char* iri);

    rclcpp::Node::SharedPtr node;
    rclcpp::Client<robot_swiss_knife_msgs::srv::GetFluentAssertions>::SharedPtr kb_fluent_assertion_client;

    std::string kb_fluent_assertion_srv_name;
    std::vector<std::string> objects_to_find;
};

#endif