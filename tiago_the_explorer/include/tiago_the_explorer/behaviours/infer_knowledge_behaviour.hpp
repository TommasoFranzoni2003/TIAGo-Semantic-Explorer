/* FINAL PROJECT - TASK 1.3
    Header file of the behavior to infer the predicates discovered during the exploration by Tiago

    See: 
        - https://www.swi-prolog.org/pldoc/man?section=embedded
        - https://www.swi-prolog.org/pldoc/man?section=sigembedded
        - https://www.swi-prolog.org/pldoc/man?section=calling-prolog-from-c
        - https://www.swi-prolog.org/pldoc/man?section=cpp2-plfunctor
        - https://leethomason.github.io/tinyxml2/

    Used AI for: 
        - support about where located the new behavior for infering the knowledgment discovered during the exploration
        - support about understanding the documentation to link Prolog and C++, and to understand/use TinyXML-2
        - support for coding and debugging
*/
#pragma once

#include <mutex>
#include <string>
#include <unordered_set>
#include <vector>
#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>
#include "robot_swiss_knife_msgs/msg/fluent.hpp"
#include "robot_swiss_knife_msgs/msg/knowledge_item.hpp"

class InferKnowledgeBehaviour : public BT::SyncActionNode
{
public:
  InferKnowledgeBehaviour(
    const std::string & name,
    const BT::NodeConfig & config,
    const BT::RosNodeParams & params);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;

private:
  
    // Shared ROS2 node used to create subscriptions etc. 
    rclcpp::Node::SharedPtr node_;
    
    // Name of the files '.pl' and '.owl' used for the predicates and the ontology
    std::string pl_file_name;
    std::string owl_file_name;

    // Mutex for the exclusive access to the Prolog resources
    static std::mutex prolog_mutex;

    // Flag that identifies if the Prolog Environment is effectively initialized
    static bool is_prolog_initialized;

    // Cache to avoid re-inserting the same discovered facts into Prolog at every tick
    static std::unordered_set<std::string> caching_discovered_facts;

    // Cache to avoid re-sending to the KB (MongoDB) inferences already deduced in previous ticks
    static std::unordered_set<std::string> caching_emitted_inferences;

    // ----- Utility functions -----

    // Function to extract the local name from the xml file and convert it into the correct format for Prolog
    static std::string extractLocalName(const char *iri);

    // Function to insert a fact with two parameters ("Binary") to Prolog
    static bool InsertBinaryFact(const std::string &base_rule_name, const std::string &arg1, const std::string &arg2);

    // Function to extract from '.owl' the XML blocks required for the Prolog rules and insert them into memory
    bool loadOntologyFromOwl(const std::string &owl_path);

    // Function to query a Prolog's predicate that return all the solutions found
    static std::vector<std::vector<std::string>> queryPredicate(const std::string &predicate_name, int arity);
};