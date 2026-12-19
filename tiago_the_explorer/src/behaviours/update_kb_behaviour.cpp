/* UPDATE KB DONE IN ASSIGNMENT 3

    ############################################################################################################################
    # RE-USED AND MODIFIED IN TASK 1 - FINAL PROJECT
    # Defines the BT node that sends runtime Fluents (spatial predicates discovered for Gazebo object instances) to the KB server for storage in MongoDB
    #
    # Logical steps:
    #   1) Tiago explores the environment
    #   2) Tiago detects nearby object instances and executes CalculateSymbolValuesBehaviour (via SymbolLibrary), which computes their spatial relations (on, leftOf, rightOf) as Fluents
    #   3) Tiago executes UpdateKBBehaviour, which sends the Fluents to the KB server
    #   4) The KB server receives the UpdateKB request and stores the discovered Fluents in MongoDB
    #   5) TASK 1 - The Prolog inference node reads these runtime facts from the KB and infers new knowledge using tiago_environment.owl.
    #
    ############################################################################################################################
*/

#include "tiago_the_explorer/behaviours/update_kb_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

UpdateKBBehaviour::UpdateKBBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf), node(params.nh)
{
    // Read the name of the service server to which the update request has to be sent
    this->getInput("kb_update_srv_name", this->kb_update_srv_name);

    RCLCPP_INFO(this->node->get_logger(), "Creating a KB update client for server %s", this->kb_update_srv_name.c_str());
    
    // Create the client for the service that uses the format UpdateKB
    this->kb_update_client = node->create_client<robot_swiss_knife_msgs::srv::UpdateKB>(this->kb_update_srv_name);
    while (!this->kb_update_client->wait_for_service(1s)) //waiting that the server becomes available
    {
        RCLCPP_INFO(this->node->get_logger(), "Service %s not available, waiting...", this->kb_update_srv_name.c_str());
    }
    RCLCPP_INFO(this->node->get_logger(), "Client for service %s created", this->kb_update_srv_name.c_str());
}

PortsList UpdateKBBehaviour::providedPorts()
{
    return { InputPort<std::string>("kb_update_srv_name"),
             InputPort<std::vector<robot_swiss_knife_msgs::msg::Fluent>>("scene_symbols") };
}

NodeStatus UpdateKBBehaviour::tick()
{
    std::vector<robot_swiss_knife_msgs::msg::Fluent> scene_symbols;
    this->getInput("scene_symbols", scene_symbols);

    ////////////////////////////////////////////////////////////////////////////////////////////
    // TODO: Call the service that updates the knowledge base with the contents in scene_symbols
    // The client created before has to be used: this->kb_update_client 
    // Take all the predicates provided as input and send it to the server in UpdateKB format
    // See:
    // - Files robot_swiss_knife_msgs/msg/Fluent.msg and robot_swiss_knife_msgs/srv/UpdateKB.srv
    // - https://github.com/alex-mitrevski/robot-swiss-army-knife/blob/main/knowledge/kb_interface/test/kb_ros_interaction_test.py (getFluent function at line 43)
    // - https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Cpp-Service-And-Client.html 
    // AI assistance used for wait_for(...) method and std::future_status 
    // DONE!!!
    ////////////////////////////////////////////////////////////////////////////////////////////

    // Add your code here

    // Check if the vector is empty => failure
    if(scene_symbols.size() == 0){
        RCLCPP_INFO(this->node->get_logger(), "No update provided!");
        return NodeStatus::FAILURE;
    }

    // Create the service request message
    // UpdateKB format: (operation = 0 = INSERT, list of fluents = predicates, success of the operation = true)
    // NB: use the smart-pointer to share the request messages
    auto request= std::make_shared<robot_swiss_knife_msgs::srv::UpdateKB_Request>();
    request->operation= 0;
    request->fluents= scene_symbols;

    // Send the request by using the client already instantiated and save the result
    auto result= this->kb_update_client->async_send_request(request);

    // Wait for the result to check for failures (timeout=5s -> just a safety "large" threshold)
    // don't call spin_until_future_complete -> main in tree_executor.cpp already invoke a spin() => just wait and check
    if(result.wait_for(5s) != std::future_status::ready){
        RCLCPP_INFO(this->node->get_logger(), "Service %s does not reply after the request", this->kb_update_srv_name.c_str());
        return NodeStatus::FAILURE;
    }

    // Check the response of the service node
    if(!result.get()->success){
        RCLCPP_INFO(this->node->get_logger(), "Fail to update the KB!");
        return NodeStatus::FAILURE;
    }

    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    return NodeStatus::SUCCESS;
}

CreateRosNodePlugin(UpdateKBBehaviour, "UpdateKBBehaviour");