#include "tiago_the_explorer/behaviours/check_exploration_done_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <tinyxml2.h>

CheckExplorationDoneBehaviour::CheckExplorationDoneBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf), node(params.nh)
{

    // get service name from XML input port --> we pass the kb service, so the checkExplorationDoneBehavior (client) can read it
    this->getInput("kb_fluent_assertion_srv_name", this->kb_fluent_assertion_srv_name);

    RCLCPP_INFO(this->node->get_logger(), "Creating a KB fluent assertion retrieval client for server %s", this->kb_fluent_assertion_srv_name.c_str());
    this->kb_fluent_assertion_client = node->create_client<robot_swiss_knife_msgs::srv::GetFluentAssertions>(this->kb_fluent_assertion_srv_name);
    while (!this->kb_fluent_assertion_client->wait_for_service(1s))
    {
        RCLCPP_INFO(this->node->get_logger(), "Service %s not available, waiting...", this->kb_fluent_assertion_srv_name.c_str());
    }
    RCLCPP_INFO(this->node->get_logger(), "Client for service %s created", this->kb_fluent_assertion_srv_name.c_str());

    // Load the target list from the same ontology that describes the environment.
    std::string ontology_file;
    this->getInput("ontology_file", ontology_file);
    const std::string ontology_path =
        ament_index_cpp::get_package_share_directory("tiago_the_explorer") + "/" + ontology_file;
    if (!load_targets_from_ontology(ontology_path)) {
        RCLCPP_ERROR(this->node->get_logger(), "Could not load exploration targets from ontology");
    }
}

PortsList CheckExplorationDoneBehaviour::providedPorts()
{
    return { InputPort<std::string>("kb_fluent_assertion_srv_name"),
             InputPort<std::string>("ontology_file", "ontology/tiago_environment.owl") };
}

bool CheckExplorationDoneBehaviour::load_targets_from_ontology(const std::string& ontology_path)
{
    // Open the OWL/XML file so target names remain defined in one place.
    tinyxml2::XMLDocument document;
    if (document.LoadFile(ontology_path.c_str()) != tinyxml2::XML_SUCCESS) {
        RCLCPP_ERROR(this->node->get_logger(), "Could not read ontology file: %s", ontology_path.c_str());
        return false;
    }

    // Find the ontology root element before looking for class assertions.
    tinyxml2::XMLElement* root = document.FirstChildElement("Ontology");
    if (root == nullptr) {
        RCLCPP_ERROR(this->node->get_logger(), "Ontology file has no Ontology root");
        return false;
    }

    // Only individuals explicitly typed as ExplorationTarget end the exploration.
    for (tinyxml2::XMLElement* assertion = root->FirstChildElement("ClassAssertion");
         assertion != nullptr;
         assertion = assertion->NextSiblingElement("ClassAssertion")) {
        tinyxml2::XMLElement* class_element = assertion->FirstChildElement("Class");
        tinyxml2::XMLElement* individual_element = assertion->FirstChildElement("NamedIndividual");
        if (class_element == nullptr || individual_element == nullptr ||
            extract_local_name(class_element->Attribute("IRI")) != "ExplorationTarget") {
            continue;
        }

        const std::string target_name = extract_local_name(individual_element->Attribute("IRI"));
        if (!target_name.empty()) {
            objects_to_find.push_back(target_name);
        }
    }

    // An empty target list usually means the ontology was not marked up correctly.
    return !objects_to_find.empty();
}

// Reduce an OWL IRI to its short name, such as #coke_can -> coke_can.
std::string CheckExplorationDoneBehaviour::extract_local_name(const char* iri)
{
    if (iri == nullptr) {
        return "";
    }
    const std::string full_name(iri);
    const std::size_t separator = full_name.find_last_of("#/");
    return separator == std::string::npos ? full_name : full_name.substr(separator + 1);
}

NodeStatus CheckExplorationDoneBehaviour::tick()
{
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    // TODO: Implement the behaviour that checks whether an object has been found.
    //       Feel free to use the above object_found method in your implementation.
    //       Used this documentation to learn how to send request
    //       https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Cpp-Service-And-Client.html
    // DONE!! please review...
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    // Add your code here
    // Task 1: Check if all the items we need to find have been found so we can go from exploration to patrolling

    // check if the list of the "targets" is empty (preliminary safety control)
    if (this->objects_to_find.empty()){
        RCLCPP_ERROR(this->node->get_logger(), "List of object to found is empty...");
        return NodeStatus::FAILURE;
    }

    // send a request to the knowledge base to send us back every fact stored there
    auto request = std::make_shared<robot_swiss_knife_msgs::srv::GetFluentAssertions::Request>();
    auto future = this->kb_fluent_assertion_client->async_send_request(request);
    
    // waiting for the reply and ensuring it didnt fail
    if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
    {
        RCLCPP_ERROR(this->node->get_logger(), "Failed to call service %s", this->kb_fluent_assertion_srv_name.c_str());
        return NodeStatus::FAILURE;
    }

    // unpacking the received answer
    auto response = future.get();
    
    // getting all the facts in the database
    const auto& fluent_list = response->fluents;

    // initiating a counter to see how many objects we have seen to compare how many we should have seen
    unsigned int found_obj = 0;

    // loop through all "target" objects we must find
    for (const std::string& object : this->objects_to_find){ //for each object in the list of the "targets"
        
        // loop through all the predicates stored on the KB (response of the server obtained before)
        for (const auto& fluent : fluent_list){ //fluent = predicate(object1, ...)=object2

            // Check object 2 (stored in fluent.value) as well as object 1 (stored in fluent.params)
            bool match_found= (object == fluent.value);

            // Check if you have already found the object at the preliminary control (just to save some computations)
            if(!match_found){
                //  loop through all the parameters (=object) of the predicate
                for (const auto& param : fluent.params){
                    
                    // if parameter = current "target" => stop!
                    if (object == param.value){
                        match_found = true;
                        break;
                    }
                }
            }

            // if current "target" found in the current predicate => stop!
            if (match_found){
                found_obj++;
                break; 
            }
        }
    }

    // logging to test implementation
    RCLCPP_INFO(this->node->get_logger(), "Exploration check: found %u / %zu target objects", found_obj, this->objects_to_find.size());

    // return success only when all target objects are found, otherwise fail
    if (found_obj == this->objects_to_find.size()){
        return NodeStatus::SUCCESS;
    }else{
        return NodeStatus::FAILURE;
    }
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
}

CreateRosNodePlugin(CheckExplorationDoneBehaviour, "CheckExplorationDoneBehaviour");