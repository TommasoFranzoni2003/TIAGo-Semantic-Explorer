/*  TASK 2 - FINAL PROJECT

    Implementation of the behavior that queries '/predict_placement_surface' server
    => select the most probable unchecked furniture where the target object is located

    See:
        - https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Cpp-Service-And-Client.html

    Used AI for:
        - Understanding how to structure the client interface according to the server structure (learning_node.py)
        - Aligning Blackboard ports and helper members with PredictPlacementSurface.srv
        - General debugging and handling errors
*/
#include "tiago_the_explorer/behaviours/predict_surface_behaviour.hpp"
#include "tiago_the_explorer/symbol_library.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_ros2/plugins.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>
#include <tinyxml2.h>

/* Constructor

*/
PredictSurfaceBehavior::PredictSurfaceBehavior(
    const std::string& name,
    const BT::NodeConfig& conf,
    const BT::RosNodeParams& params)
    : BT::SyncActionNode(name, conf), ros_node_(params.nh)
{
    // Initialize TF listener(+ its buffer) to verify discovered/reachable frames in '/map'
    tf_buffer_= std::make_unique<tf2_ros::Buffer>(ros_node_->get_clock());
    tf_listener_= std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Create the "bridge" with the service node to invoke (private node to avoid deadlock with bt_action_server)
    service_node_= std::make_shared<rclcpp::Node>("predict_surface_client_node");
    if (this->getInput("service_name", current_service_name_) && !current_service_name_.empty()) {
        client_= service_node_->create_client<PredictSrv>(current_service_name_);
    }

    // Load the ontology hierarchy and individual classes once (starting process)
    const std::string ontology_path= ament_index_cpp::get_package_share_directory("tiago_the_explorer") + "/ontology/tiago_environment.owl";
    ontology_loaded_= loadOntology(ontology_path);
}


/* Ports
    Input:
- service_name      -> name of the ROS 2 service to invoke ('/predict_placement_surface')
- target_object     -> object that must be reached 
- latest_object     -> list of all the objects in Gazebo's room 
- scene_symbol      -> list of base facts detected
- inferred_symbols  -> list of facts defined in '.pl' file detected
- checked_surfaces  -> list of furnitures/surfaces already checked
    Output:
- predicted_surface -> furniture/surface selected by the model (=result of the service invoked) to reach to (maybe) find the target object
*/
BT::PortsList PredictSurfaceBehavior::providedPorts()
{
    return {
        BT::InputPort<std::string>("service_name", "/predict_placement_surface", "Service name"),
        BT::InputPort<std::string>("target_object"),
        BT::InputPort<std::vector<tiago_the_explorer::msg::Object>>("latest_objects"),
        BT::InputPort<std::vector<robot_swiss_knife_msgs::msg::Fluent>>("scene_symbols"),
        BT::InputPort<std::vector<robot_swiss_knife_msgs::msg::Fluent>>("inferred_symbols"),
        BT::InputPort<std::string>("checked_surfaces"),
        BT::OutputPort<std::string>("predicted_surface")
    };
}


/* Execute the service call on the private client node and write the selected surface to the blackboard
    Steps:
        1) Verify service client and check that learning_node.py is available
        2) Build the request using Blackboard ports, ontology and TF
        3) Send the request and wait for the response on service_node_
        4) Validate the response and write predicted_surface
*/
BT::NodeStatus PredictSurfaceBehavior::tick()
{
    std::string service_name;
    if (!this->getInput("service_name", service_name) || service_name.empty()) {
        service_name = "/predict_placement_surface";
    }

    // Create (or recreate) the client if not initialized yet
    if (!client_ || current_service_name_ != service_name) {
        current_service_name_ = service_name;
        client_ = service_node_->create_client<PredictSrv>(current_service_name_);
    }

    // Check that the learning node service is available
    if (!client_->wait_for_service(std::chrono::seconds(2))) {
        RCLCPP_ERROR(ros_node_->get_logger(), "[PredictSurfaceBehaviour] Service '%s' unavailable. Is learning_node.py running?", current_service_name_.c_str());
        return BT::NodeStatus::FAILURE;
    }

    // Build the request with all candidate surfaces and features
    auto request = std::make_shared<PredictSrv::Request>();
    if (!buildRequest(request)) {
        return BT::NodeStatus::FAILURE;
    }

    // Send request and spin only the private service_node_ until the response arrives
    auto future = client_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(service_node_, future, std::chrono::seconds(5)) !=
        rclcpp::FutureReturnCode::SUCCESS) {
        // Return FAILURE + print a log message on the console (just for debugging)
        RCLCPP_ERROR(ros_node_->get_logger(), "[PredictSurfaceBehaviour] Service call failed or timed out. Is learning_node.py running?");
        return BT::NodeStatus::FAILURE;
    }

    const auto response = future.get();

    // Check that the response is not empty or wrong 
    if(!response || !response->success || response->predicted_surface.empty()) {
        RCLCPP_WARN(ros_node_->get_logger(),"[PredictSurfaceBehaviour] Prediction failed: %s",response ? response->message.c_str() : "null response");
        return BT::NodeStatus::FAILURE;
    }

    // Set the port on which indicate the furniture/surface selected as target
    setOutput("predicted_surface", response->predicted_surface);
    
    RCLCPP_INFO(ros_node_->get_logger(),"[PredictSurfaceBehaviour] Predicted surface '%s' (p=%.3f): %s",response->predicted_surface.c_str(),response->predicted_probability,response->message.c_str());
    return BT::NodeStatus::SUCCESS;
}


/* Build the request to the learning node for getting the next surface to reach
    Steps:
        1) Read blackboard ports and run preliminary checks (ontology + target class)
        2) Prepare base request fields and clear candidate feature arrays
        3) Collect discovered+reachable+unchecked candidate surfaces with aligned features
        4) Check that at least one candidate surface is ready to be sent
*/
bool PredictSurfaceBehavior::buildRequest(PredictSrv::Request::SharedPtr& request)
{
    // ---- Step 1) Read Blackboard ports & preliminary checks ----
    std::string target_object;
    std::string checked_surfaces_str;
    std::vector<tiago_the_explorer::msg::Object> latest_objects;
    std::vector<robot_swiss_knife_msgs::msg::Fluent> scene_symbols;
    std::vector<robot_swiss_knife_msgs::msg::Fluent> inferred_symbols;

    // Read the blackboard ports (+ Safety-check)
    if (!this->getInput("target_object", target_object) || !this->getInput("latest_objects", latest_objects)) {
        RCLCPP_ERROR(ros_node_->get_logger(),"[PredictSurfaceBehaviour] Missing required inputs: target_object or latest_objects");
        return false;
    }

    // Read the furnitures already checked (can be empty, e.g.: first iteraction) and convert it as a string vector
    this->getInput("checked_surfaces", checked_surfaces_str);
    const std::vector<std::string> checked_surfaces= parseCheckedSurfaces(checked_surfaces_str);

    // Read optional perception and Prolog symbols (can be empty)
    this->getInput("scene_symbols", scene_symbols);
    this->getInput("inferred_symbols", inferred_symbols);

    // If the ontology is not loaded or we don't know the target object returns false
    if(!ontology_loaded_ || target_object.empty()){
        RCLCPP_ERROR(ros_node_->get_logger(),"[PredictSurfaceBehaviour] Ontology not loaded or target_object is empty");
        return false;
    }

    // If the target object is not in the ontology or has no class false is returned
    const auto target_cls_it = individual_classes_.find(target_object);
    if (target_cls_it == individual_classes_.end() || target_cls_it->second.empty()) {
        RCLCPP_ERROR(ros_node_->get_logger(),"[PredictSurfaceBehaviour] Target '%s' has no class in ontology",target_object.c_str());
        return false;
    }

    // ---- Step 2) Prepare the request in the correct format ---- 

    // Sets target object, the class of the target object, and the checked surfaces to the request
    request->target_object = target_object;
    request->target_class = target_cls_it->second;
    request->checked_surfaces = checked_surfaces;

    // Clears the request as a safeguard
    request->surface_ids.clear();
    request->surface_classes.clear();
    request->surface_area_m2.clear();
    request->surface_height_m.clear();
    request->other_object_count.clear();
    request->other_beverage_count.clear();

    // ---- Step 3) Populate aligned candidate surface arrays ----

    // Looping through every object in latest_objects
    for (const auto &obj : latest_objects) {

        // If an object has no name, continue the loop with the next object
        if (obj.name.empty()) {
            continue;
        }

        // If the object is a surface that's already been checked, continue the loop with the next object
        if (std::find(checked_surfaces.begin(), checked_surfaces.end(), obj.name) !=
            checked_surfaces.end()) {
            continue;
        }

        // If a surface has already been added to surface_ids, continue the loop with the next object
        if (std::find(request->surface_ids.begin(), request->surface_ids.end(), obj.name) !=
            request->surface_ids.end()) {
            continue;
        }

        // Checks if the object belongs to any class defined in the ontology, if not the loop continues with the next object
        const auto cls_it = individual_classes_.find(obj.name);
        if (cls_it == individual_classes_.end()) {
            continue;
        }
        
        // Stores the class name in surface_class
        const std::string &surface_class= cls_it->second;
        
        // Skip the Floor as subclass
        if(isSubclassOf(surface_class, "Floor")){
            continue;
        }
        
        // If the object is not a surface, continue the loop with the next object
        if(!(isSubclassOf(surface_class, "SupportSurface") || isSubclassOf(surface_class, "Furniture"))){
            continue;
        }

        // Keep only surfaces that Tiago has discovered and can reach
        if(!tf_buffer_ || !tf_buffer_->canTransform("map", obj.name, tf2::TimePointZero)){
            continue;
        }

        // Setting the area and height of the surface (same formula as PublishTrainingSampleBehaviour)
        const double area_m2= obj.bbox.size.x * obj.bbox.size.y;
        const double height_m= obj.bbox.center.position.z + (obj.bbox.size.z / 2.0);
        if(!std::isfinite(area_m2) || !std::isfinite(height_m) || area_m2 <= 0.0)
            continue;

        // Check through all objects on this surface, and skip if the object has no name, is the target object, is the support surface itself, tiago or ground_plane
        std::unordered_set<std::string> other_objects;
        std::unordered_set<std::string> other_beverages;
        for (const auto & other : latest_objects) {
            if (other.name.empty() || other.name == target_object || other.name == obj.name ||
                other.name=="tiago" || other.name=="ground_plane") {
                continue;
            }

            // Check if there exists another classes declared on the ontology 
            const auto other_cls_it= individual_classes_.find(other.name);
            if (other_cls_it == individual_classes_.end()) {
                continue;
            }

            // If another class on the ontology exists => verify that is not Floor, SupportSurface or Furniture
            const std::string &other_class = other_cls_it->second;
            if (isSubclassOf(other_class, "Floor") || isSubclassOf(other_class, "SupportSurface") || isSubclassOf(other_class, "Furniture"))
                continue;

            // Avoid to count the object that Tiago has not already seen in learning phase
            if (!tf_buffer_->canTransform("map", other.name, tf2::TimePointZero)) continue;

            // If the other object is on this surface (using the same box rule as PublishTrainingSampleBehaviour)
            if (SymbolLibrary::on(other, obj, ros_node_)) {
                other_objects.insert(other.name);
                
                // If the other object also is in a subclass of beverage add it to other_beverages
                if (isSubclassOf(other_class, "Beverage")) {
                    other_beverages.insert(other.name);
                }
            }
        }

        // Also include current perception 'on' relations from scene_symbols
        for (const auto & fluent : scene_symbols) {
            if (fluent.name == "on" && !fluent.params.empty() &&
                fluent.value == obj.name &&
                !fluent.params.front().value.empty() &&
                fluent.params.front().value != target_object) {
                other_objects.insert(fluent.params.front().value);
            }
        }

        // Also include Prolog 'beverageOnSupport' facts from inferred_symbols
        for (const auto & fluent : inferred_symbols) {
            if (fluent.name == "beverageOnSupport" && !fluent.params.empty() &&
                fluent.value == obj.name) {
                const std::string &bev_name = fluent.params.front().value;
                if (!bev_name.empty() && bev_name != target_object) {
                    other_beverages.insert(bev_name);
                }
            }
        }

        // Sets the surface_ids, surface_classes, surface_area_m2, surface_height_m, other_object_count and other_beverage_count to the request
        request->surface_ids.push_back(obj.name);
        request->surface_classes.push_back(surface_class);
        request->surface_area_m2.push_back(area_m2);
        request->surface_height_m.push_back(height_m);
        request->other_object_count.push_back(static_cast<uint32_t>(other_objects.size()));
        request->other_beverage_count.push_back(static_cast<uint32_t>(other_beverages.size()));
    }

    // ---- Step 4) Send the request created to the service node ----

    // If surface_ids is empty (No unchecked surfaces were found) return false, otherwise true is returned
    if (request->surface_ids.empty()) {
        RCLCPP_WARN(ros_node_->get_logger(),"[PredictSurfaceBehaviour] No unchecked reachable candidate surfaces found for '%s'",target_object.c_str());
        return false;
    }

    // HERE: Sending of the request done!
    RCLCPP_INFO(ros_node_->get_logger(),"[PredictSurfaceBehaviour] Sending %zu candidate surfaces for target '%s' (%s)",request->surface_ids.size(),target_object.c_str(),request->target_class.c_str());
    return true;
}


// --------------------------- UTILITY FUNCTION ---------------------------

// Function that split the list-string checked_surfaces (';' as delimiter) and return a vector
std::vector<std::string> PredictSurfaceBehavior::parseCheckedSurfaces(const std::string& checked_surfaces)
{
    std::vector<std::string> result;
    std::stringstream ss(checked_surfaces);
    std::string item;

    // For each string between ';', collect it in the vector
    while (std::getline(ss, item, ';')) 
        if(!item.empty())  result.push_back(item);

    return result;
}
    
// Load the target list, object classes, and class hierarchy from the OWL file.
// this load ontology part fully done with AI
// used in the constructor of PublishTrainingSampleBehaviour to load the ontology at startup
bool PredictSurfaceBehavior::loadOntology(const std::string& ontology_path)
{
    // TinyXML reads the ontology file as a tree of XML elements.
    tinyxml2::XMLDocument document;

    // Stop if the file is missing or is not valid XML.
    if (document.LoadFile(ontology_path.c_str()) != tinyxml2::XML_SUCCESS) {
        RCLCPP_ERROR(ros_node_->get_logger(), "Could not load ontology: %s", ontology_path.c_str());
        return false;
    }

    // The ontology root contains the class hierarchy and individual class assertions.
    tinyxml2::XMLElement* root = document.FirstChildElement("Ontology");
    if (root == nullptr) {
        RCLCPP_ERROR(ros_node_->get_logger(), "Ontology has no Ontology root: %s", ontology_path.c_str());
        return false;
    }

    // Read each top-level ontology element once.
    for (tinyxml2::XMLElement* element = root->FirstChildElement();
        element != nullptr;
        element = element->NextSiblingElement()) {
        const std::string tag = element->Name();

        // A SubClassOf entry says one class inherits from another class.
        if (tag == "SubClassOf") {
            tinyxml2::XMLElement* child_class = element->FirstChildElement("Class");
            tinyxml2::XMLElement* parent_class =
                child_class == nullptr ? nullptr : child_class->NextSiblingElement("Class");

            // Both class elements are needed to record this parent-child link.
            if (child_class != nullptr && parent_class != nullptr) {
                const std::string child_name = extractLocalName(child_class->Attribute("IRI"));
                const std::string parent_name = extractLocalName(parent_class->Attribute("IRI"));
                if (!child_name.empty() && !parent_name.empty()) {
                    // Save the link so isSubclassOf() can follow it later.
                    class_parents_[child_name].insert(parent_name);
                }
            }

        // A ClassAssertion says that one named object belongs to one class.
        } else if (tag == "ClassAssertion") {
            tinyxml2::XMLElement* class_element = element->FirstChildElement("Class");
            tinyxml2::XMLElement* individual_element = element->FirstChildElement("NamedIndividual");

            // Skip incomplete assertions because they cannot identify an object and its class.
            if (class_element == nullptr || individual_element == nullptr) {
                continue;
            }

            // Turn full OWL IRIs into short names such as #Beer -> Beer and #beer -> beer.
            const std::string class_name = extractLocalName(class_element->Attribute("IRI"));
            const std::string individual_name = extractLocalName(individual_element->Attribute("IRI"));
            if (class_name.empty() || individual_name.empty()) {
                continue;
            }

            // Skip the ExplorationTarget marker so it does not overwrite the real object class
            if(class_name=="ExplorationTarget") continue;
            individual_classes_[individual_name]= class_name;
        }
    }

    // An empty target list means the ontology has not identified a class in the ontology
    if(individual_classes_.empty()){
        RCLCPP_ERROR(ros_node_->get_logger(), "Ontology has no NamedIndividual class assertions");
        return false;
    }

    RCLCPP_INFO(ros_node_->get_logger(), "Loaded %zu ontology individuals", individual_classes_.size());
    return true;
}

// Check direct and inherited class membership from the ontology.
// used so we can check if an object is for example a support surface or a floor, so we can use it to publish training samples
bool PredictSurfaceBehavior::isSubclassOf(
    const std::string& class_name,
    const std::string& parent_name) const
{
    // A class is considered a match for itself, not only for its parent classes.
    if (class_name == parent_name) {
        return true;
    }

    // Start from this class and work upward through its ontology parents.
    std::vector<std::string> pending_classes{class_name};

    // Remember visited classes so a bad circular hierarchy cannot loop forever.
    std::unordered_set<std::string> visited_classes;
    while (!pending_classes.empty()) {
        // Take the next class whose parents still need to be checked.
        const std::string current_class = pending_classes.back();
        pending_classes.pop_back();
        if (!visited_classes.insert(current_class).second) {
            continue;
        }

        // Classes without a recorded parent cannot lead to the requested parent.
        const auto parents = class_parents_.find(current_class);
        if (parents == class_parents_.end()) {
            continue;
        }

        // If a parent matches, we have proved the class belongs under parent_name.
        for (const auto& parent : parents->second) {
            if (parent == parent_name) {
                return true;
            }

            // Otherwise, check this parent too in case the hierarchy has more levels.
            pending_classes.push_back(parent);
        }
    }

    // We checked every reachable parent and did not find the requested class.
    return false;
}

// Extract a short OWL name from an IRI such as #Beverage.
// used in loadOntology() to extract the class and individual names from the ontology file
std::string PredictSurfaceBehavior::extractLocalName(const char* iri)
{
    if (iri == nullptr) {
        return "";
    }
    const std::string full_name(iri);
    const std::size_t separator = full_name.find_last_of("#/");
    return separator == std::string::npos ? full_name : full_name.substr(separator + 1);
}

// Register this class as a BehaviorTree.ROS2 plugin matching the XML tag name
CreateRosNodePlugin(PredictSurfaceBehavior, "PredictSurfaceBehavior");