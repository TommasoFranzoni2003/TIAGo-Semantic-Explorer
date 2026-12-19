/*
 * Goal:
 * Implement the behavior-tree node that passively publishes training examples
 * on /placement_training_sample as TIAGO encounters support surfaces.
 *
 * What happens when the tree ticks this behavior:
 * 1. It reads complete Gazebo state, nearby surfaces, and Prolog observations.
 * 2. It gets the exact target instances and their classes from the ontology (beer, coke_can, bowl).
 * 3. It creates a row for each target and each newly encountered support surface.
 * 4. It labels the row with the exact target's Gazebo-box-based on-relation.
 * 5. It adds geometry and other-object/Prolog context as input features.
 * 6. It publishes each row using this order:
 *    target_class, target_object, surface_id, surface_class, surface_area_m2,
 *    surface_height_m, other_object_count, other_beverage_count, found_target.
 * 7. It skips a target/surface pair already published on an earlier tree tick.
 *
 * AI-use note:
 * AI assistance was used to help in explanation, analysis and development of the code.
 */
#include "tiago_the_explorer/behaviours/publish_training_sample_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <tinyxml2.h>
#include "tiago_the_explorer/symbol_library.hpp"

// This is the ROS topic that the later learning node will subscribe to.
// creating a namespace only for this file so no intereference with other files
namespace
{
const char* const kTrainingSampleTopic = "/placement_training_sample";
}

// Keep the ROS node, publisher, and ontology metadata ready for each tree tick.
PublishTrainingSampleBehaviour::PublishTrainingSampleBehaviour(
    const std::string& name,
    const BT::NodeConfig& config,
    const BT::RosNodeParams& params)
    : BT::SyncActionNode(name, config), node_(params.nh)
{
    // The queue holds a few rows if the learning node is briefly busy.
    sample_publisher_ = node_->create_publisher<std_msgs::msg::String>(kTrainingSampleTopic, 10);

    // Find the installed ontology so target names and classes come from one source.
    const std::string ontology_path =
        ament_index_cpp::get_package_share_directory("tiago_the_explorer") +
        "/ontology/tiago_environment.owl";
    ontology_loaded_ = loadOntology(ontology_path);
}

// the ports we need
BT::PortsList PublishTrainingSampleBehaviour::providedPorts()
{
    // Input: latest objects, which are the objects in the Gazebo world, including their bounding boxes
    // Input: visible objects, which are the objects that are currently visible to the robot, including their bounding boxes
    // Input: scene symbols, which are the current geometry relations
    // Input: inferred symbols, which are the new Prolog results
    return {
        BT::InputPort<std::vector<tiago_the_explorer::msg::Object>>("latest_objects"),
        BT::InputPort<std::vector<tiago_the_explorer::msg::Object>>("visible_objects"),
        BT::InputPort<std::vector<robot_swiss_knife_msgs::msg::Fluent>>("scene_symbols"),
        BT::InputPort<std::vector<robot_swiss_knife_msgs::msg::Fluent>>("inferred_symbols")};
}

// Read the current check, build one row to learn for the learner, and publish it if it is valid and new
// used to publish training samples for the learning node, so it can learn to predict if a target is on a surface or not
BT::NodeStatus PublishTrainingSampleBehaviour::tick()
{
    // Read all Gazebo objects for ground-truth labels and nearby objects for visited surfaces
    std::vector<tiago_the_explorer::msg::Object> latest_objects;
    std::vector<tiago_the_explorer::msg::Object> visible_objects;
    std::vector<robot_swiss_knife_msgs::msg::Fluent> scene_symbols;
    std::vector<robot_swiss_knife_msgs::msg::Fluent> inferred_symbols;
    // Read the required blackboard inputs. Without any one of these, a sample would be incomplete
    if (!getInput("latest_objects", latest_objects) ||
        !getInput("visible_objects", visible_objects) ||
        !getInput("scene_symbols", scene_symbols)) {
        RCLCPP_WARN(node_->get_logger(), "Training sample behavior is missing scene observations");
        return BT::NodeStatus::FAILURE;
    }

    // Prolog may have no new facts this tick. if it does, keep the new ones for later samples
    getInput("inferred_symbols", inferred_symbols);
    for (const auto& fluent : inferred_symbols) {
        // Beverage relations are the only Prolog facts used as a model feature.
        if (fluent.name != "beverageOnSupport") {
            continue;
        }

        // Build a stable key so a fact is cached only once.
        std::ostringstream fact_key;
        // Include the predicate name so different relation types stay different so we can differentiate between them
        // The current training feature cache keeps beverageOnSupport facts.
        fact_key << fluent.name << '(';
        for (const auto& parameter : fluent.params) {
            fact_key << parameter.value << ',';
        }
        // Fluent stores its final argument in value, so add it after the parameters
        fact_key << fluent.value << ')';
        if (accumulated_inference_keys_.insert(fact_key.str()).second) {
            accumulated_inferences_.push_back(fluent);
        }
    }

    // Ontology classes decide which Gazebo objects are targets and which are surfaces.
    // so we need ontology_loaded_ to be true, otherwise we cannot publish any training samples
    if (!ontology_loaded_) {
        RCLCPP_ERROR(node_->get_logger(), "Cannot publish samples because the ontology was not loaded");
        return BT::NodeStatus::FAILURE;
    }

    // Make Gazebo objects easy to find by their exact model names.
    // will be used to find the exact target and surface objects in Gazebo, so we can get their bounding boxes and other properties
    // example: all_objects_by_name["coke_can"] returns the Object message for the coke_can in Gazebo
    std::unordered_map<std::string, const tiago_the_explorer::msg::Object*> all_objects_by_name;
    for (const auto& object : latest_objects) {
        all_objects_by_name[object.name] = &object;
    }

    // Each nearby surface can produce one row for every target listed in the ontology.
    for (const auto& visible_surface : visible_objects) {
        const auto surface_class_it = individual_classes_.find(visible_surface.name);
        if (surface_class_it == individual_classes_.end()) {
            continue;
        }

        // Tables, bookshelves, and the floor are candidate supports in this project.
        const std::string& surface_class = surface_class_it->second;
        const bool is_floor = isSubclassOf(surface_class, "Floor");
        if (!is_floor && !isSubclassOf(surface_class, "SupportSurface")) {
            continue;
        }

        // Use the complete Gazebo object entry because it includes the latest bounding box.
        const auto surface_it = all_objects_by_name.find(visible_surface.name);
        if (surface_it == all_objects_by_name.end()) {
            continue;
        }
        const tiago_the_explorer::msg::Object& surface = *surface_it->second;

        // Gazebo's ground plane has no finite box, so represent its size and height as zero.
        const double surface_area_m2 = is_floor
            ? 0.0
            : surface.bbox.size.x * surface.bbox.size.y;
        const double surface_height_m = is_floor
            ? 0.0
            : surface.bbox.center.position.z + (surface.bbox.size.z / 2.0);
        // Skip surfaces that are not physically valid. The floor is always valid, even if its area is zero
        if (!std::isfinite(surface_area_m2) || !std::isfinite(surface_height_m) ||
            (!is_floor && surface_area_m2 <= 0.0)) {
            continue;
        }

        // Compare this visited surface with each target from the ontology (coke, beer, bowl)
        for (const auto& target_object : exploration_targets_) {
            const auto target_it = all_objects_by_name.find(target_object);
            const auto target_class_it = individual_classes_.find(target_object);
            if (target_it == all_objects_by_name.end() || target_class_it == individual_classes_.end()) {
                continue;
            }

            // Read the label from Gazebo ground truth using the same box rule as perception.
            const bool found_target = SymbolLibrary::on(*target_it->second, surface, node_);

            // Count only other objects TIAGO has encountered on this surface; exclude the target itself.
            std::unordered_set<std::string> objects_on_surface;
            for (const auto& other_object : visible_objects) {
                if (other_object.name == target_object || other_object.name == "tiago" ||
                    other_object.name == "ground_plane") {
                    continue;
                }
                const auto other_class = individual_classes_.find(other_object.name);
                if (other_class != individual_classes_.end() &&
                    SymbolLibrary::on(other_object, surface, node_)) {
                    objects_on_surface.insert(other_object.name);
                }
            }

            // Also use the current on-relations collected by the existing perception stage.
            for (const auto& fluent : scene_symbols) {
                if (fluent.name == "on" && !fluent.params.empty() &&
                    fluent.value == visible_surface.name &&
                    fluent.params.front().value != target_object) {
                    objects_on_surface.insert(fluent.params.front().value);
                }
            }

            // Count other beverages on this surface using accumulated Prolog facts.
            std::unordered_set<std::string> other_beverage_objects;
            for (const auto& fluent : accumulated_inferences_) {
                // In these Prolog fluents, value is the surface argument. ignore facts about other surfaces.
                if (fluent.value != visible_surface.name) {
                    continue;
                }

                // beverageOnSupport has the object as its parameter and the surface as its value.
                if (fluent.name == "beverageOnSupport" && !fluent.params.empty()) {
                    const std::string& object_name = fluent.params.front().value;

                    // Leave the searched-for object out of the features so they cannot reveal the label.
                    if (object_name.empty() || object_name == target_object) {
                        continue;
                    }

                    // Store the object in a set so repeated facts only contribute one to the count.
                    other_beverage_objects.insert(object_name);
                }
            }

            // Publish one example for this exact target and surface, even on repeated ticks.
            const std::string sample_key = target_object + "|" + visible_surface.name;
            if (!published_sample_keys_.insert(sample_key).second) {
                continue;
            }

            // Keep exact IDs in the row for tracing; the learner should train on classes/features.
            std::ostringstream row;
            row << escapeCsvField(target_class_it->second) << ','
                << escapeCsvField(target_object) << ','
                << escapeCsvField(visible_surface.name) << ','
                << escapeCsvField(surface_class) << ','
                << std::fixed << std::setprecision(3) << surface_area_m2 << ','
                << std::fixed << std::setprecision(3) << surface_height_m << ','
                << objects_on_surface.size() << ','
                << other_beverage_objects.size() << ','
                << (found_target ? "1" : "0");

            // Send the sample row to the future Python learning node.
            std_msgs::msg::String sample_message;
            sample_message.data = row.str();
            sample_publisher_->publish(sample_message);
            RCLCPP_INFO(node_->get_logger(), "Published sample: %s on %s, found=%s",
                        target_object.c_str(), visible_surface.name.c_str(),
                        found_target ? "true" : "false");
        }
    }

    return BT::NodeStatus::SUCCESS;
}

// Load the target list, object classes, and class hierarchy from the OWL file.
// this load ontology part fully done with AI
// used in the constructor of PublishTrainingSampleBehaviour to load the ontology at startup
bool PublishTrainingSampleBehaviour::loadOntology(const std::string& ontology_path)
{
    // TinyXML reads the ontology file as a tree of XML elements.
    tinyxml2::XMLDocument document;

    // Stop if the file is missing or is not valid XML.
    if (document.LoadFile(ontology_path.c_str()) != tinyxml2::XML_SUCCESS) {
        RCLCPP_ERROR(node_->get_logger(), "Could not load ontology: %s", ontology_path.c_str());
        return false;
    }

    // The ontology root contains the class hierarchy and individual class assertions.
    tinyxml2::XMLElement* root = document.FirstChildElement("Ontology");
    if (root == nullptr) {
        RCLCPP_ERROR(node_->get_logger(), "Ontology has no Ontology root: %s", ontology_path.c_str());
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

            // Keep search targets in their own list; store normal object-to-class mappings separately.
            if (class_name == "ExplorationTarget") {
                exploration_targets_.insert(individual_name);
            } else {
                individual_classes_[individual_name] = class_name;
            }
        }
    }

    // An empty target list means the ontology has not identified what exploration must discover.
    if (exploration_targets_.empty()) {
        RCLCPP_ERROR(node_->get_logger(), "Ontology has no ExplorationTarget individuals");
        return false;
    }

    // Report how many ontology targets will be used to make training rows.
    RCLCPP_INFO(node_->get_logger(), "Loaded %zu exploration targets from ontology",
                exploration_targets_.size());
    return true;
}

// Check direct and inherited class membership from the ontology.
// used so we can check if an object is for example a support surface or a floor, so we can use it to publish training samples
bool PublishTrainingSampleBehaviour::isSubclassOf(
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
std::string PublishTrainingSampleBehaviour::extractLocalName(const char* iri)
{
    if (iri == nullptr) {
        return "";
    }
    const std::string full_name(iri);
    const std::size_t separator = full_name.find_last_of("#/");
    return separator == std::string::npos ? full_name : full_name.substr(separator + 1);
}

// quote a CSV value only when it contains a character that needs escaping.
// this is just a safety need incase the ontology names contain a comma or quote
// probably not needed for this project but good practice to have it
std::string PublishTrainingSampleBehaviour::escapeCsvField(const std::string& value)
{
    // Simple ontology names do not need quotes, so leave them easy to read.
    if (value.find_first_of(",\"\n\r") == std::string::npos) {
        return value;
    }

    // CSV represents a quote inside a quoted field by writing it twice.
    std::string escaped = "\"";
    for (const char character : value) {
        // Copy each character and double any quote it contains.
        if (character == '"') {
            escaped += "\"\"";
        } else {
            escaped += character;
        }
    }

    // Finish the quoted field and return it to the row builder.
    escaped += '"';
    return escaped;
}

// Make the behavior available to the BehaviorTree.ROS2 plugin loader.
CreateRosNodePlugin(PublishTrainingSampleBehaviour, "PublishTrainingSampleBehaviour");