// CALCULATE SYMBOL VALUES DONE IN ASSIGNMENT 3
#include "tiago_the_explorer/behaviours/calculate_symbol_values_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

CalculateSymbolValuesBehaviour::CalculateSymbolValuesBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf), node(params.nh)
{}

PortsList CalculateSymbolValuesBehaviour::providedPorts()
{
    return { InputPort<std::vector<tiago_the_explorer::msg::Object>>("visible_objects"),
             OutputPort<std::vector<robot_swiss_knife_msgs::msg::Fluent>>("scene_symbols") };
}

NodeStatus CalculateSymbolValuesBehaviour::tick()
{
    std::vector<tiago_the_explorer::msg::Object> visible_objects;
    this->getInput("visible_objects", visible_objects);

    std::vector<robot_swiss_knife_msgs::msg::Fluent> scene_symbols;

    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    // TODO: Calculate the predicate values for all pairs of visible objects, and add all predicates that hold to scene_symbols
    // Just apply for each object of the vector the predicate
    // See: - https://github.com/alex-mitrevski/robot-swiss-army-knife/blob/main/knowledge/kb_interface/test/kb_ros_interaction_test.py (in particular around line 76)
    //      - files robot_swiss_knife_msgs::msg::Fluent and robot_swiss_knife_msgs::msg::KnowledgeItem
    // AI assistance used to clarify and properly set up the structure and field for formatting of the Fluent and KnowledgeItem messages
    // DONE!!!
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    // Add your code here
    // Iterate for each object x stored in the vector
    for(const auto &obj_x : visible_objects){ //for range

        // Iterate for each object y stored in the vector
        for(const auto &obj_y : visible_objects){

            // Skip the iteration if the objects are the same, by checking the name 
            if(obj_x.name == obj_y.name) continue;

            // Invoke the predicate on for x and y
            if(SymbolLibrary::on(obj_x, obj_y, node)){  
                
                // Define the Knowledge item to insert in the list of parameters of the predicate "function"
                // Format: name = type of the parameter, value = name of the object analyzed 
                robot_swiss_knife_msgs::msg::KnowledgeItem parameter;
                parameter.name= "Object";
                parameter.value= obj_x.name; 

                // Create the message in Fluent format
                // (name predicate = "on", parameters of the predicate={x}, result of the predicate = object on which x is = y)
                robot_swiss_knife_msgs::msg::Fluent predicate;
                predicate.name= "on";
                predicate.params= {parameter};
                predicate.value= obj_y.name; //on(x)= y => value= y
            
                // Add the new knowledge discovered -> on(x)=y
                scene_symbols.push_back(predicate);
            } 
            // Invoke the predicate leftOf for x and y
            else if(SymbolLibrary::leftOf(obj_x, obj_y, node)){
                
                // Define the Knowledge item to insert in the list of parameters of the predicate "function"
                // Format: name = type of the parameter, value = name of the object analyzed
                robot_swiss_knife_msgs::msg::KnowledgeItem parameter;
                parameter.name= "Object";
                parameter.value= obj_x.name; 

                // Create the message in Fluent format
                // (name predicate = "leftOf", parameters of the predicate={x}, result of the predicate = object in which x is to the left = y)
                robot_swiss_knife_msgs::msg::Fluent predicate;
                predicate.name= "leftOf";
                predicate.params= {parameter};
                predicate.value= obj_y.name; //leftOf(x)= y => value= y
            
                // Add the new knowledge discovered -> leftOf(x)=y
                scene_symbols.push_back(predicate);

            }
            // invoke the predicate rightOf for x and y
            else if(SymbolLibrary::rightOf(obj_x, obj_y, node)){ 
                
                // Define the Knowledge item to insert in the list of parameters of the predicate "function"
                // Format: name = type of the parameter, value = name of the object analyzed
                robot_swiss_knife_msgs::msg::KnowledgeItem parameter;
                parameter.name= "Object";
                parameter.value= obj_x.name; 

                // Create the message in Fluent format
                // (name predicate = "rightOf", parameters of the predicate={x}, result of the predicate = object in which x is to the right = y)
                robot_swiss_knife_msgs::msg::Fluent predicate;
                predicate.name= "rightOf";
                predicate.params= {parameter};
                predicate.value= obj_y.name; //rightOf(x)= y => value= y
            
                // Add the new knowledge discovered -> rightOf(x)=y
                scene_symbols.push_back(predicate);

            }
        }
    }

    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    if (scene_symbols.size() == 0)
    {
        return NodeStatus::FAILURE;
    }

    this->setOutput("scene_symbols", scene_symbols);
    return NodeStatus::SUCCESS;
}

CreateRosNodePlugin(CalculateSymbolValuesBehaviour, "CalculateSymbolValuesBehaviour");
