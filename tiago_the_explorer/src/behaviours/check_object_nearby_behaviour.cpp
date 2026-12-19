/*  Task 1 - Final Project
    Modified from Assignment 3 to always include "ground_plane" (=floor) in visible_objects

    Why do it: 
    - In Gazebo, ground_plane's pose origin is fixed at (0,0,0)
        => the euclidean-distance filter discards it whenever Tiago reaches furniture located farther than distance_threshold_m from the origin
    - Passing 'ground_plane' alongside nearby objects enables SymbolLibrary::on(...)
        => It is possible detect objects resting on the floor => Prolog can infer positionedDirectlyOnFloor/1

    Used AI for:
        - Debugging why positionedDirectlyOnFloor/1 was not inferred during exploration
        - Refining the ground_plane filtering logic in tick()
*/

#include "tiago_the_explorer/behaviours/check_object_nearby_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>
#include <optional>


CheckObjectNearbyBehaviour::CheckObjectNearbyBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf), node(params.nh)
{
    this->tf_buffer = std::make_unique<tf2_ros::Buffer>(this->node->get_clock());
    this->tf_listener = std::make_shared<tf2_ros::TransformListener>(*this->tf_buffer);
    this->objects_to_ignore = {"tiago"};
}

PortsList CheckObjectNearbyBehaviour::providedPorts()
{
    return { InputPort<std::vector<tiago_the_explorer::msg::Object>>("objects"),
             InputPort<double>("distance_threshold_m"),
             OutputPort<std::vector<tiago_the_explorer::msg::Object>>("visible_objects") };
}

NodeStatus CheckObjectNearbyBehaviour::tick()
{
    std::vector<tiago_the_explorer::msg::Object> objects;
    double distance_threshold_m;

    this->getInput("objects", objects);
    this->getInput("distance_threshold_m", distance_threshold_m);

    std::vector<tiago_the_explorer::msg::Object> visible_objects;
    this->get_current_robot_position();

    ////////////////////////////////////////////////////////////////////////////////////////
    // Add the ground as obj to detenct if another object is directly on the floor
    std::optional<tiago_the_explorer::msg::Object> ground_plane_obj;
    ////////////////////////////////////////////////////////////////////////////////////////

    for (const tiago_the_explorer::msg::Object &obj : objects)
    {
        if (std::find(this->objects_to_ignore.begin(), this->objects_to_ignore.end(), obj.name) != this->objects_to_ignore.end())
        {
            // we skip objects we are not interested in or that we have seen before
            continue;
        }

        ////////////////////////////////////////////////////////////////////////////////////////
        
        // If the current object detected as nearby is the floor => save it in its dedicated variable and skip the to the next
        if (obj.name=="ground_plane"){
            ground_plane_obj= obj;
            continue;
        }
        ////////////////////////////////////////////////////////////////////////////////////////
        
        float dx = this->current_robot_pose.position.x - obj.pose.position.x;
        float dy = this->current_robot_pose.position.y - obj.pose.position.y;
        float dist_robot_obj = sqrt((dx * dx) + (dy * dy));
        if (dist_robot_obj < distance_threshold_m)
        {
            visible_objects.push_back(obj);
        }

        /* // DEBUG: distance from the objects that are failing
        if (obj.name == "cafe_table" || obj.name == "bowl") {
            RCLCPP_INFO(this->node->get_logger(), "DIST %s = %.2f (radius %.2f) obj at (%.2f, %.2f)",
                        obj.name.c_str(), dist_robot_obj, distance_threshold_m,
                        obj.pose.position.x, obj.pose.position.y);
        }*/
    }

    ////////////////////////////////////////////////////////////////////////////////////////
    if(!visible_objects.empty()){
        
        // Check if we have detencted the floor => consider it as an object for the predicate 'positionedDirectlyOnFloor'
        if(ground_plane_obj.has_value()){
            //=> add the floor to the vector of the visible objects
            visible_objects.push_back(*ground_plane_obj);
        }

        // Set the output port with the nearby visible object checked
        this->setOutput("visible_objects", visible_objects);
        return NodeStatus::SUCCESS;
    }
    ////////////////////////////////////////////////////////////////////////////////////////

    return NodeStatus::FAILURE;
}

void CheckObjectNearbyBehaviour::get_current_robot_position()
{
    try
    {
        this->transform_stamped = this->tf_buffer->lookupTransform("map", "base_link", tf2::TimePointZero);
        this->current_robot_pose.position.x = this->transform_stamped.transform.translation.x;
        this->current_robot_pose.position.y = this->transform_stamped.transform.translation.y;
        RCLCPP_INFO(this->node->get_logger(), "Robot position: (%.2f, %2f)",
                    this->current_robot_pose.position.x,
                    this->current_robot_pose.position.y);
    }
    catch (const tf2::TransformException & ex)
    {
        RCLCPP_INFO( this->node->get_logger(), "Could not transform base_link to map: %s", ex.what());
        return;
    }
}

CreateRosNodePlugin(CheckObjectNearbyBehaviour, "CheckObjectNearbyBehaviour");