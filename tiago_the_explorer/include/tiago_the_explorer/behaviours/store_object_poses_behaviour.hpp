#ifndef STORE_OBJECT_POSES_BEHAVIOUR_HPP
#define STORE_OBJECT_POSES_BEHAVIOUR_HPP

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>
#include <cmath>
#include <map>
#include <string>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include "tiago_the_explorer/msg/object.hpp"

using namespace std::placeholders;
using namespace BT;

/**
 * A behaviour that publishes transforms for all visible objects.
 * All transforms are published in the "map" frame.
 */
class StoreObjectPosesBehaviour : public SyncActionNode //=> node that implements this behaviour = synchronous action node
{

    /* public methods: (DEFAULT)
        - constructor method -> initializates the behaviour "structure"
        - providedPorts() -> sets the ports (input/ouput) of the behavior
        - tick() -> implements the logic of the behavior
    */ 
public:

    // Constructor method -> mandatory signature required by CreateRosNodePlugin(...) with always the same form
    StoreObjectPosesBehaviour(
            const std::string& name,        // label of the behavior defined (in this case "StoreObjectPosesBehaviour")
            const NodeConfig& conf,         // link with the ports of the blackboard used  
            const RosNodeParams& params     // ROS2 parameters
    );

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * visible_objects (std::vector<tiago_the_explorer::msg::Object>)
     */
    static PortsList providedPorts();

    // Executes selection logic each time the node is ticked/invoked in the BT
    NodeStatus tick() override;


private:
    /* private methods: 
            - sharedPtr node -> smart pointer to the ROS2 node structure (DEFAULT)
            - attributes useful to implement the task (RELATED TO THE CONTEXT)
            - methods useful to implement the task (RELATED TO THE CONTEXT)
    */ 

    // Private Method for the following behaviour
    void get_current_robot_pose();

    // DEFAULT smart-pointer
    rclcpp::Node::SharedPtr node;

    // Attributes used for the following behaviour
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer;

    geometry_msgs::msg::TransformStamped transform_stamped;
    geometry_msgs::msg::Pose current_robot_pose;
};

#endif