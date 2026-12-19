/*  STORED OBJECT POSES DONE IN ASSIGNMENT 4

    ##############################################################################################################################
    # RE-USED IN TASK 1 - FINAL PROJECT
    #
    # Records the detected object poses in the KB (MongoDB) 
    # => It tells us:
    #   - which objects have already been detected
    #   - where each object is located in relation to the robot
    #
    ##############################################################################################################################

*/


#include "tiago_the_explorer/behaviours/store_object_poses_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

StoreObjectPosesBehaviour::StoreObjectPosesBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf), node(params.nh)
{
    // Create a temporal cache that stores the TF tree for the node in question => providing the clock of the node, so that Gazebo-time is used instead of the OS-time
    this->tf_buffer = std::make_unique<tf2_ros::Buffer>(this->node->get_clock());
    
    // Instantiate the listener of the TF tree updates => it will store all the updates into the buffer previously initialized
    this->tf_listener = std::make_shared<tf2_ros::TransformListener>(*this->tf_buffer);
    
    // Instantiate the broadcaster to send on the topic the new transformations
    this->tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*this->node);

    // Overall, a single node has:
    // - a listener for receiving updates from other nodes (stored in a buffer)
    // - a broadcaster for sending updates that it has generated to other nodes

}

// Declares the blackboard ports for the behaviour tree used
PortsList StoreObjectPosesBehaviour::providedPorts()
{
    // Input port: list of objects detected nearby 
    // Output port: none
    return { InputPort<std::vector<tiago_the_explorer::msg::Object>>("visible_objects") };
}

NodeStatus StoreObjectPosesBehaviour::tick()
{
    std::vector<tiago_the_explorer::msg::Object> visible_objects;
    this->getInput("visible_objects", visible_objects);

    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    // TODO: Publish the object locations as transforms in the TF tree (with respect to the map frame).
    // TASK 2 -> Send to the topic the poses of the objects detected by the node, by using the already instantiated broadcaster
    // 
    // Steps:
    // 1) Update the current pose of the robot wrt the map frame (using get_current_robot_pose())
    // 2) Iterate through the objects found in the neighborhood of the robot (visible_objects)
    // 3) For each object, create a TransformStamped wrt the map frame using the robot's current pose as proxy pose
    // 4) Send the TransformStamped to the topic
    //
    // See:
    // - https://docs.ros.org/en/humble/Tutorials/Intermediate/Tf2/Writing-A-Tf2-Listener-Cpp.html 
    // - https://docs.ros.org/en/humble/Tutorials/Intermediate/Tf2/Writing-A-Tf2-Broadcaster-Cpp.html
    // Used an AI tool to understand the provided code (outside of the TODO) and to figure out how to apply the "proxy" concept in this context
    // DONE!!!
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    // Add your code here
    // Step 1) Invoke the method provided to update the current pose of the robot wrt the map frame
    this->get_current_robot_pose();

    // CHANGE - Closest distance and related proxy pose for each object (static => shared among all the instances of the node)
    static std::map<std::string, double> best_dist;
    static std::map<std::string, geometry_msgs::msg::TransformStamped> best_tf;

    // Step 2) Iterate through the objects found in the neighborhood of the robot 
    for(const tiago_the_explorer::msg::Object &obj: visible_objects){

        //Compute the distance between the robot and the current object   
        double d= std::hypot(obj.pose.position.x - this->current_robot_pose.position.x, obj.pose.position.y - this->current_robot_pose.position.y);
        //CHANGE -> prefer a proxy pose about 1 m away from the object
        d= std::abs(d - 0.8);  

        // Update the proxy pose only if the robot is closer than all the previous times
        if (!best_dist.count(obj.name) || d < best_dist[obj.name]) {

            // Step 3) Create the TransformStamped for the current object
            // Create the instance for the msg to send to the topic
            geometry_msgs::msg::TransformStamped t;

            // Define "map" as father on the Tf tree structure and the name of the current object as child
            t.header.frame_id = "map";
            t.child_frame_id = obj.name;

            // Set the coordinates and the orientation of the current object wrt the map frame 
            // NB: use the robot's current pose (proxy pose) => set t's parameters with this->current_robot_pose instead with obj.pose
            // Robot moves near objects -> tick() invoked -> get current robot pose -> assign the detected pose of a nearby object as the robot's current pose
            t.transform.translation.x = this->current_robot_pose.position.x;
            t.transform.translation.y = this->current_robot_pose.position.y;
            t.transform.translation.z = 0.0; //it moves only in 2D plan
            t.transform.rotation = this->current_robot_pose.orientation;

            // CHANGE - consider only the pose closest
            best_dist[obj.name]= d;
            best_tf[obj.name]= t;
        }

        // Step 4) Send the transformation to the topic (with an updated timestamp)
        best_tf[obj.name].header.stamp = this->node->get_clock()->now();
        this->tf_broadcaster->sendTransform(best_tf[obj.name]);
    }

    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    return NodeStatus::SUCCESS;
}

// Method that updates the current robot pose (wrt map frame) => must be used in tick()
void StoreObjectPosesBehaviour::get_current_robot_pose()
{
    try
    {
        this->transform_stamped = this->tf_buffer->lookupTransform("map", "base_link", tf2::TimePointZero);
        this->current_robot_pose.position.x = this->transform_stamped.transform.translation.x;
        this->current_robot_pose.position.y = this->transform_stamped.transform.translation.y;
        this->current_robot_pose.orientation = this->transform_stamped.transform.rotation;
    }
    catch (const tf2::TransformException & ex)
    {
        RCLCPP_INFO( this->node->get_logger(), "Could not transform base_link to map: %s", ex.what());
        return;
    }
}

// Register this class as a BehaviorTree.ROS2 plugin matching the XML tag name
CreateRosNodePlugin(StoreObjectPosesBehaviour, "StoreObjectPosesBehaviour");