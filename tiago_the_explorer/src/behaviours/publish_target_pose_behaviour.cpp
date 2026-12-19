/*  TASK 2 - FINAL PROJECT

    Cpp of the behaviour that compute the pose of the target to reach and send it to NAV2

    See:
        - behaviour PublishTargetPoseBehavior done in Assignment 4 (re-use and re-adapt it)
        - https://www.behaviortree.dev/docs/tutorial-basics/tutorial_02_basic_ports/ for bidirectional ports

    Use AI for:
        - support about understanding the difference about this case and the case in assignment 4 for reaching the target
        - support for re-adapt the exsting code and debugging
*/
#include "tiago_the_explorer/behaviours/publish_surface_to_reach_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>
#include <sstream>
#include <cmath>

// Setting up the constructor
PublishSurfaceToReachBehavior::PublishSurfaceToReachBehavior(
    const std::string& name,
    const BT::NodeConfig& conf,
    const BT::RosNodeParams& params)
    : BT::SyncActionNode(name, conf), node_(params.nh) 
{
    // Creates the TF buffer 
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock()); //use the Gazebo-simulation time instead OS's one
    
    // Creates the listener that subscribes to the TF topic and writes them into the buffer
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Create the publisher before navigation starts
    std::string topic_name;
    if (this->getInput("topic_name", topic_name)) { //read from the input port it (must be "/goal_pose")

        // Create the publisher -> it publishes messages of type PoseStamped on the topic "topic_name", with a queue-size of 10
        goal_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(topic_name, 10);
    }
}

// Setting up the ports
BT::PortsList PublishSurfaceToReachBehavior::providedPorts()
{
    // Input ports: 
    //  - topic_name: name of the topic at which the goal should be published on
    //  - predicted_surface: name of the surface/fornuture the robot should go, chosen by the learning node
    // Bidirectional port:  
    //  - checked_surfaces: list of the surfaces already checked or unreachable (string separated by ';')
    // Output port: 
    //  - target_surface_pose: pose of the targeted object (useful for debugging)
    return {
        BT::InputPort<std::string>("topic_name"),
        BT::InputPort<std::string>("predicted_surface"),
        BT::BidirectionalPort<std::string>("checked_surfaces"),
        BT::OutputPort<geometry_msgs::msg::PoseStamped>("target_surface_pose")
    };
}

/*  Compute and publish the pose of the surface (=furniture) to reach on the topic 
    Steps:
        1) Read predicted_surface 
        2) Check that predicted_surfaces not already checked
        3) Read the previous pose of the furniture wrt the absolute frame, saved in learning phase
        4) Convert the pose read of the furniture in the corrent format to send it on the topic
        5) Publish the pose to reach on the topic
*/
BT::NodeStatus PublishSurfaceToReachBehavior::tick()
{
    // Create 3 empty strings
    std::string topic_name, predicted_surface, checked_surfaces;
    
    // ---- Step 1) Read predicted_surface and check that is not already in checked_surfaces ----

    // Read the topic on which send the pose to reach, the surface to reach (+ Safety-check)
    if (!this->getInput("topic_name", topic_name) || !this->getInput("predicted_surface", predicted_surface)) {
        RCLCPP_WARN(this->node_->get_logger(),"[%s] Missing or invalid input port 'topic_name' or 'predicted_surface'",this->name().c_str());
        return BT::NodeStatus::FAILURE;  
    }

    // Read the list of surfaces already checked (NB: can be empty, e.g.: first iteration)
    this->getInput("checked_surfaces", checked_surfaces);

    // Safety-check that the publisher is effectively created => if it is not create => do it! 
    if (!goal_pub_) {
        goal_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(topic_name, 10);
    }

    // Check that the furniture provided is not empty
    if(predicted_surface.empty()){
        RCLCPP_ERROR(node_->get_logger(), "No surface provided");
        return BT::NodeStatus::FAILURE;
    }

    // ---- Step 2) Check that predicted_surfaces is not already checked ----

    // Define the stream to read the chars of predicted_surface
    std::stringstream ss(checked_surfaces);
    std::string surface_item;

    // Iterate on each item separated by ';' of checked_surfaces
    while(std::getline(ss, surface_item, ';')){
        // Check if the furniture is in the string-list
        if (surface_item == predicted_surface) {
            RCLCPP_WARN(node_->get_logger(), "[%s] Surface '%s' already checked!",this->name().c_str(), predicted_surface.c_str());
            return BT::NodeStatus::FAILURE;
        }
    }

    // ---- Step 3) Read the previous pose of the furniture wrt the frame "/map", saved in phase 1 (learning) ----

    // Create variable t that can hold messages of type TransformStamped
    geometry_msgs::msg::TransformStamped t;

    // Read the pose of the predicted_surface
    try{
        t= tf_buffer_->lookupTransform("map", predicted_surface, tf2::TimePointZero);
    }
    // If the position of the object is not in the buffer => FAILURE
    catch(const tf2::TransformException& ex) {
        RCLCPP_ERROR(node_->get_logger(), "Could not find frame %s: %s", predicted_surface.c_str(), ex.what());
        
        // Add the surface in checked_surfaces to avoid infinite loop
        if(!checked_surfaces.empty())
            checked_surfaces += ';';
        checked_surfaces+= predicted_surface;
        this->setOutput("checked_surfaces", checked_surfaces);

        return BT::NodeStatus::FAILURE;
    }

    // ---- Step 4) Convert the pose read of the furniture into a reachable standoff PoseStamped ----

    
    // Create a variable of type PoseStamped
    geometry_msgs::msg::PoseStamped goal;

    // Set the frame the coordinates are measured in, in this case in relation to "map"
    goal.header.frame_id = "map";

    // Set timestamp to the current time
    goal.header.stamp = node_->get_clock()->now();

    // Copy the x and y cooridnates and the rotation of the objects frame
    goal.pose.position.x = t.transform.translation.x;
    goal.pose.position.y = t.transform.translation.y;
    goal.pose.position.z = 0.0; //moves only in the plan
    goal.pose.orientation = t.transform.rotation;
    

    /*
    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "map";
    goal.header.stamp = node_->get_clock()->now();

    const double surface_x = t.transform.translation.x;
    const double surface_y = t.transform.translation.y;
    constexpr double standoff = 0.50; // meters in front of the furniture center (outside Nav2 obstacle costmap)

    try {
        // Read current robot pose to approach the surface from TIAGo's side
        geometry_msgs::msg::TransformStamped robot_t =
            tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);

        const double robot_x = robot_t.transform.translation.x;
        const double robot_y = robot_t.transform.translation.y;
        const double dx = robot_x - surface_x;
        const double dy = robot_y - surface_y;
        const double dist = std::hypot(dx, dy);
        if (dist > standoff) {
            // Place goal 'standoff' meters before the surface center
            goal.pose.position.x = surface_x + (dx / dist) * standoff;
            goal.pose.position.y = surface_y + (dy / dist) * standoff;
        } else {
            // Tiago is already close enough: stay at current position instead of driving into the obstacle
            goal.pose.position.x = robot_x;
            goal.pose.position.y = robot_y;
        }
        goal.pose.position.z = 0.0;

        // Orient TIAGo to face the furniture center
        const double yaw = std::atan2(surface_y - goal.pose.position.y,
                                    surface_x - goal.pose.position.x);
        goal.pose.orientation.x = 0.0;
        goal.pose.orientation.y = 0.0;
        goal.pose.orientation.z = std::sin(yaw * 0.5);
        goal.pose.orientation.w = std::cos(yaw * 0.5);
    } catch (const tf2::TransformException& ex) {
        RCLCPP_WARN(node_->get_logger(),
                    "[%s] Could not lookup base_link for standoff (%s), falling back to surface center",
                    this->name().c_str(), ex.what());
        goal.pose.position.x = surface_x;
        goal.pose.position.y = surface_y;
        goal.pose.position.z = 0.0;
        goal.pose.orientation = t.transform.rotation;
    }*/

    // If the robot is already at the surface, use its current pose as goal (avoids useless maneuvers)
    try {
        auto r = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);
        if (std::hypot(goal.pose.position.x - r.transform.translation.x,
                       goal.pose.position.y - r.transform.translation.y) < 0.6) {
            goal.pose.position.x = r.transform.translation.x;
            goal.pose.position.y = r.transform.translation.y;
            goal.pose.orientation = r.transform.rotation;
        }
    } catch (const tf2::TransformException& ex) {
        RCLCPP_WARN(node_->get_logger(), "%s", ex.what());
    }

    // ---- Step 5) Publish the pose to reach on the topic (and on target_surface_pose port)

    // Publishes the goal (the pose of the targeted furniture) to the topic
    goal_pub_->publish(goal);

    // Adds the goal to the blackboard
    this->setOutput("target_surface_pose", goal);

    // Log which object the goal was published for, and what the destination of the goal is
    RCLCPP_INFO(node_->get_logger(), "Published goal for %s at (%.2f, %.2f)", predicted_surface.c_str(), goal.pose.position.x, goal.pose.position.y);

    // The goal was published successfully
    return BT::NodeStatus::SUCCESS;
}

// Register this class as a BehaviorTree.ROS2 plugin matching the XML tag name
CreateRosNodePlugin(PublishSurfaceToReachBehavior, "PublishSurfaceToReachBehavior");