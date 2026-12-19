/* TASK 3 - FINAL PROJECT

    Cpp file of the behavior that, when Tiago finds the target object on the furniture, points to it for few seconds, before moving to the next item

    See:
        - https://moveit.picknik.ai/main/api/html/follow__joint__trajectory__controller__handle_8cpp_source.html
        - https://docs.ros.org/en/noetic/api/control_msgs/html/action/FollowJointTrajectory.html
        - https://docs.ros.org/en/noetic/api/trajectory_msgs/html/msg/JointTrajectoryPoint.html
        - https://cyberbotics.com/doc/guide/tiago-steel?version=R2023a

    Uses AI for:
        - Finding Tiago's arm joint rest positions using `ros2 topic echo /joint_states --once`
        - Setting target joint rotation angles for Tiago's arm
        - Finding documentation and understanding how to construct messages and service requests to point accurately at the object
        - General support for refining and debugging the code
*/


// Include the header file with the signature of the method of this behaviour
#include "tiago_the_explorer/behaviours/point_at_object_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <thread>

// Constructor
PointAtObjectBehavior::PointAtObjectBehavior(const std::string& name, const NodeConfig& conf, const RosNodeParams& params): SyncActionNode(name, conf), node(params.nh)
{
    // Creates the TF buffer 
    tf_buffer= std::make_unique<tf2_ros::Buffer>(node->get_clock());
    
    // Creates the listener that subscribes to the TF topic and writes them into the buffer
    tf_listener= std::make_shared<tf2_ros::TransformListener>(*tf_buffer);
    
    // Create the "bridge" with the service node to invoke = client
    arm_Tiago_client= rclcpp_action::create_client<control_msgs::action::FollowJointTrajectory>(node, "/arm_controller/follow_joint_trajectory");    

    // Create the publisher to send messages on the topic with NAV2 to stop Tiago's patrolling
    stop_nav_publisher= node->create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 10);

}

// Declares the blackboard ports for the behaviour tree used
PortsList PointAtObjectBehavior::providedPorts()
{
    /* Input ports:
- target_object: target object that must be detect on the furniture
- latest_objects: list of objects in Gazebo
    */
    return { 
        InputPort<std::string>("target_object"),
        InputPort<std::vector<tiago_the_explorer::msg::Object>>("latest_objects")
    };
}

// Move Tiago's arm to point to the target object
NodeStatus PointAtObjectBehavior::tick()
{

    /*  Steps:
            1) Read the target_object and latest_object
            2) Check that target_object belongs to latest_object
            3) Stop Tiago's patrolling
            4) Convert the position of target_object from '/map' to Tiago's frame
            5) Compute pointing joint angles
            6) Build and send the 5-waypoint trajectory 
    */

    // ---- Step 1) Read the target_object and latest_objects (ports for performing the tasks) ----
    
    // Define 3 empty strings and a Fluent array
    std::string target_object;
    std::vector<tiago_the_explorer::msg::Object> latest_objects;

    // Read from the port + safety check that the values used are effectively stored into the ports used
    if (!this->getInput("target_object", target_object) || !this->getInput("latest_objects", latest_objects)){
        
        // ERROR: ports empty => FAILURE
        RCLCPP_ERROR(this->node->get_logger(),"[%s] Missing or invalid input port 'target_object' or 'latest_objects'",this->name().c_str());
        return BT::NodeStatus::FAILURE;  
    }

    // Check that the ports provided are not empty
    if(target_object.empty() || latest_objects.empty()){
        RCLCPP_ERROR(node->get_logger(), "No objects provided");
        return BT::NodeStatus::FAILURE;
    }

    // ---- Step 2) Check that target_object belongs to latest_object ----

    // Search the target object in the list by using an iterator
    auto it= std::find_if(latest_objects.begin(), latest_objects.end(), 
                        [&target_object](const auto& obj) { return obj.name == target_object; });

    // Check that the target is effectively found
    if(it==latest_objects.end()){

        // ERROR: target not find in latest_objects => FAILURE
        RCLCPP_ERROR(this->node->get_logger(),"[%s] Missing 'target_object' in 'latest_objects' list.",this->name().c_str());
        return BT::NodeStatus::FAILURE;  
    }

    // ---- Step 3) Stop Tiago's patrolling ----
    try {
        // Extract the current Transform of Tiago from TF
        auto robot_tf = tf_buffer->lookupTransform("map", "base_link", tf2::TimePointZero);

        // Define the message to send to NAV2 controller to stop Tiago's movement
        geometry_msgs::msg::PoseStamped stop_pose;
        stop_pose.header.frame_id = "map";
        stop_pose.header.stamp = node->now();
        stop_pose.pose.position.x = robot_tf.transform.translation.x;
        stop_pose.pose.position.y = robot_tf.transform.translation.y;
        stop_pose.pose.position.z = 0.0;
        stop_pose.pose.orientation = robot_tf.transform.rotation;

        // Send the command to NAV to stop Tiago (using the topic /goal_pose)
        stop_nav_publisher->publish(stop_pose);

        // Sleep for 1.5s to wait that Tiago effectively stops
        std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    } catch (const tf2::TransformException& ex) {
        // Cannot stop Tiago => FAILURE
        RCLCPP_WARN(node->get_logger(), "[%s] Could not publish stop pose: %s", name().c_str(), ex.what());
        return BT::NodeStatus::FAILURE;
    }

    // ---- Step 4) Convert the position of target_object from '/map' to 'base_link' frame ----

    // Define the target object wrt '/map' frame
    geometry_msgs::msg::PoseStamped target_object_map;
    target_object_map.header.frame_id= "map";
    target_object_map.header.stamp= rclcpp::Time(0);  //=>latest available TF
    target_object_map.pose= it->pose; //=>extract the pose from Gazebo

    // Convert the pose of the target from 'map' to 'base_link' => using method transform() of tf buffer
    // => after that convert it from 'base_link' to the shoulder reference
    geometry_msgs::msg::PoseStamped target_object_base_link;
    geometry_msgs::msg::TransformStamped shoulder_frame;
    try {
        target_object_base_link= tf_buffer->transform(target_object_map, "base_link"); //=> automatic conversion
        shoulder_frame= tf_buffer->lookupTransform("base_link", "arm_1_link", tf2::TimePointZero);
    } catch (const tf2::TransformException& ex) {
        // ERROR => FAILURE
        RCLCPP_ERROR(node->get_logger(), "[%s] TF map->base_link failed: %s", name().c_str(), ex.what());
        return BT::NodeStatus::FAILURE;
    }

    // Save the spatial position of the target wrt to Tiago's frame
    double x_target_bl = target_object_base_link.pose.position.x; // + => in front of, - => behind Tiago
    double y_target_bl = target_object_base_link.pose.position.y; // + => left, - => right of Tiago
    double z_target_bl = target_object_base_link.pose.position.z; // height from the ground

    // ---- Step 5) Compute pointing joint angles ----
    
    // Extract the different coordinates from the shoulder => compute the rotation wrt to it
    double dx= x_target_bl - shoulder_frame.transform.translation.x;
    double dy= y_target_bl - shoulder_frame.transform.translation.y;
    double dz= z_target_bl - shoulder_frame.transform.translation.z;

    // Compute the rotational angle (yaw -> wrt the vertical axis = artan(y,x) by definition)
    // yaw=0 => target straight ahead, yaw>0 => target on the left, yaw<0 => target on the right
    double yaw= std::atan2(dy, dx); 

    // Compute the horizontal gap
    double horizontal= std::max(0.1, std::hypot(dx, dy) - 0.125);  //=> arm_2 is 0.125m ahead of arm_1

    // Joint 1 of the arm = horizontal shoulder = rotates the entire arm to the right/left (around the vertical axis)
    // Shoulder resting position = extended vertically => rotate by 90° (1.57rad) + the angular position of the target (yaw angle)
    double arm_joint1= std::clamp(1.57 + yaw, 0.1, 2.65); //safety limit= [0.1, 2.65]

    // Joint 2 of the arm = vertical shoulder = raises and lowers the arm
    // The hand must pass above the TOP of the object (beer is tall)
    double top_z = it->bbox.center.position.z + it->bbox.size.z / 2.0;
    double shoulder_z = shoulder_frame.transform.translation.z;  // base_link is on the floor
    double arm_joint2 = std::clamp(std::atan2(top_z + 0.22 - shoulder_z, horizontal), 0.45, 1.00);

    // DEBUG
    RCLCPP_INFO(node->get_logger(), "[%s] d=(%.2f, %.2f, %.2f) -> arm1=%.2f, arm2=%.2f", name().c_str(), dx, dy, dz, arm_joint1, arm_joint2);

    // ---- Step 6) Build and send the 9-waypoint trajectory ----

    // Check that arm's controller (service node) is available -> wait for 3sec
    if(!arm_Tiago_client->wait_for_action_server(std::chrono::seconds(3))){
        RCLCPP_ERROR(node->get_logger(), "[%s] arm_controller action server not available", name().c_str());
        return BT::NodeStatus::FAILURE;
    }

    // Initialize the variable on which store the command goal to the server
    control_msgs::action::FollowJointTrajectory::Goal goal_command_arm;
    
    // Set the joint's names of Tiago's arm
    goal_command_arm.trajectory.joint_names= {"arm_1_joint", "arm_2_joint", "arm_3_joint", "arm_4_joint", "arm_5_joint", "arm_6_joint", "arm_7_joint"};

    // Define the "resting points" of the arm -> coordinates of the Tiago's joints when the arm is in rest position
    // => detected by using the command: ros2 topic echo /joint_states --once
    std::vector<double> resting_pose_arm= {0.50, -1.34, -0.48, 1.94, -1.49, 1.37, 0.00};

    // Define a lift pose to raise the arm before rotate it => avoid to go against the table
    std::vector<double> safe_lift_pose_arm= {0.50, 0.85, -1.57, 1.60, 0.00, 0.00, 0.00};

    // Define final pointing pose (extend high, then lower only the shoulder)
    std::vector<double> pointing_pose_arm = {arm_joint1, arm_joint2, -1.57, 0.00, 0.00, 0.00, 0.00};

    // Define the 5-waypoint trajectory
    goal_command_arm.trajectory.points.push_back(createTrajectoryPoint(safe_lift_pose_arm,  2));  // 1) lift
    goal_command_arm.trajectory.points.push_back(createTrajectoryPoint(pointing_pose_arm,   5));  // 2) point
    goal_command_arm.trajectory.points.push_back(createTrajectoryPoint(pointing_pose_arm,   8));  // 3) hold
    goal_command_arm.trajectory.points.push_back(createTrajectoryPoint(safe_lift_pose_arm, 11));  // 4) retract
    goal_command_arm.trajectory.points.push_back(createTrajectoryPoint(resting_pose_arm,   14));  // 5) tuck

    // Send the trajectory created to the arm's controller (service node) and wait for its reply
    auto goal_command_future= arm_Tiago_client->async_send_goal(goal_command_arm);
    if (goal_command_future.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
        RCLCPP_ERROR(node->get_logger(), "[%s] Failed to send arm goal", name().c_str());
        return BT::NodeStatus::FAILURE;
    }

    // Wait the server's reply and store it and check that the service node has replied correctly
    auto current_goal_handle= goal_command_future.get();
    if (!current_goal_handle){
        RCLCPP_ERROR(node->get_logger(), "[%s] Arm goal rejected", name().c_str());
        return BT::NodeStatus::FAILURE;
    }

    // Get server's result obtained and wait that the pointing movement finishes
    try {
        auto result_arm_movement = arm_Tiago_client->async_get_result(current_goal_handle);
        if (result_arm_movement.wait_for(std::chrono::seconds(60)) != std::future_status::ready) {
            RCLCPP_WARN(node->get_logger(), "[%s] Arm trajectory: no result after 60 s", name().c_str());
            return BT::NodeStatus::FAILURE;
        }
        auto res = result_arm_movement.get();
        if (res.code != rclcpp_action::ResultCode::SUCCEEDED) {
            RCLCPP_WARN(node->get_logger(), "[%s] Arm trajectory failed: %s", name().c_str(), res.result->error_string.c_str());
        }
    } catch (const std::exception& ex) {
        RCLCPP_WARN(node->get_logger(), "[%s] No arm result (%s), waiting for the arm to finish", name().c_str(), ex.what());
        std::this_thread::sleep_for(std::chrono::seconds(30));
    }

    // HERE: operation completed! => give back the control to NAV2 to continue with the patrolling
    RCLCPP_INFO(node->get_logger(), "[%s] Pointed at %s (yaw=%.2f rad) -> SUCCESS", name().c_str(), target_object.c_str(), yaw);
    return BT::NodeStatus::SUCCESS;    
}


// Utility function to compute the points of the Tiago's joints to reach in the pointing process
trajectory_msgs::msg::JointTrajectoryPoint PointAtObjectBehavior::createTrajectoryPoint(
    const std::vector<double> &positions, //= coordinates of the joint positions to reach
    int time_from_start_sec) const //= time on which mantaining the positions when reached
{
    trajectory_msgs::msg::JointTrajectoryPoint points;
    points.positions= positions;
    points.time_from_start= rclcpp::Duration::from_seconds(time_from_start_sec);
    return points;
}

// Register this class as a BehaviorTree.ROS2 plugin matching the XML tag name
CreateRosNodePlugin(PointAtObjectBehavior, "PointAtObjectBehavior");