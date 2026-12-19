cmake_minimum_required(VERSION 3.5)
project(tiago_the_explorer)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(behaviortree_ros2 REQUIRED)
find_package(btcpp_ros2_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(gazebo_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(robot_swiss_knife_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
pkg_check_modules(SWIPL REQUIRED swipl)
pkg_check_modules(TINYXML2 REQUIRED tinyxml2)

set(THIS_PACKAGE_DEPS
    behaviortree_ros2::behaviortree_ros2
    ${btcpp_ros2_interfaces_TARGETS}
    ${std_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${vision_msgs_TARGETS}
    ${gazebo_msgs_TARGETS}
    ${robot_swiss_knife_msgs_TARGETS}
    ${tf2_TARGETS}
    ${tf2_ros_TARGETS}
    tf2_geometry_msgs::tf2_geometry_msgs
    rclcpp_action::rclcpp_action
    ${control_msgs_TARGETS}
    ${trajectory_msgs_TARGETS}
)

include_directories(include)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Object.msg"
  "srv/PredictPlacementSurface.srv"
  DEPENDENCIES
    geometry_msgs
    vision_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

#############################################
# Gazebo model states subscription behaviour
#############################################
add_library(model_states_sub_plugin SHARED src/behaviours/model_states_sub_behaviour.cpp)
target_compile_definitions(model_states_sub_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(model_states_sub_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")

#############################################
# Gazebo bounding box subscription behaviour
#############################################
add_library(bbox_sub_plugin SHARED src/behaviours/bbox_sub_behaviour.cpp)
target_compile_definitions(bbox_sub_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(bbox_sub_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")

#############################################################
# Behaviour for checking whether an object is near the robot
#############################################################
add_library(check_object_nearby_plugin SHARED src/behaviours/check_object_nearby_behaviour.cpp)
target_compile_definitions(check_object_nearby_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(check_object_nearby_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")

##################################################
# Behaviour for calculating the values of symbols
##################################################
add_library(calculate_symbol_values_plugin SHARED
    src/behaviours/calculate_symbol_values_behaviour.cpp
    src/symbol_library.cpp)
target_compile_definitions(calculate_symbol_values_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(calculate_symbol_values_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")

##################################################
# Behaviour for updating a robot's knowledge base
##################################################
add_library(update_kb_plugin SHARED src/behaviours/update_kb_behaviour.cpp)
target_compile_definitions(update_kb_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(update_kb_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")

#############################################
# Behaviour for publishing object transforms
#############################################
add_library(store_object_poses_plugin SHARED src/behaviours/store_object_poses_behaviour.cpp)
target_compile_definitions(store_object_poses_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(store_object_poses_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")

#############################################################
# Behaviour for checking whether all objects have been found
#############################################################
add_library(check_exploration_done_plugin SHARED src/behaviours/check_exploration_done_behaviour.cpp)
target_compile_definitions(check_exploration_done_plugin PRIVATE BT_PLUGIN_EXPORT)
target_include_directories(check_exploration_done_plugin PRIVATE ${TINYXML2_INCLUDE_DIRS})
target_link_directories(check_exploration_done_plugin PRIVATE ${TINYXML2_LIBRARY_DIRS})
target_link_libraries(check_exploration_done_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}" ament_index_cpp::ament_index_cpp ${TINYXML2_LIBRARIES})

#  ---- ASSIGNMENT 4 ----

# add_library(<behavior_plugin_label> SHARED <path_to_plugin_cpp>) -> compiles the C++ file (.cpp) into a shared library (.so)
# target_compile_definitions(<behavior_plugin_label> PRIVATE <macro_defined_in_CreateRosNodePlugin>) -> enables the macro defined in CreateRosNodePlugin() to export the class outside the ".so" file
# target_link_libraries(<behavior_plugin_label> ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}") -> links the created plugin with all ROS2 dependencies and custom messages (defined in cpp_typesupport_target)

# Adding the select_next_target behavior
add_library(select_next_target_plugin SHARED src/behaviours/select_next_target_behaviour.cpp)
target_compile_definitions(select_next_target_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(select_next_target_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")

# Adding the publish_target_pose behavior
add_library(publish_target_pose_plugin SHARED src/behaviours/publish_target_pose_behaviour.cpp)
target_compile_definitions(publish_target_pose_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(publish_target_pose_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")

# Adding the check_target_reached behavior
add_library(check_target_reached_plugin SHARED src/behaviours/check_target_reached_behaviour.cpp)
target_compile_definitions(check_target_reached_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(check_target_reached_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")

# Adding the set target pose behavior
add_library(set_target_pose_plugin SHARED src/behaviours/set_target_pose_behaviour.cpp)
target_compile_definitions(set_target_pose_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(set_target_pose_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")

# Adding the custom navigation behavior
add_library(custom_navigate_plugin SHARED src/behaviours/custom_navigate_behaviour.cpp)
target_compile_definitions(custom_navigate_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(custom_navigate_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}" Eigen3::Eigen)

# Adding frontier goal selection behavior
add_library(select_frontier_goal_plugin SHARED src/behaviours/select_frontier_goal_behaviour.cpp)
target_compile_definitions(select_frontier_goal_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(select_frontier_goal_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")


# ---- FINAL PROJECT (Task 1.3) ----

# Adding infer knowledge behavior + setup of Prolog environment
add_library(infer_knowledge_plugin SHARED src/behaviours/infer_knowledge_behaviour.cpp)
target_compile_definitions(infer_knowledge_plugin PRIVATE BT_PLUGIN_EXPORT)
target_include_directories(infer_knowledge_plugin PRIVATE ${SWIPL_INCLUDE_DIRS} ${TINYXML2_INCLUDE_DIRS})
target_link_directories(infer_knowledge_plugin PRIVATE ${SWIPL_LIBRARY_DIRS} ${TINYXML2_LIBRARY_DIRS})
target_link_libraries(infer_knowledge_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}" ament_index_cpp::ament_index_cpp ${SWIPL_LIBRARIES} ${TINYXML2_LIBRARIES})
set_target_properties(infer_knowledge_plugin PROPERTIES BUILD_RPATH "${SWIPL_LIBRARY_DIRS}" INSTALL_RPATH "${SWIPL_LIBRARY_DIRS}" INSTALL_RPATH_USE_LINK_PATH TRUE )

# ---- FINAL PROJECT (Task 2) ----

# Build the behavior that publishes confirmed placement training samples.
add_library(publish_training_sample_plugin SHARED
  src/behaviours/publish_training_sample_behaviour.cpp
  src/symbol_library.cpp)
target_compile_definitions(publish_training_sample_plugin PRIVATE BT_PLUGIN_EXPORT)
target_include_directories(publish_training_sample_plugin PRIVATE ${TINYXML2_INCLUDE_DIRS})
target_link_directories(publish_training_sample_plugin PRIVATE ${TINYXML2_LIBRARY_DIRS})
target_link_libraries(publish_training_sample_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}" ament_index_cpp::ament_index_cpp ${TINYXML2_LIBRARIES})

# Behaviour that queries /predict_placement_surface to select the best unchecked surface (p4)
add_library(predict_surface_plugin SHARED src/behaviours/predict_surface_behaviour.cpp src/symbol_library.cpp)
target_compile_definitions(predict_surface_plugin PRIVATE BT_PLUGIN_EXPORT)
target_include_directories(predict_surface_plugin PRIVATE ${TINYXML2_INCLUDE_DIRS})
target_link_directories(predict_surface_plugin PRIVATE ${TINYXML2_LIBRARY_DIRS})
target_link_libraries(predict_surface_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}" ament_index_cpp::ament_index_cpp ${TINYXML2_LIBRARIES})

# Behaviour that publishes the TF pose of the predicted surface to Nav2 (p6)
add_library(publish_surface_to_reach_plugin SHARED src/behaviours/publish_surface_to_reach_behaviour.cpp)
target_compile_definitions(publish_surface_to_reach_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(publish_surface_to_reach_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")

# Behaviour that checks whether the target object is on the predicted surface (p7)
add_library(check_target_on_surface_plugin SHARED src/behaviours/check_target_on_surface_behaviour.cpp)
target_compile_definitions(check_target_on_surface_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(check_target_on_surface_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")


# ---- FINAL PROJECT (Task 3) ----

# Behaviour that points Tiago's arm towards the detected target object
add_library(point_at_object_plugin SHARED src/behaviours/point_at_object_behaviour.cpp)
target_compile_definitions(point_at_object_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(point_at_object_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")

# Behaviour that check if Tiago's camera has detected the target object
add_library(check_object_seen_in_camera_plugin SHARED src/behaviours/check_object_seen_in_camera_behaviour.cpp)
target_compile_definitions(check_object_seen_in_camera_plugin PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(check_object_seen_in_camera_plugin ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")

##################
# Behaviour trees
##################
add_executable(tree_executor src/tree_executor.cpp)
target_link_libraries(tree_executor ${THIS_PACKAGE_DEPS})

install(TARGETS
  model_states_sub_plugin
  bbox_sub_plugin
  check_object_nearby_plugin
  calculate_symbol_values_plugin
  update_kb_plugin
  store_object_poses_plugin
  check_exploration_done_plugin
  select_next_target_plugin
  publish_target_pose_plugin
  check_target_reached_plugin
  set_target_pose_plugin
  custom_navigate_plugin
  select_frontier_goal_plugin
  infer_knowledge_plugin
  publish_training_sample_plugin
  predict_surface_plugin
  publish_surface_to_reach_plugin
  check_target_on_surface_plugin
  point_at_object_plugin
  check_object_seen_in_camera_plugin
  tree_executor
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  model_states_sub_plugin
  bbox_sub_plugin
  check_object_nearby_plugin
  calculate_symbol_values_plugin
  update_kb_plugin
  store_object_poses_plugin
  check_exploration_done_plugin
  select_next_target_plugin
  publish_target_pose_plugin
  check_target_reached_plugin
  set_target_pose_plugin
  custom_navigate_plugin
  select_frontier_goal_plugin
  infer_knowledge_plugin
  publish_training_sample_plugin
  predict_surface_plugin
  publish_surface_to_reach_plugin
  check_target_on_surface_plugin
  point_at_object_plugin
  check_object_seen_in_camera_plugin
  LIBRARY DESTINATION share/${PROJECT_NAME}/bt_plugins
  ARCHIVE DESTINATION share/${PROJECT_NAME}/bt_plugins
  RUNTIME DESTINATION share/${PROJECT_NAME}/bt_plugins
)

install(DIRECTORY
  launch
  config
  worlds
  behaviour_trees
  ontology
  prolog
  DESTINATION share/${PROJECT_NAME}
)

# Install the external ROS 2 python nodes so it can be started with ros2 run
install(PROGRAMS
  scripts/learning_node.py
  scripts/camera_perception_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
