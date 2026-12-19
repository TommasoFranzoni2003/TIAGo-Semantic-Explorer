/* OPTIONAL TASK 2 - Frontier Goal Selection
  
  AI used in explanation of frontier selection process to support code development and to optimize it

  ############################################################################################################################
  # RE-USED IN TASK 1 - FINAL PROJECT
  # 
  # Navigation and exploration of Tiago
  # => selects the frontiers on the map to guide Tiago into exploring the room
  # => Tiago reaches various pieces of furniture one by one, generating new runtime events based on which Prolog can update the KB
  #
  ############################################################################################################################
*/

/*
  WORKFLOW SUMMARY (SelectFrontierGoalBehavior):
  1) Invoke mapCallback() -> saves the latest '/map' grid in the background
  2) Start tick() -> ensure ROS is up, read ports, subscribe to '/map' and creates the '/goal_pose' publisher
  3) Look up TIAGo's current (x, y) pose in "map" (fails if TF isn't ready)
  4) Grabs a thread-safe snapshot of the latest '/map' (fails if no valid map yet)
      => tick() can operate on a consistent "snapshot" of the grid, while mapCallback() can remain free to receive new updates
  5) Check if Tiago has already an active goal, is still far enough away, the cell is free, and the timeout has not expired 
        => goal still valid => keep it (without republishing to NAV2) and return SUCCESS 
     Else if timed out => NAV2 failed to reach that point in time => adds it to failed_goals_
     Then => clears the active goal to pick a new one
  6) Scan the grid (every 2nd cell) to find the candidates with the following characteristics:
      - free cells (=0) next to "unknown" space (<0 eg =-1)
      - enough obstacle clearance
      - not near failed_goals_
      - not already reached
  7) Picks the closest valid frontier cell from the candidates selected
      => saves it as active_goal_, starts the timeout clock, publishes it once to '/goal_pose' (NAV2), writes it to "frontier_goal", and returns SUCCESS (if none exist, clears failed_goals_ to retry and returns FAILURE)
*/
#include "tiago_the_explorer/behaviours/select_frontier_goal_behaviour.hpp"

#include <behaviortree_ros2/plugins.hpp>
#include <cmath>
#include <limits>
#include <algorithm>

// initialises SyncActionNode and creates buffer and listener
// sync action nodes runs with tick and immediately returns SUCCESS or FAILURE
// sync action nice here because we want direct decision for frontier
// same as all other behaviors
SelectFrontierGoalBehavior::SelectFrontierGoalBehavior(
  const std::string & name,
  const BT::NodeConfig & config,
  const BT::RosNodeParams & params)
: BT::SyncActionNode(name, config), node_(params.nh)
{
  // Instantiate the listener
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
}


// --- Step 1) Save the incoming occupancy grid as the latest map (save the latest so its ready when tick() runs) ---
void SelectFrontierGoalBehavior::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  // Exclusive access to the occupancy_grid (shared)
  std::lock_guard<std::mutex> lock(map_mutex_);

  // Update the latest map to use it for the perception process 
  latest_map_ = msg; //(pointer)

  // Automatic unlock 
}


// Implement the logic of the following node
BT::NodeStatus SelectFrontierGoalBehavior::tick()
{
  // ----- Step 2) Start tick() method and setup all the environment needed -----
  
  // Safety check -> if ROS2 closed => stop immediately!
  if (!rclcpp::ok()) {
    return BT::NodeStatus::FAILURE;
  }

  // Read the topic on which reading the updates of the map (+ Safety-check)
  std::string map_topic = "/map";
  getInput("map_topic", map_topic);
  if (map_topic.empty()) {
    map_topic = "/map";
  }

  // Create a subscriber to the map topic, if we don't have one yet or the topic name changed (LAZY approach)
  if (!map_sub_ || subscribed_topic_ != map_topic) {
    subscribed_topic_ = map_topic;
    map_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
      subscribed_topic_, rclcpp::QoS(1).transient_local().reliable(), //subscribe to the topic "map" by using QoS
      std::bind(&SelectFrontierGoalBehavior::mapCallback, this, std::placeholders::_1));
  }

  // Read the thresholds to be used
  double reach_threshold = 0.6;
  getInput("reach_threshold", reach_threshold);
  double min_clearance = 0.425;
  getInput("min_obstacle_clearance", min_clearance);

  // Read Nav2 goal topic from the blackboard-port
  std::string goal_topic = "/goal_pose";
  getInput("goal_topic", goal_topic);
  if (goal_topic.empty()) {
    goal_topic = "/goal_pose";
  }

  // Create the publisher to comunicate the goal to NAV2 (Lazy approach)
  if (!goal_pub_ || published_goal_topic_!=goal_topic) {
    published_goal_topic_ = goal_topic;
    goal_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
      published_goal_topic_, 10);
  }

  // Read timeout threshold before blacklisting an unreached frontier and the anti-stall timeout
  double goal_timeout_sec = 20.0;
  getInput("goal_timeout_sec", goal_timeout_sec);
  double stall_timeout_sec = 5.0;
  getInput("stall_timeout_sec", stall_timeout_sec);

  // Check if we took a goal pose that we have already failed to reach
  geometry_msgs::msg::PoseStamped failed_goal;
  if (getInput("failed_goal", failed_goal)) {

    // Read the failed goal's x and y coordinates in meters
    const double fx = failed_goal.pose.position.x;
    const double fy = failed_goal.pose.position.y;

    // Skip empty/default (0,0) poses unless a frame_id was actually set
    if (!failed_goal.header.frame_id.empty() || std::hypot(fx, fy)>1e-6) {
      
      // Assume we haven't saved this spot yet, until we find a close match in failed_goals_
      bool already_recorded = false;
      for (const auto & fg : failed_goals_) {

        // If we already saved a failed point within 0.5 m, don't add a near-duplicate
        if (std::hypot(fx - fg.first, fy - fg.second) < 0.5) {
          already_recorded = true;
          break;
        }
      }

      // Save this (x,y) pair so later frontier scans skip nearby cells
      if (!already_recorded) {
        failed_goals_.emplace_back(fx, fy);
      }
      
      // If our current active_goal_ matches this failed spot, clear it so we pick a new one
      if (has_active_goal_ && std::hypot(active_goal_.pose.position.x - fx, active_goal_.pose.position.y - fy) < 0.5){
        has_active_goal_ = false;
      }
    }
  }

  // --- Step 3) Lookup TIAGo's current pose in map frame ---
  
  // Create a container to hold position and rot transform for tiago
  geometry_msgs::msg::TransformStamped tf_map_base;
  try {
    // we try to basically get tiago position if its already published
    tf_map_base = tf_buffer_->lookupTransform("map", "base_footprint", tf2::TimePointZero);
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 1000,
      "SelectFrontierGoalBehavior TF lookup failed: %s", ex.what());
    return BT::NodeStatus::FAILURE;
  }

  // Update the container previously done with the pose information found in map frame
  const double rx = tf_map_base.transform.translation.x;
  const double ry = tf_map_base.transform.translation.y;


  // --- Step 4) Copy latest occupancy grid ---
  
  // Prepare shared pointer to hold snapshot of occupancy grid (NB: lock is necessary)
  nav_msgs::msg::OccupancyGrid::SharedPtr map_copy;
  {
    std::lock_guard<std::mutex> lock(map_mutex_);
    map_copy = latest_map_;
  }

  // Check if we actually have a valid map -> if not => return FAILURE
  if (!map_copy || map_copy->data.empty() || map_copy->info.resolution <= 0.0) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 1000,
      "SelectFrontierGoalBehavior waiting for valid /map data");
    return BT::NodeStatus::FAILURE;
  }

  // --- Step 5) If we already have an active goal, check if we've reached it, if it became occupied, or if it timed out ---
  if (has_active_goal_) {
    // We already have an active goal => check what goal's distance is
    const double dx = active_goal_.pose.position.x - rx;
    const double dy = active_goal_.pose.position.y - ry;
    const double dist = std::hypot(dx, dy);

    // Convert active goal's coordinates back to grid cells
    const int gx = static_cast<int>(std::floor((active_goal_.pose.position.x - map_copy->info.origin.position.x) / map_copy->info.resolution));
    const int gy = static_cast<int>(std::floor((active_goal_.pose.position.y - map_copy->info.origin.position.y) / map_copy->info.resolution));

    // Get map size in rows and columns
    const int w = static_cast<int>(map_copy->info.width);
    const int h = static_cast<int>(map_copy->info.height);

    // Consider cell blocked only if out of bounds or real obstacle (>= 50)
    bool cell_blocked = true;
    if (gx >= 0 && gx < w && gy >= 0 && gy < h) {
      const int8_t val = map_copy->data[static_cast<size_t>(gy) * w + gx];
      cell_blocked = (val >= 50);
    }

    // Update stall tracker whenever TIAGo moves at least 10 cm from its last progress point
    if (std::hypot(rx - last_progress_x_, ry - last_progress_y_) >= 0.10) {
      last_progress_x_ = rx;
      last_progress_y_ = ry;
      last_progress_time_ = node_->now();
    }

    const double elapsed= (node_->now() - goal_start_time_).seconds();
    const double stalled_sec= (node_->now() - last_progress_time_).seconds();

    // Keep active goal while moving toward it, free of obstacles, within timeouts, and not stalled
    if (dist>reach_threshold && !cell_blocked && elapsed<goal_timeout_sec && stalled_sec<stall_timeout_sec){
      RCLCPP_INFO_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 2000,
        "[FRONTIER] Moving to (%.2f, %.2f): dist=%.2fm, elapsed=%.1f/%.1fs, stalled=%.1f/%.1fs",
        active_goal_.pose.position.x, active_goal_.pose.position.y,
        dist, elapsed, goal_timeout_sec, stalled_sec, stall_timeout_sec);
      active_goal_.header.stamp = node_->now();
      setOutput("frontier_goal", active_goal_);
      return BT::NodeStatus::SUCCESS;
    }

    // Log exact reason for switching goal
    if (dist <= reach_threshold) {
      
      // Frontier reached
      RCLCPP_INFO(node_->get_logger(),"[FRONTIER] Reached (%.2f, %.2f) -> marking area as visited",active_goal_.pose.position.x, active_goal_.pose.position.y);
    
    } else if (stalled_sec >= stall_timeout_sec) {
      
      // Stalled in the frontier point for >5s
      RCLCPP_WARN(node_->get_logger(),"[FRONTIER] Stalled for %.1fs on (%.2f, %.2f) -> blacklisting immediately",stalled_sec, active_goal_.pose.position.x, active_goal_.pose.position.y);
    
    } else if (elapsed >= goal_timeout_sec) {

      // Timeout triggers
      RCLCPP_WARN(node_->get_logger(),"[FRONTIER] Timed out after %.1fs on (%.2f, %.2f) -> blacklisting",elapsed, active_goal_.pose.position.x, active_goal_.pose.position.y);
    
    } else {

      // Meanwhile the goal has been occupied 
      RCLCPP_WARN(node_->get_logger(),"[FRONTIER] Goal (%.2f, %.2f) became occupied -> blacklisting",active_goal_.pose.position.x, active_goal_.pose.position.y);
    }

    failed_goals_.emplace_back(active_goal_.pose.position.x, active_goal_.pose.position.y);
    has_active_goal_ = false;
  }


  // --- Step 6) Scan grid for find the nearest frontier-cell (free <=> =0 with unknown neighbor<0) ---

  // Read map's width and height
  const int width = static_cast<int>(map_copy->info.width);
  const int height = static_cast<int>(map_copy->info.height);

  // Convert obstacle clearance in meters into a circular radius in grid cells
  const int clearance_cells = std::max(1, static_cast<int>(std::ceil(min_clearance / map_copy->info.resolution)));

  // Prefer frontiers at least 1.2 m away (smoother Nav2 cruising), fallback to closer ones
  const double preferred_min_dist = std::max(reach_threshold, 1.2);
  bool found_far = false;
  double best_far_score = std::numeric_limits<double>::infinity();
  geometry_msgs::msg::PoseStamped best_far_pose;

  bool found_near = false;
  double best_near_score = std::numeric_limits<double>::infinity();
  geometry_msgs::msg::PoseStamped best_near_pose;

  // Subsample step (every 2nd cell) to keep search fast on larger maps
  const int step = 2;

  for (int my = 0; my < height; my += step) {
    for (int mx = 0; mx < width; mx += step) {
      const int8_t val = map_copy->data[static_cast<size_t>(my) * width + mx];
      if (val != 0) continue;
      if (!hasUnknownNeighbor(*map_copy, mx, my)) continue;
      if (!isSafeFromObstacles(*map_copy, mx, my, clearance_cells)) continue;

      geometry_msgs::msg::PoseStamped candidate = gridToPoseStamped(*map_copy, mx, my);

      // Skip areas within 0.85 m of already visited or blacklisted goals
      bool skipped = false;
      for (const auto & fg : failed_goals_) {
        if (std::hypot(candidate.pose.position.x - fg.first, candidate.pose.position.y - fg.second) < 0.85) {
          skipped = true;
          break;
        }
      }
      if (skipped) continue;

      // Compute TIAGo distance to candidate
      const double d_robot = std::hypot(candidate.pose.position.x - rx, candidate.pose.position.y - ry);
      if (d_robot < reach_threshold) continue;

      if (d_robot >= preferred_min_dist) {
        if (d_robot < best_far_score) {
          best_far_score = d_robot;
          best_far_pose = candidate;
          found_far = true;
        }
      } else {
        if (d_robot < best_near_score) {
          best_near_score = d_robot;
          best_near_pose = candidate;
          found_near = true;
        }
      }
    }
  }

  // Pick the closest "far" frontier (>= 1.2 m); if none exist, fall back to the closest "near" one
  const bool found = found_far || found_near;
  const double best_score = found_far ? best_far_score : best_near_score;
  geometry_msgs::msg::PoseStamped best_pose = found_far ? best_far_pose : best_near_pose;
  

  // --- Step 7) Select the best frontier and publish it on the topic with Nav2 ---

  // If we don't find a valid candidate => FAILURE
  if (!found) {
    if (!failed_goals_.empty()) {
      RCLCPP_WARN(
        node_->get_logger(),
        "[FRONTIER] No valid frontiers left -> clearing %zu blacklisted goals to retry",
        failed_goals_.size());
      failed_goals_.clear();
    } else {
      RCLCPP_ERROR_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 2000,
        "[FRONTIER] No valid frontier goals found on /map");
    }
    return BT::NodeStatus::FAILURE;
  }

  // Align goal heading with travel direction so Nav2 avoids unnecessary end-of-path rotations
  const double yaw = std::atan2(best_pose.pose.position.y - ry, best_pose.pose.position.x - rx);
  best_pose.pose.orientation.x = 0.0;
  best_pose.pose.orientation.y = 0.0;
  best_pose.pose.orientation.z = std::sin(yaw * 0.5);
  best_pose.pose.orientation.w = std::cos(yaw * 0.5);

  // Save the winning candidate and start timeout clock
  active_goal_ = best_pose;
  has_active_goal_ = true;
  goal_start_time_ = node_->now();

  // Start anti-stall tracking from TIAGo's current position
  last_progress_x_ = rx;
  last_progress_y_ = ry;
  last_progress_time_ = goal_start_time_;

  // Log message
  RCLCPP_INFO(
    node_->get_logger(),
    "[FRONTIER] New goal published to %s: (%.2f, %.2f) [dist=%.2fm]",
    published_goal_topic_.c_str(),
    active_goal_.pose.position.x, active_goal_.pose.position.y, best_score);

  // Publish the winning candidate so Nav2 starts driving toward it
  goal_pub_->publish(active_goal_);

  // Update the related port on the blackboard
  setOutput("frontier_goal", active_goal_);
  return BT::NodeStatus::SUCCESS;
} 


// ------ UTILITY FUNCTION TO SUPPORT THE ON THE OCCUPANCY GRID ------

// Check if cell has at least 2 "unknown" neighbors (ignores isolated single-pixel noise)
bool SelectFrontierGoalBehavior::hasUnknownNeighbor(const nav_msgs::msg::OccupancyGrid & grid, int mx, int my) const
{
  // Convert unsigned map dimensions to int for safe signed coordinate comparisons
  const int width = static_cast<int>(grid.info.width);
  const int height = static_cast<int>(grid.info.height);

  // Count how many adjacent cells are unknown (-1)
  int unknown_count = 0;

  // 8-connected neighbors (including diagonals) => goes a 3x3 box around current cell
  // Loop through the 8 adjacent cells around (mx,my)
  for (int dy = -1; dy <= 1; ++dy) {
    for (int dx = -1; dx <= 1; ++dx) {

      // if at own cell, move on
      if (dx == 0 && dy == 0) continue;

      const int nx = mx + dx;
      const int ny = my + dy;

      // if neighbours are outside of map => skip them
      if (nx < 0 || nx >= width || ny < 0 || ny >= height) continue;

      // if neighbour is <0 (=-1 = unknown in OccupancyGrid) => its unknown => increment counter!
      const int8_t val = grid.data[static_cast<size_t>(ny) * width + nx];
      if (val < 0) {
        ++unknown_count;
      }
    }
  }

  // HERE: TRUE only if at least 2 "unknown" neighbors were found, otherwise FALSE
  return unknown_count >= 2;
}


/* Checks if cell (mx,my) has enough room away from walls/obstacles so TIAGo doesn't aim too close to them
  NB: - no movement happens here yet but cells are analyzed to see where it might be smart to go next
      - the candidate cells are always known cells that are known to have an unknown neighbor
      - we will eventually (later in movement) approach the chosen cell and when approaching will see new frontiers (-1)
*/
bool SelectFrontierGoalBehavior::isSafeFromObstacles(const nav_msgs::msg::OccupancyGrid & grid, int mx, int my, int clearance_cells) const
{
  // Extract the map's width and height in grid cells
  const int width = static_cast<int>(grid.info.width);
  const int height = static_cast<int>(grid.info.height);

  // Step up and down in candidate cell within a square box of size clearance_cells
  for (int dy = -clearance_cells; dy <= clearance_cells; ++dy) {
    
    // Step left and right across that same box
    for (int dx = -clearance_cells; dx <= clearance_cells; ++dx) {
      
      // Turn the square box into a circle (Pythagoras: x^2 + y^2 > r^2 means outside the safety radius)
      if (dx * dx + dy * dy > clearance_cells * clearance_cells) {
        // Skip the far corners outside our circular safety bubble
        continue;
      }

      // Compute the neighbor's X and Y index on the grid
      const int nx = mx + dx;
      const int ny = my + dy;
      
      // If our safety bubble goes outside the map edge, reject this spot
      if (nx < 0 || nx >= width || ny < 0 || ny >= height)
        return false;

      // Look up what's in this nearby cell from the flat 1D map array
      const int8_t val = grid.data[static_cast<size_t>(ny) * width + nx];
      
      // If it's an obstacle or near-obstacle (50+ on the 0..100 occupancy scale), this spot is too occupied
      if (val >= 50) // occupied / inflated obstacle
        return false;
    }
  }

  // HERE: Every nearby cell in the safety radius was inside the map and clear of obstacles—good to go!
  return true;
}


/* Changes grid cell map into actual meters for Tiago
  => converts discrete indices (mx, my) into metric coordinates in the "map" frame
    x = origin_x + (mx + 0.5) * resolution
    y = origin_y + (my + 0.5) * resolution
*/
geometry_msgs::msg::PoseStamped SelectFrontierGoalBehavior::gridToPoseStamped(const nav_msgs::msg::OccupancyGrid & grid, int mx, int my) const
{
  // create empty message
  geometry_msgs::msg::PoseStamped pose;

  // use maps frame name
  pose.header.frame_id = grid.header.frame_id.empty() ? "map" : grid.header.frame_id;
  
  // put time on it
  pose.header.stamp = node_->now();

  // get grid cell size
  const double resolution = grid.info.resolution;
  
  // start from bottom left of cell and get to cell centre
  pose.pose.position.x = grid.info.origin.position.x + (static_cast<double>(mx) + 0.5) * resolution;
  pose.pose.position.y = grid.info.origin.position.y + (static_cast<double>(my) + 0.5) * resolution;
  pose.pose.position.z = 0.0;
  
  //no rotation => w=1
  pose.pose.orientation.w = 1.0;

  return pose;
}


CreateRosNodePlugin(SelectFrontierGoalBehavior, "SelectFrontierGoalBehavior");