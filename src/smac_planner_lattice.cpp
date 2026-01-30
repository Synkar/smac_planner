// Copyright (c) 2021, Samsung Research America
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License. Reserved.

#include <string>
#include <memory>
#include <vector>
#include <algorithm>
#include <limits>
#include <boost/scope_exit.hpp>

#include "Eigen/Core"
#include "smac_planner/smac_planner_lattice.hpp"
#include "smac_planner/node_lattice.hpp"
// #define BENCHMARK_TESTING

namespace smac_planner
{

SmacPlannerLattice::SmacPlannerLattice()
: _a_star(nullptr),
  _collision_checker(nullptr),
  _costmap(nullptr),
  _costmap_ros(nullptr),
  _costmap_downsampler(nullptr)
{
}

SmacPlannerLattice::~SmacPlannerLattice()
{
  ROS_INFO("Destroying plugin %s of type SmacPlannerLattice",
    _name.c_str());
}

void SmacPlannerLattice::initialize(
  std::string name,
  costmap_2d::Costmap2DROS* costmap_ros)
{
  _costmap = costmap_ros->getCostmap();
  _costmap_ros = std::shared_ptr<costmap_2d::Costmap2DROS>(costmap_ros);
  _name = name;
  _global_frame = costmap_ros->getGlobalFrameID();
  

  ROS_INFO("Configuring %s of type SmacPlannerLattice", name.c_str());

  // General planner params
  double analytic_expansion_max_length_m;
  

  ros::NodeHandle nh;
  ros::NodeHandle pnh("~/" + name);
  ROS_INFO("Configuring %s of type SmacPlannerLattice", _name.c_str());

  std::string default_lattice = ros::package::getPath("smac_planner") +"/lattice_primitives/output.json";
  // ---------- Params (ROS1) ----------
  pnh.param("tolerance", _tolerance, 0.25f);
  pnh.param("allow_unknown", _allow_unknown, true);
  pnh.param("max_iterations", _max_iterations, 1000000);
  pnh.param("max_on_approach_iterations", _max_on_approach_iterations, 1000);
  pnh.param("terminal_checking_interval", _terminal_checking_interval, 5000);
  pnh.param("smooth_path", _smooth_path, true);
  pnh.param("lattice_filepath", _search_info.lattice_filepath, default_lattice);
  ROS_INFO(">>>>>>>>>>>State lattice file: %s.", _search_info.lattice_filepath.c_str());

  pnh.param("cache_obstacle_heuristic", _search_info.cache_obstacle_heuristic, false);
  pnh.param("reverse_penalty", _search_info.reverse_penalty, 2.0f);
  pnh.param("change_penalty", _search_info.change_penalty, 0.05f);
  pnh.param("non_straight_penalty", _search_info.non_straight_penalty, 1.05f);
  pnh.param("cost_penalty", _search_info.cost_penalty, 2.0f);
  pnh.param("retrospective_penalty", _search_info.retrospective_penalty, 0.015f);
  pnh.param("rotation_penalty", _search_info.rotation_penalty, 5.0f);
  pnh.param("analytic_expansion_ratio", _search_info.analytic_expansion_ratio, 3.5f);
  pnh.param("analytic_expansion_max_cost", _search_info.analytic_expansion_max_cost, 200.0f);
  pnh.param("analytic_expansion_max_cost_override", _search_info.analytic_expansion_max_cost_override, false);
  pnh.param("analytic_expansion_max_length", analytic_expansion_max_length_m, 3.0);
  pnh.param("max_planning_time", _max_planning_time, 5.0);
  pnh.param("lookup_table_size", _lookup_table_size, 20.0);
  pnh.param("allow_reverse_expansion", _search_info.allow_reverse_expansion, false);
  pnh.param("debug_visualizations", _debug_visualizations, false);
  pnh.param("collision_angle_bins", _collision_angle_bins, 72);

  _search_info.analytic_expansion_max_length = analytic_expansion_max_length_m / _costmap->getResolution();
  // ---------- Publishers ----------
  _raw_plan_publisher = nh.advertise<nav_msgs::Path>("unsmoothed_plan", 1);

  _metadata = LatticeMotionTable::getLatticeMetadata(_search_info.lattice_filepath);
  _search_info.minimum_turning_radius =
    _metadata.min_turning_radius / (_costmap->getResolution());
  _motion_model = MotionModel::STATE_LATTICE;

  if (_max_on_approach_iterations <= 0) {
    ROS_INFO( "On approach iteration selected as <= 0, "
      "disabling tolerance and on approach iterations.");
    _max_on_approach_iterations = std::numeric_limits<int>::max();
  }

  if (_max_iterations <= 0) {
    ROS_INFO( "maximum iteration selected as <= 0, "
      "disabling maximum iterations.");
    _max_iterations = std::numeric_limits<int>::max();
  }

  float lookup_table_dim =
    static_cast<float>(_lookup_table_size) /
    static_cast<float>(_costmap->getResolution());

  // Make sure its a whole number
  lookup_table_dim = static_cast<float>(static_cast<int>(lookup_table_dim));

  // Make sure its an odd number
  if (static_cast<int>(lookup_table_dim) % 2 == 0) {
    ROS_INFO(
      "Even sized heuristic lookup table size set %f, increasing size by 1 to make odd",
      lookup_table_dim);
    lookup_table_dim += 1.0;
  }

  // Initialize collision checker using 72 evenly sized bins instead of the lattice
  // heading angles. This is done so that we have precomputed angles every 5 degrees.
  // If we used the sparse lattice headings (usually 16), then when we attempt to collision
  // check for intermediary points of the primitives, we're forced to round to one of the 16
  // increments causing "wobbly" checks that could cause larger robots to virtually show collisions
  // in valid configurations. This approximation helps to bound orientation error for all checks
  // in exchange for slight inaccuracies in the collision headings in terminal search states.
  //_collision_checker = GridCollisionChecker(_costmap_ros, 72u, node);
  _collision_checker = std::make_unique<GridCollisionChecker>(_costmap_ros, _collision_angle_bins);

  // Initialize A* template
  _a_star = std::make_unique<AStarAlgorithm<NodeLattice>>(_motion_model, _search_info);
  _a_star->initialize(
    _allow_unknown,
    _max_iterations,
    _max_on_approach_iterations,
    _terminal_checking_interval,
    _max_planning_time,
    lookup_table_dim,
    _metadata.number_of_headings);

  // Initialize path smoother
  if (_smooth_path) {
    _smoother.initialize(pnh);
    _smoother.setMinTurningRadius(_metadata.min_turning_radius);

    //SmootherParams params;
    //params.get(nh, name);
    //_smoother = std::make_unique<Smoother>(params);
    //_smoother->initialize(_metadata.min_turning_radius);
  }

  if (_debug_visualizations) {
    _expansions_publisher = nh.advertise<geometry_msgs::PoseArray>("expansions", 1);
    _planned_footprints_publisher = nh.advertise<visualization_msgs::MarkerArray>(
      "planned_footprints", 1);
  }

  ROS_INFO("Configured plugin %s of type SmacPlannerLattice with "
    "maximum iterations %i, max on approach iterations %i, "
    "and %s. Tolerance %.2f. Using motion model: %s. State lattice file: %s.",
    _name.c_str(), _max_iterations, _max_on_approach_iterations,
    _allow_unknown ? "allowing unknown traversal" : "not allowing unknown traversal",
    _tolerance, toString(_motion_model).c_str(), _search_info.lattice_filepath.c_str());

    
}


uint32_t SmacPlannerLattice::makePlan(
  const geometry_msgs::PoseStamped & start,
  const geometry_msgs::PoseStamped & goal,
  double tolerance,
  std::vector<geometry_msgs::PoseStamped> & plan,
  double &cost,
  std::string &message)
{
  _planning_canceled = false;

  // check if the start is already under tolerance within the goal
  const double tol_m = (tolerance > 0.0) ? tolerance : (double)_tolerance;
  if (Utils::isSamePose(start.pose, goal.pose, tolerance)) {
    ROS_INFO_NAMED("smac_planner_lattice", "Start and goal same or goal under tolerance");

    plan.clear();
    plan.push_back(start);
    cost = 0.0;
    message = "Start and goal same or goal under tolerance";
    return mbf_msgs::GetPathResult::SUCCESS;
  }

  if (!_search_info.allow_goal_overshoot) {
    _search_info.setSearchBound(goal.pose);
    _search_info.setStart(start.pose.position);
    _a_star->setSearchBounds(goal.pose, start.pose.position, _search_info.allow_goal_overshoot);
  }

  // If no waypoint, proceed with normal planning
  PlanResult plan_result;
  getPath(start, goal, tolerance, plan_result);
  plan = plan_result.path();
  message = plan_result.message;
  cost = plan_result.cost;

  return plan_result.result_code;

}

void SmacPlannerLattice::getPath(
  const geometry_msgs::PoseStamped & start,
  const geometry_msgs::PoseStamped & goal,
  const double& tolerance,
  PlanResult& plan_result)
{
  
  _planning_canceled = false;

  std::lock_guard<std::mutex> lock_reinit(_mutex);
  ros::Time a = ros::Time::now();
  
  //State Lattice does not have the costmap downsampler 
  std::unique_lock<costmap_2d::Costmap2D::mutex_t> lock(*(_costmap->getMutex()));
  
  _collision_checker->setCostmap(_costmap);

  // Set collision checker and costmap information
    _collision_checker->setFootprint(
      _costmap_ros->getRobotFootprint(),
      _costmap_ros->getUseRadius(),
      Utils::findCircumscribedCost(_costmap_ros.get()));
  _a_star->setCollisionChecker(_collision_checker.get());

  // Set starting point, in A* bin search coordinates
  float mx, my;
  if (!_costmap->worldToMapContinuous(start.pose.position.x, start.pose.position.y, mx, my)) {
    plan_result.message = "Start Coordinates of(" + std::to_string(start.pose.position.x) + ", " +
            std::to_string(start.pose.position.y) + ") was outside bounds";
    plan_result.result_code = mbf_msgs::GetPathResult::OUT_OF_MAP;
    return;
  }
  _a_star->setStart(
    mx, my,
    NodeLattice::motion_table.getClosestAngularBin(tf2::getYaw(start.pose.orientation)));

  // Set goal point, in A* bin search coordinates
  if (!_costmap->worldToMapContinuous(goal.pose.position.x, goal.pose.position.y, mx, my)) {
    plan_result.message = "Goal Coordinates of(" + std::to_string(goal.pose.position.x) + ", " +
            std::to_string(goal.pose.position.y) + ") was outside bounds";
    plan_result.result_code = mbf_msgs::GetPathResult::OUT_OF_MAP;
    return;
  }
  _a_star->setGoal(
    mx, my,
    NodeLattice::motion_table.getClosestAngularBin(tf2::getYaw(goal.pose.orientation)));

  // Setup message
  nav_msgs::Path plan;
  plan.header.stamp = ros::Time::now();
  plan.header.frame_id = _global_frame;
  geometry_msgs::PoseStamped pose;
  pose.header = plan.header;
  pose.pose.position.z = 0.0;
  pose.pose.orientation.x = 0.0;
  pose.pose.orientation.y = 0.0;
  pose.pose.orientation.z = 0.0;
  pose.pose.orientation.w = 1.0;

  // Compute plan
  NodeLattice::CoordinateVector path;
  int num_iterations = 0;
  std::string error;
  std::unique_ptr<std::vector<std::tuple<float, float, float>>> expansions = nullptr;
  if (_debug_visualizations) {
    expansions = std::make_unique<std::vector<std::tuple<float, float, float>>>();
  }

  // Note: All exceptions thrown are handled by the planner server and returned to the action
  const double tol_m = (tolerance > 0.0) ? tolerance : (double)_tolerance;
  const float tol_cells = (float)(tol_m / _costmap->getResolution());
  
  if (const auto result = _a_star->createPath(
      path, num_iterations,
      tol_cells, [&](){ return _planning_canceled; }, expansions.get());
      result != mbf_msgs::GetPathResult::SUCCESS)
  {
    if (_debug_visualizations) {
      geometry_msgs::PoseArray msg;
      geometry_msgs::Pose msg_pose;
      msg.header.stamp = ros::Time::now();
      msg.header.frame_id = _global_frame;
      for (auto & e : *expansions) {
        msg_pose.position.x = std::get<0>(e);
        msg_pose.position.y = std::get<1>(e);
        msg_pose.orientation = Utils::getWorldOrientation(std::get<2>(e));
        msg.poses.push_back(msg_pose);
      }
      _expansions_publisher.publish(msg);
    }

    // Note: If the start is blocked only one iteration will occur before failure
    if (num_iterations == 1) {
      if (*_a_star->getStart() == *_a_star->getGoal())
      {
        ROS_ERROR_NAMED(
            "smac_planner_lattice",
            "Start and goal are the same according to costmap resolution and angle bin quantization; but goal tolerance is not met");
        plan_result.message = "Start and goal are the same";
        plan_result.result_code = mbf_msgs::GetPathResult::INTERNAL_ERROR;
        return;
      }
      plan_result.message = "Start pose is blocked";
      plan_result.result_code = mbf_msgs::GetPathResult::BLOCKED_START;
      return;
    }
    plan_result.result_code = result;

    if (result == mbf_msgs::GetPathResult::CANCELED) {
      plan_result.message = "Planner was cancelled";
    }
    else if (result == mbf_msgs::GetPathResult::PAT_EXCEEDED) {
      plan_result.message = "Exceeded maximum planning time";
    }
    else if (num_iterations >= _a_star->getMaxIterations()) {
      plan_result.message = "Exceeded maximum iterations";
      plan_result.result_code = mbf_msgs::GetPathResult::PAT_EXCEEDED;
    }
    else if (result == mbf_msgs::GetPathResult::NO_PATH_FOUND) {
      plan_result.message = "No valid path found";
    }

    if (plan_result.message.empty()) {
      plan_result.message = "Planning failed";
    }

    return;
  }

  // Convert to world coordinates
  plan.poses.reserve(path.size());
  geometry_msgs::PoseStamped last_pose = pose;
  // reverse the path because in a_star.cpp backtracepath gives reversed path
  for (int i = path.size() - 1; i >= 0; --i) {
    pose.pose = Utils::getWorldCoords(path[i].x, path[i].y, _costmap);
    pose.pose.orientation = Utils::getWorldOrientation(path[i].theta);
    if (fabs(pose.pose.position.x - last_pose.pose.position.x) < 1e-4 &&
      fabs(pose.pose.position.y - last_pose.pose.position.y) < 1e-4 &&
      fabs(tf2::getYaw(pose.pose.orientation) - tf2::getYaw(last_pose.pose.orientation)) < 1e-4)
    {
      ROS_DEBUG(
        "Removed a path from the path due to replication. "
        "Make sure your minimum control set does not contain duplicate values!");
      continue;
    }
    last_pose = pose;
    plan.poses.push_back(pose);
  }

  // Publish raw path for debug
  if (_raw_plan_publisher.getNumSubscribers() > 0) {
    _raw_plan_publisher.publish(plan);
  }

  if (_debug_visualizations) {
    // Publish expansions for debug
    geometry_msgs::PoseArray msg;
    geometry_msgs::Pose msg_pose;
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = _global_frame;
    for (auto & e : *expansions) {
      msg_pose.position.x = std::get<0>(e);
      msg_pose.position.y = std::get<1>(e);
      msg_pose.orientation = Utils::getWorldOrientation(std::get<2>(e));
      msg.poses.push_back(msg_pose);
    }
    _expansions_publisher.publish(msg);

    // plot footprint path planned for debug
    // if (_planned_footprints_publisher->get_subscription_count() > 0) {
    //   auto marker_array = std::make_unique<visualization_msgs::MarkerArray>();
    //   for (size_t i = 0; i < plan.poses.size(); i++) {
    //     const std::vector<geometry_msgs::Point> edge =
    //       transformFootprintToEdges(plan.poses[i].pose, _costmap_ros->getRobotFootprint());
    //     marker_array->markers.push_back(createMarker(edge, i, _global_frame, ros::Time::now()));
    //   }

    //   if (marker_array->markers.empty()) {
    //     visualization_msgs::Marker clear_all_marker;
    //     clear_all_marker.action = visualization_msgs::Marker::DELETEALL;
    //     marker_array->markers.push_back(clear_all_marker);
    //   }
    //   _planned_footprints_publisher->publish(std::move(marker_array));
    // }
  }

  // Find how much time we have left to do smoothing
  ros::Time b = ros::Time::now();
  double time_remaining = _max_planning_time - (b - a).toSec();

  // Smooth plan
  if (_smooth_path && plan.poses.size() >= 2 && num_iterations > 1) {
    plan.poses.front() = start;
    plan.poses.back()  = goal;
    _smoother.smooth(plan, _costmap, time_remaining);
  }
  
  plan_result.result_code = mbf_msgs::GetPathResult::SUCCESS;
  plan_result.message = "Success";
  plan_result.setPath(plan.poses);
}

bool SmacPlannerLattice::cancel() {
  _planning_canceled = true;
  return true;
};

}  // namespace smac_planner

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(smac_planner::SmacPlannerLattice, mbf_costmap_core::CostmapPlanner)
