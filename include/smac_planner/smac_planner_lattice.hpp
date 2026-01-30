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

#ifndef SMAC_PLANNER__SMAC_PLANNER_LATTICE_HPP_
#define SMAC_PLANNER__SMAC_PLANNER_LATTICE_HPP_

#include <memory>
#include <vector>
#include <string>

#include "ros/console.h"
#include "smac_planner/a_star.hpp"
#include "smac_planner/smoother.hpp"
#include "smac_planner/costmap_downsampler.hpp"
#include "smac_planner/utils.hpp"
#include "mbf_msgs/GetPathResult.h"
#include "nav_msgs/OccupancyGrid.h"
#include "mbf_costmap_core/costmap_planner.h"
#include "nav_msgs/Path.h"
#include "costmap_2d/costmap_2d_ros.h"
#include "costmap_2d/costmap_2d.h"
#include "geometry_msgs/PoseArray.h"
#include "geometry_msgs/PoseStamped.h"
#include "tf2/utils.h"

namespace smac_planner
{

class SmacPlannerLattice : public mbf_costmap_core::CostmapPlanner
{
public:
  /**
   * @brief constructor
   */
  SmacPlannerLattice();

  /**
   * @brief destructor
   */
  ~SmacPlannerLattice();

  /**
   * @brief Configuring plugin
   * @param parent Lifecycle node pointer
   * @param name Name of plugin map
   * @param tf Shared ptr of TF2 buffer
   * @param costmap_ros Costmap2DROS object
   */
  void initialize(
    std::string name,
    costmap_2d::Costmap2DROS* costmap_ros) override;

     /**
   * @brief Creating a path from start to goal pose based on params.
   * @param start Start pose
   * @param goal Goal pose
   * @param tolerance If the goal is obstructed, how many meters the planner can relax the constraint
   *        in x and y before failing
   * @param plan The plan... filled by the planner
   * @param cost The cost for the the plan
   * @param message Optional more detailed outcome as a string
   * @return Result code as described on GetPath action result
   */
   uint32_t makePlan(
    const geometry_msgs::PoseStamped & start,
    const geometry_msgs::PoseStamped & goal,
    double tolerance,
    std::vector<geometry_msgs::PoseStamped> & plan,
    double & cost,
    std::string & message)  override;


  /**
   * @brief get path between start and goal pose
   * @param start Start pose
   * @param goal Goal pose
   * @param tolerance If the goal is obstructed, how many meters the planner can relax the constraint
   *        in x and y before failing
   * @param plan_result struct of type PlanResult
   * @return Result code as described on GetPath action result
   */
  void getPath(
    const geometry_msgs::PoseStamped & start,
    const geometry_msgs::PoseStamped & goal,
    const double& tolerance,
    PlanResult& plan_result);

  /**
   * @brief Requests the planner to cancel, e.g. if it takes too much time.
   * @return Always True, as this plugin implements cancelling.
   */
  bool cancel() override;

protected:
  /**
   * @brief Callback executed when a paramter change is detected
   * @param parameters list of changed parameters
   */

  std::unique_ptr<AStarAlgorithm<NodeLattice>> _a_star;
  std::unique_ptr<GridCollisionChecker> _collision_checker;
  Smoother _smoother;
  costmap_2d::Costmap2D * _costmap;
  std::shared_ptr<costmap_2d::Costmap2DROS> _costmap_ros;
  std::unique_ptr<CostmapDownsampler> _costmap_downsampler;
  MotionModel _motion_model;
  LatticeMetadata _metadata;
  std::string _global_frame, _name;
  SearchInfo _search_info;
  bool _allow_unknown;
  int _max_iterations;
  int _max_on_approach_iterations;
  int _terminal_checking_interval;
  float _tolerance;

  double _max_planning_time;
  double _lookup_table_size;
  bool _debug_visualizations;

  std::mutex _mutex;
  ros::Publisher _raw_plan_publisher;
  ros::Publisher _expansions_publisher;
  ros::Publisher _planned_footprints_publisher;
  
  double _angle_bin_size;
  int _collision_angle_bins;

  bool _planning_canceled;
  bool _smooth_path;
};

}  // namespace smac_planner

#endif  // SMAC_PLANNER__SMAC_PLANNER_LATTICE_HPP_
