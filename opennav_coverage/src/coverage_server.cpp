// Copyright (c) 2023 Open Navigation LLC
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
// limitations under the License.

#include <cmath>
#include <optional>
#include <vector>

#include "opennav_coverage/coverage_server.hpp"

using namespace std::chrono_literals;
using rcl_interfaces::msg::ParameterType;
using std::placeholders::_1;

namespace opennav_coverage
{

CoverageServer::CoverageServer(const rclcpp::NodeOptions & options)
: nav2::LifecycleNode("coverage_server", "", options)
{
  RCLCPP_INFO(get_logger(), "Creating %s", get_name());
}

nav2::CallbackReturn
CoverageServer::on_configure(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Configuring %s", get_name());
  auto node = shared_from_this();

  robot_params_ = std::make_unique<RobotParams>(node);
  decomp_gen_ = std::make_unique<DecompGenerator>(node);
  headland_gen_ = std::make_unique<HeadlandGenerator>(node);
  swath_gen_ = std::make_unique<SwathGenerator>(node, robot_params_.get());
  route_gen_ = std::make_unique<RouteGenerator>(node);
  path_gen_ = std::make_unique<PathGenerator>(node, robot_params_.get());
  visualizer_ = std::make_unique<Visualizer>();

  nav2::declare_parameter_if_not_declared(
    node, "default_generate_decomp", rclcpp::ParameterValue(false));
  get_parameter("default_generate_decomp", default_generate_decomp_);

  nav2::declare_parameter_if_not_declared(
    node, "default_generate_headland_swaths", rclcpp::ParameterValue(false));
  get_parameter("default_generate_headland_swaths", default_generate_headland_swaths_);

  // If in GPS coordinates, we must convert to a CRS to compute coverage
  // Then, reconvert back to GPS for the user.
  nav2::declare_parameter_if_not_declared(
    node, "coordinates_in_cartesian_frame", rclcpp::ParameterValue(true));
  get_parameter("coordinates_in_cartesian_frame", cartesian_frame_);

  // Create the action servers for path planning to a pose and through poses
  action_server_ = node->create_action_server<ComputeCoveragePath>(
    "compute_coverage_path",
    std::bind(&CoverageServer::computeCoveragePath, this),
    nullptr,
    nullptr,
    std::chrono::milliseconds(500),
    true);

  return nav2::CallbackReturn::SUCCESS;
}

nav2::CallbackReturn
CoverageServer::on_activate(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Activating %s", get_name());
  auto node = shared_from_this();
  action_server_->activate();
  visualizer_->activate(node);

  // Add callback for dynamic parameters
  dyn_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(&CoverageServer::dynamicParametersCallback, this, _1));

  // create bond connection
  createBond();

  return nav2::CallbackReturn::SUCCESS;
}

nav2::CallbackReturn
CoverageServer::on_deactivate(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Deactivating %s", get_name());
  action_server_->deactivate();
  visualizer_->deactivate();
  dyn_params_handler_.reset();

  // destroy bond connection
  destroyBond();

  return nav2::CallbackReturn::SUCCESS;
}

nav2::CallbackReturn
CoverageServer::on_cleanup(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Cleaning up %s", get_name());
  action_server_.reset();
  visualizer_.reset();
  path_gen_.reset();
  route_gen_.reset();
  swath_gen_.reset();
  headland_gen_.reset();
  decomp_gen_.reset();
  robot_params_.reset();
  return nav2::CallbackReturn::SUCCESS;
}

nav2::CallbackReturn
CoverageServer::on_shutdown(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Shutting down %s", get_name());
  return nav2::CallbackReturn::SUCCESS;
}


void CoverageServer::getPreemptedGoalIfRequested(
  typename std::shared_ptr<const typename ComputeCoveragePath::Goal> & goal)
{
  if (action_server_->is_preempt_requested()) {
    goal = action_server_->accept_pending_goal();
  }
}

bool CoverageServer::validateGoal(
  typename std::shared_ptr<const typename ComputeCoveragePath::Goal> & req)
{
  getPreemptedGoalIfRequested(req);
  if (req->generate_path && !req->generate_route) {
    return false;
  }

  // Swath Mode needs to be considered, not Row Swath Mode
  if (req->row_swath_mode.mode != "UNKNOWN") {
    return false;
  }

  return true;
}

void CoverageServer::computeCoveragePath()
{
  std::lock_guard<std::mutex> lock(dynamic_params_lock_);
  auto start_time = this->now();

  auto goal = action_server_->get_current_goal();
  auto result = std::make_shared<ComputeCoveragePath::Result>();

  if (!action_server_ || !action_server_->is_server_active()) {
    RCLCPP_DEBUG(get_logger(), "Action server unavailable or inactive. Stopping.");
    return;
  }

  if (action_server_->is_cancel_requested()) {
    RCLCPP_INFO(get_logger(), "Goal was canceled. Canceling coverage planning action.");
    action_server_->terminate_all();
    return;
  }

  if (!validateGoal(goal)) {
    RCLCPP_WARN(get_logger(), "Goal contained invalid configurations!");
    result->error_code = ComputeCoveragePath::Result::INVALID_REQUEST;
    action_server_->terminate_current(result);
    return;
  }

  try {
    // (0) Obtain field to use
    Field field;
    F2CField master_field;
    std::string frame_id;
    if (goal->use_gml_file) {
      master_field = f2c::Parser::importFieldGml(goal->gml_field, true);
      frame_id = master_field.getCRS();
    } else {
      master_field = util::getFieldFromGoal(goal);
      master_field.setCRS(goal->frame_id);
      frame_id = goal->frame_id;
    }

    if (!cartesian_frame_) {
      f2c::Transform::transformToUTM(master_field);
    }
    field = master_field.getField().getGeometry(0);

    RCLCPP_INFO(
      get_logger(),
      "Generating coverage path in %s frame for zone with %zu outer nodes and %zu inner polygons.",
      frame_id.c_str(), field.getGeometry(0).size(), field.size() - 1);

    // (1) Build the cells to cover: remove the headland, optionally decomposing first
    const bool do_decomp = goal->generate_decomp || default_generate_decomp_;

    // Reject CUSTOM+decomp up front; the deep check only fires after all the geometry work.
    if (do_decomp && goal->generate_route && route_gen_->resolvesToCustom(goal->route_mode)) {
      throw CoverageException(
              "CUSTOM route mode is not supported with field decomposition; the order "
              "vector cannot be split across cells. Use another route mode or disable it.");
    }

    Field field_no_headland = field;
    // route_cells: travel graph for the route planner. swath_cells: cells swaths
    // are generated from. Differ only when decomposing with a headland.
    F2CCells route_cells;
    F2CCells swath_cells;
    if (do_decomp) {
      // Headland-first: remove the headland once from the whole field, then
      // decompose that into border-sharing cells (the travel graph).
      Field travel_ring = field;
      if (goal->generate_headland) {
        travel_ring = headland_gen_->generateHeadlands(field, goal->headland_mode);
        field_no_headland = travel_ring;
      }
      F2CCells travel_ring_cells;
      travel_ring_cells.addGeometry(travel_ring);
      route_cells = decomp_gen_->decompose(travel_ring_cells, goal->decomp_mode);
      if (!goal->generate_headland) {
        swath_cells = route_cells;
      } else {
        // Headland already removed before decomposing; only carve the inter-cell corridor here.
        const double route_w = goal->route_headland_width > 0.0 ?
          goal->route_headland_width : robot_params_->getOperationWidth();
        swath_cells = headland_gen_->generateHeadlandsBetweenCells(route_cells, route_w);
      }
    } else {
      // No decomposition: remove the headland from the single field cell
      if (goal->generate_headland) {
        field_no_headland = headland_gen_->generateHeadlands(field, goal->headland_mode);
      }
      route_cells.addGeometry(field_no_headland);
      swath_cells = route_cells;
    }

    // (2) Generate swaths to cover polygon field, including internal voids
    F2CSwathsByCells swaths_by_cells =
      swath_gen_->generateSwathsByCells(swath_cells, goal->swath_mode);
    Swaths swaths = swaths_by_cells.flatten();

    // (3) Optional: Generate an ordered route through the unordered swaths
    std_msgs::msg::Header header;
    header.stamp = now();
    header.frame_id = frame_id;
    Path path;
    std::vector<Point> headland_loop;  // kept for visualization
    // Optional: also drive the headland perimeter; needs the full route+path pipeline.
    const bool do_headland_swaths =
      goal->generate_headland_swaths || default_generate_headland_swaths_;
    if (do_headland_swaths && !(goal->generate_route && goal->generate_path)) {
      RCLCPP_WARN(
        get_logger(),
        "generate_headland_swaths needs generate_route and generate_path; "
        "skipping the headland perimeter pass.");
    }
    if (goal->generate_route) {
      std::optional<F2CPoint> start_end;
      if (goal->use_start_pose) {
        start_end = util::toFieldFrame(
          F2CPoint(goal->start_pose.axis1, goal->start_pose.axis2), master_field, cartesian_frame_);
      }
      // Per-cell routes pair with swath_cells; bridges travel route_cells to detour voids.
      F2CRoute route = route_gen_->generateRoute(
        route_cells, swath_cells, swaths_by_cells, goal->route_mode, start_end);
      if (route.isEmpty()) {
        throw CoverageException("Route planner returned an empty route.");
      }

      // Optional headland pass(es), driven as a route connection: F2C rounds the corners
      // and joins them to the swaths. Loops start near where they join the route.
      if (do_headland_swaths && goal->generate_path) {
        const Point anchor = goal->headland_first ?
          route.getSwaths(0).at(0).startPoint() : route.getLastSwaths().back().endPoint();
        if (goal->headland_full_coverage) {
          // Concentric passes, built inner to outer from the anchor
          const auto rings = headland_gen_->generateHeadlandSwaths(
            field, robot_params_->getOperationWidth(), goal->headland_mode);
          for (auto ring = rings.rbegin(); ring != rings.rend(); ++ring) {
            for (size_t c = 0; c < ring->size(); ++c) {
              const auto loop = util::toHeadlandLoop(
                ring->getGeometry(c), headland_loop.empty() ? anchor : headland_loop.back());
              headland_loop.insert(headland_loop.end(), loop.begin(), loop.end());
            }
          }
        } else {
          // Single perimeter pass along the headland's inner boundary
          headland_loop = util::toHeadlandLoop(field_no_headland, anchor);
        }
        if (goal->headland_first) {
          // Reversed so it ends on the inner pass next to the first swath.
          // Copied, not std::reverse: swapping F2C v2.1.1 Points crashes.
          headland_loop = std::vector<Point>(headland_loop.rbegin(), headland_loop.rend());
        }
        util::addHeadlandLoopToRoute(route, headland_loop, goal->headland_first);
      }

      // (4) Optional: Generate connection turns between ordered swaths
      // Converts UTM back to GPS, if necessary, for action returns
      if (goal->generate_path) {
        path = path_gen_->generatePath(route, goal->path_mode);

        result->coverage_path =
          util::toCoveragePathMsg(path, master_field, header, cartesian_frame_);
        result->nav_path = util::toNavPathMsg(
          path, master_field, header, cartesian_frame_, path_gen_->getTurnPointDistance(),
          &result->coverage_path.velocities, &result->coverage_path.is_backward);
        const double task_time = path.getTaskTime();
        result->task_time = std::isfinite(task_time) ? task_time : 0.0;
      } else {
        // Ordered swaths only (no connecting turns)
        result->coverage_path =
          util::toCoveragePathMsg(route, master_field, header, cartesian_frame_);
      }
    } else {
      result->coverage_path =
        util::toCoveragePathMsg(swaths, master_field, false, header, cartesian_frame_);
    }

    auto cycle_duration = this->now() - start_time;
    result->planning_time = cycle_duration;

    // Visualize in Cartesian coordinates for debugging
    visualizer_->visualize(
      field, field_no_headland, master_field.getRefPoint(),
      util::toCartesianNavPathMsg(path, header, path_gen_->getTurnPointDistance()),
      swaths, header, headland_loop);
    action_server_->succeeded_current(result);
  } catch (CoverageException & e) {
    RCLCPP_ERROR(get_logger(), "Invalid mode set: %s", e.what());
    result->error_code = ComputeCoveragePath::Result::INVALID_MODE_SET;
  } catch (std::invalid_argument & e) {
    RCLCPP_ERROR(get_logger(), "Invalid GML File or Coordinates: %s", e.what());
    result->error_code = ComputeCoveragePath::Result::INVALID_COORDS;
  } catch (std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Internal Fields2Cover error: %s", e.what());
    result->error_code = ComputeCoveragePath::Result::INTERNAL_F2C_ERROR;
  }

  action_server_->terminate_current(result);
}

rcl_interfaces::msg::SetParametersResult
CoverageServer::dynamicParametersCallback(std::vector<rclcpp::Parameter> parameters)
{
  std::lock_guard<std::mutex> lock(dynamic_params_lock_);
  rcl_interfaces::msg::SetParametersResult result;
  for (auto parameter : parameters) {
    const auto & type = parameter.get_type();
    const auto & name = parameter.get_name();

    if (type == ParameterType::PARAMETER_DOUBLE) {
      if (name == "default_headland_width") {
        headland_gen_->setWidth(parameter.as_double());
      } else if (name == "default_swath_angle") {
        swath_gen_->setSwathAngle(parameter.as_double());
      } else if (name == "default_step_angle") {
        swath_gen_->setStepAngle(parameter.as_double());
      } else if (name == "default_turn_point_distance") {
        path_gen_->setTurnPointDistance(parameter.as_double());
      } else if (name == "default_reduce_min_dist") {
        path_gen_->setReduceMinDist(parameter.as_double());
      } else if (name == "default_tsp_d_tol") {
        route_gen_->setTspDTol(parameter.as_double());
      } else if (name == "robot_width") {
        auto & robot = robot_params_->getRobot();
        robot.setWidth(parameter.as_double());
      } else if (name == "operation_width") {
        auto & robot = robot_params_->getRobot();
        robot.setCovWidth(parameter.as_double());
      } else if (name == "default_decomp_split_angle") {
        decomp_gen_->setSplitAngle(parameter.as_double());
      } else if (name == "min_turning_radius") {
        robot_params_->getRobot().setMinTurningRadius(parameter.as_double());
      } else if (name == "linear_curv_change") {
        robot_params_->getRobot().setMaxDiffCurv(parameter.as_double());
      } else if (name == "cruise_velocity") {
        robot_params_->setCruiseVelocity(parameter.as_double());
      } else if (name == "turn_velocity") {
        robot_params_->setTurnVelocity(parameter.as_double());
      }
    } else if (type == ParameterType::PARAMETER_STRING) {
      if (name == "default_headland_type") {
        headland_gen_->setMode(parameter.as_string());
      } else if (name == "default_decomp_type") {
        decomp_gen_->setMode(parameter.as_string());
      } else if (name == "default_path_type") {
        path_gen_->setPathMode(parameter.as_string());
      } else if (name == "default_path_continuity_type") {
        path_gen_->setPathContinuityMode(parameter.as_string());
      } else if (name == "default_route_type") {
        route_gen_->setMode(parameter.as_string());
      } else if (name == "default_swath_type") {
        swath_gen_->setSwathMode(parameter.as_string());
      } else if (name == "default_swath_angle_type") {
        swath_gen_->setSwathAngleMode(parameter.as_string());
      }
    } else if (type == ParameterType::PARAMETER_BOOL) {
      if (name == "default_allow_overlap") {
        swath_gen_->setOVerlap(parameter.as_bool());
      } else if (name == "coordinates_in_cartesian_frame") {
        cartesian_frame_ = parameter.as_bool();
      } else if (name == "default_tsp_redirect_swaths") {
        route_gen_->setTspRedirectSwaths(parameter.as_bool());
      } else if (name == "default_tsp_search_for_optimum") {
        route_gen_->setTspSearchForOptimum(parameter.as_bool());
      } else if (name == "default_reduce_path") {
        path_gen_->setReducePath(parameter.as_bool());
      } else if (name == "default_generate_headland_swaths") {
        default_generate_headland_swaths_ = parameter.as_bool();
      } else if (name == "default_generate_decomp") {
        default_generate_decomp_ = parameter.as_bool();
      }
    } else if (type == ParameterType::PARAMETER_INTEGER) {
      if (name == "default_spiral_n") {
        route_gen_->setSpiralN(parameter.as_int());
      } else if (name == "default_tsp_time_limit") {
        route_gen_->setTspTimeLimit(parameter.as_int());
      }
    } else if (type == ParameterType::PARAMETER_INTEGER_ARRAY) {
      if (name == "default_custom_order") {
        route_gen_->setCustomOrder(parameter.as_integer_array());
      }
    }
  }

  result.successful = true;
  return result;
}

}  // namespace opennav_coverage

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(opennav_coverage::CoverageServer)
