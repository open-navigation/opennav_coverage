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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <thread>

#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "opennav_coverage/coverage_server.hpp"
#include "tf2/utils.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"

// Luckily, F2C has very high test coverage so we only need to test what we touch

class RosLockGuard
{
public:
  RosLockGuard() {rclcpp::init(0, nullptr);}
  ~RosLockGuard() {rclcpp::shutdown();}
};
RosLockGuard g_rclcpp;

using namespace std::chrono_literals;  // NOLINT

namespace opennav_coverage
{

// Reads DecompGenerator's protected defaults
struct DecompPeek : DecompGenerator
{
  static DecompType mode(const DecompGenerator & g) {return g.*(&DecompPeek::default_type_);}
  static double splitAngle(const DecompGenerator & g)
  {
    return g.*(&DecompPeek::default_split_angle_);
  }
};

class ServerShim : public opennav_coverage::CoverageServer
{
public:
  ServerShim()
  : CoverageServer()
  {}
  ~ServerShim()
  {
    // Deactivate blocks until the worker thread finishes, so members aren't destroyed under it.
    if (activated_) {
      rclcpp_lifecycle::State state;
      this->on_deactivate(state);
      this->on_cleanup(state);
    }
  }
  void configure(const rclcpp_lifecycle::State & state)
  {
    this->on_configure(state);
    cartesian_frame_ = false;  // Test files in GPS
  }
  void setCartesianFrame(bool v) {cartesian_frame_ = v;}
  void activate(const rclcpp_lifecycle::State & state)
  {
    this->on_activate(state);
    activated_ = true;
  }
  void deactivate(const rclcpp_lifecycle::State & state)
  {
    this->on_deactivate(state);
    activated_ = false;
  }
  void cleanup(const rclcpp_lifecycle::State & state) {this->on_cleanup(state);}
  void shutdown(const rclcpp_lifecycle::State & state) {this->on_shutdown(state);}

  bool validateGoalShim(typename std::shared_ptr<const typename ComputeCoveragePath::Goal> req)
  {
    return validateGoal(req);
  }

  Robot & robot() {return robot_params_->getRobot();}
  DecompGenerator & decompGen() {return *decomp_gen_;}
  bool defaultGenerateDecomp() const {return default_generate_decomp_;}

private:
  bool activated_{false};
};

TEST(ServerTest, LifecycleTest)
{
  auto node = std::make_shared<ServerShim>();
  rclcpp_lifecycle::State state;
  node->configure(state);
  node->activate(state);
  node->deactivate(state);
  node->cleanup(state);
  node->shutdown(state);
  node.reset();
}

TEST(ServerTest, testUtils)
{
  auto node = std::make_shared<ServerShim>();
  rclcpp_lifecycle::State state;
  node->configure(state);
  node->activate(state);

  auto req = std::make_shared<typename ComputeCoveragePath::Goal>();
  EXPECT_TRUE(node->validateGoalShim(req));
  req->generate_route = false;
  EXPECT_FALSE(node->validateGoalShim(req));
}

TEST(ServerTest, testInvalidRequestRejected)
{
  auto node = std::make_shared<ServerShim>();
  rclcpp_lifecycle::State state;
  node->configure(state);
  node->activate(state);
  auto node_thread = std::make_unique<nav2::NodeThread>(node);

  // Every planning run publishes the field boundary
  auto client_node = std::make_shared<rclcpp::Node>("my_node_invalid");
  int boundaries = 0;
  auto sub = client_node->create_subscription<geometry_msgs::msg::PolygonStamped>(
    "coverage_server/field_boundary", rclcpp::QoS(10),
    [&](geometry_msgs::msg::PolygonStamped::ConstSharedPtr) {boundaries++;});
  while (node->count_subscribers("coverage_server/field_boundary") == 0) {
    std::this_thread::sleep_for(10ms);
  }

  auto action_client =
    rclcpp_action::create_client<opennav_coverage_msgs::action::ComputeCoveragePath>(
    client_node, "compute_coverage_path");
  action_client->wait_for_action_server();

  auto goal_msg = opennav_coverage_msgs::action::ComputeCoveragePath::Goal();
  goal_msg.use_gml_file = true;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  const std::filesystem::path share_dir =
    ament_index_cpp::get_package_share_directory("opennav_coverage");
#pragma GCC diagnostic pop
  goal_msg.gml_field = (share_dir / "test_field.xml").string();

  auto send = [&]() {
      auto future_goal_handle = action_client->async_send_goal(goal_msg);
      EXPECT_EQ(
        rclcpp::spin_until_future_complete(client_node, future_goal_handle),
        rclcpp::FutureReturnCode::SUCCESS);
      auto future_result = action_client->async_get_result(future_goal_handle.get());
      EXPECT_EQ(
        rclcpp::spin_until_future_complete(client_node, future_result),
        rclcpp::FutureReturnCode::SUCCESS);
      return future_result.get();
    };

  goal_msg.generate_route = false;
  goal_msg.generate_path = true;  // path without route is invalid
  auto invalid = send();
  EXPECT_EQ(
    invalid.result->error_code,
    opennav_coverage_msgs::action::ComputeCoveragePath::Result::INVALID_REQUEST);

  // Goals run in order, so the rejected one is fully done once this returns
  goal_msg.generate_path = false;
  auto valid = send();
  EXPECT_EQ(valid.code, rclcpp_action::ResultCode::SUCCEEDED);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(client_node);
  auto deadline = std::chrono::steady_clock::now() + 1s;
  while (std::chrono::steady_clock::now() < deadline) {
    exec.spin_some();
    std::this_thread::sleep_for(10ms);
  }
  // Only the valid goal was planned
  EXPECT_EQ(boundaries, 1);
}

TEST(ServerTest, testServerTransactions)
{
  // Create server
  auto node = std::make_shared<ServerShim>();
  rclcpp_lifecycle::State state;
  node->configure(state);
  node->activate(state);
  auto node_thread = std::make_unique<nav2::NodeThread>(node);

  // Send some requests
  auto client_node = std::make_shared<rclcpp::Node>("my_node");
  auto action_client =
    rclcpp_action::create_client<opennav_coverage_msgs::action::ComputeCoveragePath>(
    client_node, "compute_coverage_path");
  action_client->wait_for_action_server();

  auto goal_msg = opennav_coverage_msgs::action::ComputeCoveragePath::Goal();
  goal_msg.use_gml_file = true;  // Use file
  // get_package_share_directory is deprecated on rolling; silence -Werror (kept for humble/jazzy).
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  const std::filesystem::path share_dir =
    ament_index_cpp::get_package_share_directory("opennav_coverage");
#pragma GCC diagnostic pop
  goal_msg.gml_field = (share_dir / "test_field.xml").string();

  auto future_goal_handle = action_client->async_send_goal(goal_msg);
  EXPECT_EQ(
    rclcpp::spin_until_future_complete(
      client_node,
      future_goal_handle), rclcpp::FutureReturnCode::SUCCESS);

  auto goal_handle = future_goal_handle.get();

  // Wait for the result
  auto future_result = action_client->async_get_result(goal_handle);
  EXPECT_EQ(
    rclcpp::spin_until_future_complete(client_node, future_result),
    rclcpp::FutureReturnCode::SUCCESS);

  // The final result
  auto result = future_result.get();
  EXPECT_EQ(result.code, rclcpp_action::ResultCode::SUCCEEDED);
}

TEST(ServerTest, testDecompPath)
{
  // Create server
  auto node = std::make_shared<ServerShim>();
  rclcpp_lifecycle::State state;
  node->configure(state);
  node->activate(state);
  auto node_thread = std::make_unique<nav2::NodeThread>(node);

  auto client_node = std::make_shared<rclcpp::Node>("my_node_decomp");
  auto action_client =
    rclcpp_action::create_client<opennav_coverage_msgs::action::ComputeCoveragePath>(
    client_node, "compute_coverage_path");
  action_client->wait_for_action_server();

  auto goal_msg = opennav_coverage_msgs::action::ComputeCoveragePath::Goal();
  goal_msg.use_gml_file = true;
  goal_msg.generate_decomp = true;
  goal_msg.decomp_mode.mode = "TRAPEZOIDAL";
  goal_msg.generate_headland = true;
  // Covers decompose + headland + swath only; route/path is covered elsewhere.
  goal_msg.generate_route = false;
  goal_msg.generate_path = false;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  const std::filesystem::path share_dir =
    ament_index_cpp::get_package_share_directory("opennav_coverage");
#pragma GCC diagnostic pop
  goal_msg.gml_field = (share_dir / "test_field.xml").string();

  auto future_goal_handle = action_client->async_send_goal(goal_msg);
  EXPECT_EQ(
    rclcpp::spin_until_future_complete(client_node, future_goal_handle),
    rclcpp::FutureReturnCode::SUCCESS);
  auto goal_handle = future_goal_handle.get();

  auto future_result = action_client->async_get_result(goal_handle);
  EXPECT_EQ(
    rclcpp::spin_until_future_complete(client_node, future_result),
    rclcpp::FutureReturnCode::SUCCESS);

  auto result = future_result.get();
  EXPECT_EQ(result.code, rclcpp_action::ResultCode::SUCCEEDED);
}

TEST(ServerTest, testDecompCustomRouteRejected)
{
  // CUSTOM's order vector can't be split across cells, so combining it with
  // decomposition (multi-cell) must be rejected with INVALID_MODE_SET.
  auto node = std::make_shared<ServerShim>();
  rclcpp_lifecycle::State state;
  node->configure(state);
  node->activate(state);
  auto node_thread = std::make_unique<nav2::NodeThread>(node);

  auto client_node = std::make_shared<rclcpp::Node>("my_node_decomp_custom");
  auto action_client =
    rclcpp_action::create_client<opennav_coverage_msgs::action::ComputeCoveragePath>(
    client_node, "compute_coverage_path");
  action_client->wait_for_action_server();

  auto goal_msg = opennav_coverage_msgs::action::ComputeCoveragePath::Goal();
  goal_msg.use_gml_file = true;
  goal_msg.generate_decomp = true;
  goal_msg.decomp_mode.mode = "TRAPEZOIDAL";
  goal_msg.generate_headland = true;
  goal_msg.generate_route = true;
  goal_msg.route_mode.mode = "CUSTOM";  // order vector -> rejected with decomposition
  goal_msg.generate_path = true;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  const std::filesystem::path share_dir =
    ament_index_cpp::get_package_share_directory("opennav_coverage");
#pragma GCC diagnostic pop
  goal_msg.gml_field = (share_dir / "test_field.xml").string();

  auto future_goal_handle = action_client->async_send_goal(goal_msg);
  EXPECT_EQ(
    rclcpp::spin_until_future_complete(client_node, future_goal_handle),
    rclcpp::FutureReturnCode::SUCCESS);
  auto goal_handle = future_goal_handle.get();

  auto future_result = action_client->async_get_result(goal_handle);
  EXPECT_EQ(
    rclcpp::spin_until_future_complete(client_node, future_result),
    rclcpp::FutureReturnCode::SUCCESS);

  auto result = future_result.get();
  EXPECT_EQ(result.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(
    result.result->error_code,
    opennav_coverage_msgs::action::ComputeCoveragePath::Result::INVALID_MODE_SET);
}

TEST(ServerTest, testDecompPathNoHeadland)
{
  // generate_headland=false exercises the decompose-without-headland swath branch
  auto node = std::make_shared<ServerShim>();
  rclcpp_lifecycle::State state;
  node->configure(state);
  node->activate(state);
  auto node_thread = std::make_unique<nav2::NodeThread>(node);

  auto client_node = std::make_shared<rclcpp::Node>("my_node_decomp_nohl");
  auto action_client =
    rclcpp_action::create_client<opennav_coverage_msgs::action::ComputeCoveragePath>(
    client_node, "compute_coverage_path");
  action_client->wait_for_action_server();

  auto goal_msg = opennav_coverage_msgs::action::ComputeCoveragePath::Goal();
  goal_msg.use_gml_file = true;
  goal_msg.generate_decomp = true;
  goal_msg.decomp_mode.mode = "BOUSTROPHEDON";
  goal_msg.generate_headland = false;
  goal_msg.generate_route = false;
  goal_msg.generate_path = false;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  const std::filesystem::path share_dir =
    ament_index_cpp::get_package_share_directory("opennav_coverage");
#pragma GCC diagnostic pop
  goal_msg.gml_field = (share_dir / "test_field.xml").string();

  auto future_goal_handle = action_client->async_send_goal(goal_msg);
  EXPECT_EQ(
    rclcpp::spin_until_future_complete(client_node, future_goal_handle),
    rclcpp::FutureReturnCode::SUCCESS);
  auto goal_handle = future_goal_handle.get();

  auto future_result = action_client->async_get_result(goal_handle);
  EXPECT_EQ(
    rclcpp::spin_until_future_complete(client_node, future_result),
    rclcpp::FutureReturnCode::SUCCESS);

  auto result = future_result.get();
  EXPECT_EQ(result.code, rclcpp_action::ResultCode::SUCCEEDED);
}

TEST(ServerTest, testTSPRouteNoPath)
{
  // TSP with generate_path=false now succeeds (returns ordered swaths) instead of
  // being rejected — the unified route path removed the old guard.
  auto node = std::make_shared<ServerShim>();
  rclcpp_lifecycle::State state;
  node->configure(state);
  node->activate(state);
  auto node_thread = std::make_unique<nav2::NodeThread>(node);

  auto client_node = std::make_shared<rclcpp::Node>("my_node_tsp_nopath");
  auto action_client =
    rclcpp_action::create_client<opennav_coverage_msgs::action::ComputeCoveragePath>(
    client_node, "compute_coverage_path");
  action_client->wait_for_action_server();

  auto goal_msg = opennav_coverage_msgs::action::ComputeCoveragePath::Goal();
  goal_msg.use_gml_file = true;
  goal_msg.generate_route = true;
  goal_msg.generate_path = false;
  goal_msg.route_mode.mode = "TSP";
  goal_msg.route_mode.tsp_time_limit = 1;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  const std::filesystem::path share_dir =
    ament_index_cpp::get_package_share_directory("opennav_coverage");
#pragma GCC diagnostic pop
  goal_msg.gml_field = (share_dir / "test_field.xml").string();

  auto future_goal_handle = action_client->async_send_goal(goal_msg);
  EXPECT_EQ(
    rclcpp::spin_until_future_complete(client_node, future_goal_handle),
    rclcpp::FutureReturnCode::SUCCESS);
  auto goal_handle = future_goal_handle.get();

  auto future_result = action_client->async_get_result(goal_handle);
  EXPECT_EQ(
    rclcpp::spin_until_future_complete(client_node, future_result),
    rclcpp::FutureReturnCode::SUCCESS);

  auto result = future_result.get();
  EXPECT_EQ(result.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_FALSE(result.result->coverage_path.swaths.empty());
}

TEST(ServerTest, testTSPDecompHeadlandPath)
{
  // TSP + decompose + headland end-to-end. test_field.xml has enough swaths to
  // exceed the global-genRoute cap, so this exercises the per-cell TSP fallback.
  auto node = std::make_shared<ServerShim>();
  rclcpp_lifecycle::State state;
  node->configure(state);
  node->activate(state);
  auto node_thread = std::make_unique<nav2::NodeThread>(node);

  auto client_node = std::make_shared<rclcpp::Node>("my_node_tsp_decomp_hl");
  auto action_client =
    rclcpp_action::create_client<opennav_coverage_msgs::action::ComputeCoveragePath>(
    client_node, "compute_coverage_path");
  action_client->wait_for_action_server();

  auto goal_msg = opennav_coverage_msgs::action::ComputeCoveragePath::Goal();
  goal_msg.use_gml_file = true;
  goal_msg.generate_decomp = true;
  goal_msg.decomp_mode.mode = "TRAPEZOIDAL";
  goal_msg.generate_headland = true;
  goal_msg.generate_route = true;
  goal_msg.generate_path = true;
  goal_msg.route_mode.mode = "TSP";
  // Keep the per-cell OR-Tools search short so CI stays fast.
  goal_msg.route_mode.tsp_time_limit = 1;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  const std::filesystem::path share_dir =
    ament_index_cpp::get_package_share_directory("opennav_coverage");
#pragma GCC diagnostic pop
  goal_msg.gml_field = (share_dir / "test_field.xml").string();

  auto future_goal_handle = action_client->async_send_goal(goal_msg);
  EXPECT_EQ(
    rclcpp::spin_until_future_complete(client_node, future_goal_handle),
    rclcpp::FutureReturnCode::SUCCESS);
  auto goal_handle = future_goal_handle.get();

  auto future_result = action_client->async_get_result(goal_handle);
  EXPECT_EQ(
    rclcpp::spin_until_future_complete(client_node, future_result),
    rclcpp::FutureReturnCode::SUCCESS);

  auto result = future_result.get();
  EXPECT_EQ(result.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_FALSE(result.result->nav_path.poses.empty());
  // Sanity-check the computed path: swaths, connection turns, and task time.
  EXPECT_FALSE(result.result->coverage_path.swaths.empty());
  EXPECT_TRUE(result.result->coverage_path.contains_turns);
  EXPECT_TRUE(std::isfinite(result.result->task_time));
  // Headland connections are HL_SWATH
  const auto & types = result.result->coverage_path.section_types;
  using PC = opennav_coverage_msgs::msg::PathComponents;
  EXPECT_EQ(types.size(), result.result->nav_path.poses.size());
  EXPECT_GT(std::count(types.begin(), types.end(), PC::SWATH), 0);
  EXPECT_GT(std::count(types.begin(), types.end(), PC::HL_SWATH), 0);
}

TEST(ServerTest, testTSPNoDecompPath)
{
  // TSP on a single (non-decomposed) field: the common case, single genRoute call.
  auto node = std::make_shared<ServerShim>();
  rclcpp_lifecycle::State state;
  node->configure(state);
  node->activate(state);
  auto node_thread = std::make_unique<nav2::NodeThread>(node);

  auto client_node = std::make_shared<rclcpp::Node>("my_node_tsp_nodecomp");
  auto action_client =
    rclcpp_action::create_client<opennav_coverage_msgs::action::ComputeCoveragePath>(
    client_node, "compute_coverage_path");
  action_client->wait_for_action_server();

  auto goal_msg = opennav_coverage_msgs::action::ComputeCoveragePath::Goal();
  goal_msg.use_gml_file = true;
  goal_msg.generate_decomp = false;
  goal_msg.generate_headland = true;
  goal_msg.generate_route = true;
  goal_msg.route_mode.mode = "TSP";
  goal_msg.route_mode.tsp_time_limit = 1;
  goal_msg.generate_path = true;
  goal_msg.use_start_pose = false;  // baseline: start point unset
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  const std::filesystem::path share_dir =
    ament_index_cpp::get_package_share_directory("opennav_coverage");
#pragma GCC diagnostic pop
  goal_msg.gml_field = (share_dir / "test_field.xml").string();

  auto future_goal_handle = action_client->async_send_goal(goal_msg);
  EXPECT_EQ(
    rclcpp::spin_until_future_complete(client_node, future_goal_handle),
    rclcpp::FutureReturnCode::SUCCESS);
  auto goal_handle = future_goal_handle.get();

  auto future_result = action_client->async_get_result(goal_handle);
  EXPECT_EQ(
    rclcpp::spin_until_future_complete(client_node, future_result),
    rclcpp::FutureReturnCode::SUCCESS);

  auto result = future_result.get();
  EXPECT_EQ(result.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_FALSE(result.result->nav_path.poses.empty());
  // Sanity-check the computed path: swaths, connection turns, and task time.
  EXPECT_FALSE(result.result->coverage_path.swaths.empty());
  EXPECT_TRUE(result.result->coverage_path.contains_turns);
  EXPECT_TRUE(std::isfinite(result.result->task_time));
}

TEST(ServerTest, testCruiseVelocityTaskTime)
{
  // New server per speed: F2C's turn cache ignores velocity
  auto plan = [](double velocity) {
      auto node = std::make_shared<ServerShim>();
      node->declare_parameter("cruise_velocity", velocity);
      node->declare_parameter("turn_velocity", velocity);
      rclcpp_lifecycle::State state;
      node->configure(state);
      node->activate(state);
      auto node_thread = std::make_unique<nav2::NodeThread>(node);

      auto client_node = std::make_shared<rclcpp::Node>("my_node_cruise_vel");
      auto action_client =
        rclcpp_action::create_client<opennav_coverage_msgs::action::ComputeCoveragePath>(
        client_node, "compute_coverage_path");
      action_client->wait_for_action_server();

      auto goal_msg = opennav_coverage_msgs::action::ComputeCoveragePath::Goal();
      goal_msg.use_gml_file = true;
      goal_msg.generate_route = true;
      goal_msg.generate_path = true;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
      const std::filesystem::path share_dir =
        ament_index_cpp::get_package_share_directory("opennav_coverage");
#pragma GCC diagnostic pop
      goal_msg.gml_field = (share_dir / "test_field.xml").string();

      auto future_goal_handle = action_client->async_send_goal(goal_msg);
      EXPECT_EQ(
        rclcpp::spin_until_future_complete(client_node, future_goal_handle),
        rclcpp::FutureReturnCode::SUCCESS);
      auto future_result = action_client->async_get_result(future_goal_handle.get());
      EXPECT_EQ(
        rclcpp::spin_until_future_complete(client_node, future_result),
        rclcpp::FutureReturnCode::SUCCESS);
      return future_result.get();
    };

  auto base = plan(1.0);
  EXPECT_EQ(base.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_TRUE(std::isfinite(base.result->task_time));
  EXPECT_GT(base.result->task_time, 0.0);

  auto fast = plan(2.0);
  EXPECT_EQ(fast.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_NEAR(fast.result->task_time, base.result->task_time / 2.0, 1e-6);
  EXPECT_FALSE(fast.result->coverage_path.velocities.empty());
  for (const auto v : fast.result->coverage_path.velocities) {
    EXPECT_DOUBLE_EQ(v, 2.0);
  }
}

TEST(ServerTest, testTSPStartPose)
{
  // TSP with use_start_pose starts the path at the given GPS point
  auto node = std::make_shared<ServerShim>();
  rclcpp_lifecycle::State state;
  node->configure(state);
  node->activate(state);
  auto node_thread = std::make_unique<nav2::NodeThread>(node);

  auto client_node = std::make_shared<rclcpp::Node>("my_node_tsp_startpose");
  auto action_client =
    rclcpp_action::create_client<opennav_coverage_msgs::action::ComputeCoveragePath>(
    client_node, "compute_coverage_path");
  action_client->wait_for_action_server();

  auto goal_msg = opennav_coverage_msgs::action::ComputeCoveragePath::Goal();
  goal_msg.use_gml_file = true;
  goal_msg.generate_decomp = false;
  goal_msg.generate_headland = true;
  goal_msg.generate_route = true;
  goal_msg.route_mode.mode = "TSP";
  goal_msg.route_mode.tsp_time_limit = 1;
  goal_msg.generate_path = true;
  goal_msg.use_start_pose = true;
  // First outer-boundary vertex of test_field.xml (GPS); the route/path must begin here.
  goal_msg.start_pose.axis1 = 4.26199990317851;
  goal_msg.start_pose.axis2 = 51.7859704975047;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  const std::filesystem::path share_dir =
    ament_index_cpp::get_package_share_directory("opennav_coverage");
#pragma GCC diagnostic pop
  goal_msg.gml_field = (share_dir / "test_field.xml").string();

  auto future_goal_handle = action_client->async_send_goal(goal_msg);
  EXPECT_EQ(
    rclcpp::spin_until_future_complete(client_node, future_goal_handle),
    rclcpp::FutureReturnCode::SUCCESS);
  auto goal_handle = future_goal_handle.get();

  auto future_result = action_client->async_get_result(goal_handle);
  EXPECT_EQ(
    rclcpp::spin_until_future_complete(client_node, future_result),
    rclcpp::FutureReturnCode::SUCCESS);

  auto result = future_result.get();
  EXPECT_EQ(result.code, rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_FALSE(result.result->nav_path.poses.empty());
  // Output is GPS, so the first pose should sit at the requested start vertex
  EXPECT_NEAR(result.result->nav_path.poses.front().pose.position.x, 4.26199990317851, 1e-4);
  EXPECT_NEAR(result.result->nav_path.poses.front().pose.position.y, 51.7859704975047, 1e-4);

  // The plan starts with the leg from the start pose, and the iterator walks it in order
  auto & cp = result.result->coverage_path;
  ASSERT_FALSE(cp.section_types.empty());
  EXPECT_NE(cp.section_types.front(), opennav_coverage_msgs::msg::PathComponents::SWATH);
  util::PathComponentsIterator it(cp);
  EXPECT_NE(it.getLeadingTurn(), nullptr);
  size_t visited = 0;
  for (; it.isValid(); it.advance()) {
    EXPECT_NE(std::get<0>(it.getNext()), nullptr);
    visited++;
  }
  EXPECT_EQ(visited, cp.swaths.size());
}

TEST(ServerTest, testTSPStartPoseCartesian)
{
  // Cartesian start pose must land at (5,5), not shifted by the field ref point
  auto node = std::make_shared<ServerShim>();
  rclcpp_lifecycle::State state;
  node->configure(state);
  node->setCartesianFrame(true);
  node->activate(state);
  auto node_thread = std::make_unique<nav2::NodeThread>(node);

  auto client_node = std::make_shared<rclcpp::Node>("my_node_tsp_startpose_cart");
  auto action_client =
    rclcpp_action::create_client<opennav_coverage_msgs::action::ComputeCoveragePath>(
    client_node, "compute_coverage_path");
  action_client->wait_for_action_server();

  auto goal_msg = opennav_coverage_msgs::action::ComputeCoveragePath::Goal();
  goal_msg.frame_id = "map";
  goal_msg.generate_headland = false;
  goal_msg.generate_route = true;
  goal_msg.generate_path = true;
  goal_msg.route_mode.mode = "TSP";
  goal_msg.route_mode.tsp_time_limit = 1;
  goal_msg.use_start_pose = true;
  goal_msg.start_pose.axis1 = 5.0;
  goal_msg.start_pose.axis2 = 5.0;
  goal_msg.polygons.resize(1);
  for (const auto & xy : {std::pair<double, double>{5.0, 5.0}, {45.0, 5.0}, {45.0, 45.0},
      {5.0, 45.0}, {5.0, 5.0}})
  {
    opennav_coverage_msgs::msg::Coordinate c;
    c.axis1 = xy.first;
    c.axis2 = xy.second;
    goal_msg.polygons[0].coordinates.push_back(c);
  }

  auto future_goal_handle = action_client->async_send_goal(goal_msg);
  EXPECT_EQ(
    rclcpp::spin_until_future_complete(client_node, future_goal_handle),
    rclcpp::FutureReturnCode::SUCCESS);
  auto goal_handle = future_goal_handle.get();

  auto future_result = action_client->async_get_result(goal_handle);
  EXPECT_EQ(
    rclcpp::spin_until_future_complete(client_node, future_result),
    rclcpp::FutureReturnCode::SUCCESS);

  auto result = future_result.get();
  EXPECT_EQ(result.code, rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_FALSE(result.result->nav_path.poses.empty());
  EXPECT_NEAR(result.result->nav_path.poses.front().pose.position.x, 5.0, 1e-3);
  EXPECT_NEAR(result.result->nav_path.poses.front().pose.position.y, 5.0, 1e-3);
}

TEST(ServerTest, testDynamicParams)
{
  auto node = std::make_shared<ServerShim>();
  rclcpp_lifecycle::State state;
  node->configure(state);
  node->activate(state);

  auto rec_param = std::make_shared<rclcpp::AsyncParametersClient>(
    node->get_node_base_interface(), node->get_node_topics_interface(),
    node->get_node_graph_interface(),
    node->get_node_services_interface());

  auto results = rec_param->set_parameters_atomically(
    {rclcpp::Parameter("default_headland_width", 0.2),
      rclcpp::Parameter("default_swath_angle", 1.0),
      rclcpp::Parameter("default_step_angle", 1.2),
      rclcpp::Parameter("default_turn_point_distance", 0.25),
      rclcpp::Parameter("robot_width", 1.0),
      rclcpp::Parameter("operation_width", 1.12),
      rclcpp::Parameter("default_headland_type", std::string("hi")),
      rclcpp::Parameter("default_path_type", std::string("hi")),
      rclcpp::Parameter("default_path_continuity_type", std::string("hi")),
      rclcpp::Parameter("default_route_type", std::string("hi")),
      rclcpp::Parameter("default_swath_type", std::string("hi")),
      rclcpp::Parameter("default_swath_angle_type", std::string("hi")),
      rclcpp::Parameter("default_allow_overlap", true),
      rclcpp::Parameter("default_spiral_n", 41),
      rclcpp::Parameter("coordinates_in_cartesian_frame", false),
      rclcpp::Parameter("default_custom_order", std::vector<int>{1, 2, 3}),
      // B1-T13: TSP dynamic params
      rclcpp::Parameter("default_tsp_redirect_swaths", false),
      rclcpp::Parameter("default_tsp_time_limit", 5),
      rclcpp::Parameter("default_tsp_search_for_optimum", true),
      rclcpp::Parameter("default_tsp_d_tol", 1e-3),
      rclcpp::Parameter("default_generate_decomp", true),
      rclcpp::Parameter("default_decomp_type", std::string("TRAPEZOIDAL")),
      rclcpp::Parameter("default_decomp_split_angle", 0.7),
      rclcpp::Parameter("min_turning_radius", 0.9),
      rclcpp::Parameter("linear_curv_change", 3.5),
      rclcpp::Parameter("cruise_velocity", 2.0),
      rclcpp::Parameter("turn_velocity", 0.5)});

  rclcpp::spin_until_future_complete(
    node->get_node_base_interface(),
    results);

  EXPECT_EQ(node->get_parameter("default_headland_width").as_double(), 0.2);
  EXPECT_EQ(node->get_parameter("default_headland_type").as_string(), std::string("hi"));
  EXPECT_EQ(node->get_parameter("default_allow_overlap").as_bool(), true);
  EXPECT_EQ(node->get_parameter("default_spiral_n").as_int(), 41);
  EXPECT_EQ(node->get_parameter("coordinates_in_cartesian_frame").as_bool(), false);
  // B1-T13: verify TSP params are declared and callback-connected
  EXPECT_EQ(node->get_parameter("default_tsp_redirect_swaths").as_bool(), false);
  EXPECT_EQ(node->get_parameter("default_tsp_time_limit").as_int(), 5);
  EXPECT_EQ(node->get_parameter("default_tsp_search_for_optimum").as_bool(), true);
  EXPECT_NEAR(node->get_parameter("default_tsp_d_tol").as_double(), 1e-3, 1e-9);

  // Values are applied, not only stored
  EXPECT_TRUE(node->defaultGenerateDecomp());
  EXPECT_EQ(DecompPeek::mode(node->decompGen()), DecompType::TRAPEZOIDAL);
  EXPECT_NEAR(DecompPeek::splitAngle(node->decompGen()), 0.7, 1e-9);
  EXPECT_NEAR(node->robot().getMinTurningRadius(), 0.9, 1e-6);  // stored as curvature
  EXPECT_NEAR(node->robot().getMaxDiffCurv(), 3.5, 1e-9);
  EXPECT_NEAR(node->robot().getCruiseVel(), 2.0, 1e-9);
  EXPECT_NEAR(node->robot().getTurnVel(), 0.5, 1e-9);

  // Independent: cruise leaves the turn velocity alone
  results = rec_param->set_parameters_atomically({rclcpp::Parameter("cruise_velocity", 3.0)});
  rclcpp::spin_until_future_complete(node->get_node_base_interface(), results);
  EXPECT_NEAR(node->robot().getCruiseVel(), 3.0, 1e-9);
  EXPECT_NEAR(node->robot().getTurnVel(), 0.5, 1e-9);
}

}  // namespace opennav_coverage
