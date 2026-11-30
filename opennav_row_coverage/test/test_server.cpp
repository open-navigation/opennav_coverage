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

#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "opennav_row_coverage/row_coverage_server.hpp"
#include "tf2/utils.h"
#include "ament_index_cpp/get_package_share_directory.hpp"

// Luckily, F2C has very high test coverage so we only need to test what we touch

class RosLockGuard
{
public:
  RosLockGuard() {rclcpp::init(0, nullptr);}
  ~RosLockGuard() {rclcpp::shutdown();}
};
RosLockGuard g_rclcpp;

namespace opennav_coverage
{

class ServerShim : public opennav_row_coverage::RowCoverageServer
{
public:
  ServerShim()
  : RowCoverageServer()
  {}
  ~ServerShim()
  {
    // Stop the worker thread before members are destroyed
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
  bool orderIds() const {return order_ids_;}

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
  EXPECT_FALSE(node->validateGoalShim(req));  // rows need a GML file
  req->use_gml_file = true;
  EXPECT_TRUE(node->validateGoalShim(req));
  req->generate_route = false;
  EXPECT_FALSE(node->validateGoalShim(req));
}

TEST(ServerTest, testServerTransactions)
{
  // Create server
  auto node = std::make_shared<ServerShim>();
  rclcpp_lifecycle::State state;
  node->configure(state);
  node->activate(state);
  auto node_thread = std::make_unique<nav2_util::NodeThread>(node);

  // Send some requests
  auto client_node = std::make_shared<rclcpp::Node>("my_node");
  auto action_client =
    rclcpp_action::create_client<opennav_coverage_msgs::action::ComputeCoveragePath>(
    client_node, "compute_coverage_path");
  action_client->wait_for_action_server();

  auto goal_msg = opennav_coverage_msgs::action::ComputeCoveragePath::Goal();
  goal_msg.use_gml_file = true;  // Use file
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  goal_msg.gml_field =
    ament_index_cpp::get_package_share_directory("opennav_coverage") + "/irregular_test_field.xml";
#pragma GCC diagnostic pop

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
    {rclcpp::Parameter("default_turn_point_distance", 0.25),
      rclcpp::Parameter("robot_width", 1.0),
      rclcpp::Parameter("operation_width", 1.12),
      rclcpp::Parameter("default_path_type", std::string("hi")),
      rclcpp::Parameter("default_path_continuity_type", std::string("hi")),
      rclcpp::Parameter("default_route_type", std::string("hi")),
      rclcpp::Parameter("default_swath_type", std::string("hi")),
      rclcpp::Parameter("default_offset", 0.1),
      rclcpp::Parameter("default_spiral_n", 41),
      rclcpp::Parameter("coordinates_in_cartesian_frame", false),
      rclcpp::Parameter("default_custom_order", std::vector<int>{1, 2, 3}),
      rclcpp::Parameter("min_turning_radius", 0.9),
      rclcpp::Parameter("linear_curv_change", 3.5),
      rclcpp::Parameter("order_ids", false),
      rclcpp::Parameter("cruise_velocity", 2.0),
      rclcpp::Parameter("turn_velocity", 0.5)});

  rclcpp::spin_until_future_complete(
    node->get_node_base_interface(),
    results);

  EXPECT_EQ(node->get_parameter("default_swath_type").as_string(), std::string("hi"));
  EXPECT_EQ(node->get_parameter("default_spiral_n").as_int(), 41);
  EXPECT_EQ(node->get_parameter("coordinates_in_cartesian_frame").as_bool(), false);

  // Values are applied, not only stored
  EXPECT_NEAR(node->robot().getMinTurningRadius(), 0.9, 1e-6);  // stored as curvature
  EXPECT_NEAR(node->robot().getMaxDiffCurv(), 3.5, 1e-9);
  EXPECT_FALSE(node->orderIds());
  EXPECT_NEAR(node->robot().getCruiseVel(), 2.0, 1e-9);
  EXPECT_NEAR(node->robot().getTurnVel(), 0.5, 1e-9);
}

}  // namespace opennav_coverage
