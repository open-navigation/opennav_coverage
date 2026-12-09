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
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"
#include "opennav_coverage/utils.hpp"
#include "tf2/utils.hpp"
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

TEST(UtilsTests, TestpointToPoint32)
{
  geometry_msgs::msg::Point32 pt_in;
  pt_in.x = 1.0;
  pt_in.y = 1.1;
  pt_in.z = 1.2;
  geometry_msgs::msg::Point pt_out = util::pointToPoint32(pt_in);
  EXPECT_NEAR(pt_out.x, 1.0, 1e-6);
  EXPECT_NEAR(pt_out.y, 1.1, 1e-6);
  EXPECT_NEAR(pt_out.z, 1.2, 1e-6);
}

TEST(UtilsTests, TestToFieldFrameCartesian)
{
  // Cartesian start point is moved into the field's ref-subtracted local frame
  F2CLinearRing ring;
  ring.addPoint(5.0, 5.0);
  ring.addPoint(15.0, 5.0);
  ring.addPoint(15.0, 15.0);
  ring.addPoint(5.0, 5.0);
  F2CCells cells;
  cells.addGeometry(F2CCell(ring));
  F2CField field(cells);
  ASSERT_DOUBLE_EQ(field.getRefPoint().getX(), 5.0);  // F2CField subtracts the first vertex
  ASSERT_DOUBLE_EQ(field.getRefPoint().getY(), 5.0);

  // The field corner (5,5) maps to the local origin; (10,8) maps to (5,3)
  F2CPoint corner = util::toFieldFrame(F2CPoint(5.0, 5.0), field, true);
  EXPECT_DOUBLE_EQ(corner.getX(), 0.0);
  EXPECT_DOUBLE_EQ(corner.getY(), 0.0);
  F2CPoint inside = util::toFieldFrame(F2CPoint(10.0, 8.0), field, true);
  EXPECT_DOUBLE_EQ(inside.getX(), 5.0);
  EXPECT_DOUBLE_EQ(inside.getY(), 3.0);
}

TEST(UtilsTests, TestToFieldFrameGPS)
{
  // GPS start point lands in the field's local frame
  F2CLinearRing ring;
  ring.addPoint(-1.0, 40.0);
  ring.addPoint(-1.0, 40.001);
  ring.addPoint(-0.999, 40.001);
  ring.addPoint(-0.999, 40.0);
  ring.addPoint(-1.0, 40.0);
  F2CCells cells;
  cells.addGeometry(F2CCell(ring));
  F2CField field(cells);
  field.setCRS("EPSG:4326");
  f2c::Transform::transformToUTM(field);

  // The first ring vertex is the field's reference, so it maps to the local origin
  F2CPoint local = util::toFieldFrame(F2CPoint(-1.0, 40.0), field, false);
  EXPECT_NEAR(local.getX(), 0.0, 1e-3);
  EXPECT_NEAR(local.getY(), 0.0, 1e-3);
}

TEST(UtilsTests, TestpointToMsg)
{
  Point pt_in{1.0, 2.0, 3.0};
  geometry_msgs::msg::Point32 pt_out = util::toMsg(pt_in);
  EXPECT_EQ(pt_out.x, 1.0);
  EXPECT_EQ(pt_out.y, 2.0);
  EXPECT_EQ(pt_out.z, 3.0);
}

TEST(UtilsTests, TestpathStateToMsg)
{
  PathState state_in;
  state_in.point = Point(1.0, 2.0, 3.0);
  state_in.angle = M_PI;

  std_msgs::msg::Header header_in;
  header_in.frame_id = "map";
  header_in.stamp.sec = 123;
  geometry_msgs::msg::PoseStamped pose_out = util::toMsg(state_in, header_in);
  EXPECT_EQ(pose_out.header, header_in);
  EXPECT_EQ(pose_out.pose.position.x, 1.0);
  EXPECT_EQ(pose_out.pose.position.y, 2.0);
  EXPECT_EQ(pose_out.pose.position.z, 3.0);
  EXPECT_NEAR(tf2::getYaw(pose_out.pose.orientation), M_PI, 0.01);
}

TEST(UtilsTests, TesttoUpper)
{
  std::string test_str = "hi";
  util::toUpper(test_str);
  EXPECT_EQ(test_str, std::string("HI"));
}

TEST(UtilsTests, TesttoCoveragePathMsg1)
{
  bool ordered = false;
  std_msgs::msg::Header header_in;
  header_in.frame_id = "test";
  Swaths swaths_in;
  F2CField field;

  swaths_in.push_back(Swath());
  swaths_in.push_back(Swath());
  swaths_in.push_back(Swath());

  auto msg = util::toCoveragePathMsg(swaths_in, field, ordered, header_in, true);
  EXPECT_EQ(msg.header.frame_id, "test");
  EXPECT_EQ(msg.swaths_ordered, false);
  EXPECT_EQ(msg.swaths.size(), 3u);
  EXPECT_EQ(msg.contains_turns, false);

  ordered = true;
  swaths_in = Swaths();
  msg = util::toCoveragePathMsg(swaths_in, field, ordered, header_in, true);
  EXPECT_EQ(msg.swaths_ordered, true);
  EXPECT_EQ(msg.swaths.size(), 0u);
  EXPECT_EQ(msg.contains_turns, false);
}

TEST(UtilsTests, TesttoNavPathMsg)
{
  std_msgs::msg::Header header_in;
  header_in.frame_id = "test";
  header_in.stamp.sec = 123;
  header_in.stamp.nanosec = 456;
  Path path_in;
  path_in.getStates().resize(10);
  // v2 default-initializes PathState::type to SWATH; mark as TURN so each state
  // yields one pose (consecutive SWATHs at the same point would densify to one).
  for (auto & state : path_in.getStates()) {
    state.type = f2c::types::PathSectionType::TURN;
  }
  F2CField field;

  auto msg = util::toNavPathMsg(path_in, field, header_in, true, 0.1);
  EXPECT_EQ(msg.header.frame_id, "test");
  EXPECT_EQ(msg.poses.size(), 10u);
  for (const auto & pose : msg.poses) {
    EXPECT_EQ(pose.header, header_in);
  }
}

TEST(UtilsTests, TesttoCoveragePathMsg2)
{
  std_msgs::msg::Header header_in;
  header_in.frame_id = "test";
  header_in.stamp.sec = 123;
  Path path_in;
  F2CField field;

  auto msg = util::toCoveragePathMsg(path_in, field, header_in, true);
  EXPECT_EQ(msg.swaths.size(), 0u);
  EXPECT_EQ(msg.turns.size(), 0u);
  EXPECT_EQ(msg.contains_turns, true);
  EXPECT_EQ(msg.swaths_ordered, true);

  // states are not valid (e.g. non-marked as turn or swath). SWATH/TURN/HL_SWATH
  // are all handled now, so cast an out-of-range value to trigger the error.
  path_in.getStates().resize(10);
  path_in.getStates()[0].type = static_cast<f2c::types::PathSectionType>(99);
  EXPECT_THROW(util::toCoveragePathMsg(path_in, field, header_in, true), std::runtime_error);

  // Now lets make it valid
  using f2c::types::PathSectionType;
  path_in.getStates()[0].type = PathSectionType::SWATH;
  path_in.getStates()[1].type = PathSectionType::SWATH;
  path_in.getStates()[2].type = PathSectionType::TURN;
  path_in.getStates()[3].type = PathSectionType::TURN;
  path_in.getStates()[4].type = PathSectionType::SWATH;
  path_in.getStates()[5].type = PathSectionType::SWATH;
  path_in.getStates()[6].type = PathSectionType::TURN;
  path_in.getStates()[7].type = PathSectionType::TURN;
  path_in.getStates()[8].type = PathSectionType::SWATH;
  path_in.getStates()[9].type = PathSectionType::SWATH;

  msg = util::toCoveragePathMsg(path_in, field, header_in, true);
  EXPECT_EQ(msg.swaths.size(), 3u);
  ASSERT_EQ(msg.turns.size(), 2u);
  for (const auto & turn : msg.turns) {
    ASSERT_EQ(turn.poses.size(), 3u);  // 2 states + the next swath's start
    for (const auto & pose : turn.poses) {
      EXPECT_EQ(pose.header, header_in);
    }
  }

  path_in.getStates()[0].type = PathSectionType::TURN;
  path_in.getStates()[1].type = PathSectionType::TURN;
  path_in.getStates()[2].type = PathSectionType::SWATH;
  path_in.getStates()[3].type = PathSectionType::SWATH;
  path_in.getStates()[4].type = PathSectionType::TURN;
  path_in.getStates()[5].type = PathSectionType::TURN;
  path_in.getStates()[6].type = PathSectionType::SWATH;
  path_in.getStates()[7].type = PathSectionType::SWATH;
  path_in.getStates()[8].type = PathSectionType::TURN;
  path_in.getStates()[9].type = PathSectionType::TURN;

  msg = util::toCoveragePathMsg(path_in, field, header_in, true);
  EXPECT_EQ(msg.swaths.size(), 2u);
  EXPECT_EQ(msg.turns.size(), 3u);
  EXPECT_EQ(msg.turns[0].poses.size(), 3u);  // 2 states + the next swath's start
}

// HL_SWATH goes into turns, not swaths
TEST(UtilsTests, TesttoCoveragePathMsgHLSwath)
{
  using f2c::types::PathSectionType;
  std_msgs::msg::Header header_in;
  header_in.frame_id = "test";
  F2CField field;

  // Only HL_SWATH: one turn, 3 states + end point
  {
    Path path_in;
    path_in.getStates().resize(3);
    for (auto & s : path_in.getStates()) {
      s.type = PathSectionType::HL_SWATH;
    }

    auto msg = util::toCoveragePathMsg(path_in, field, header_in, true);
    EXPECT_EQ(msg.swaths.size(), 0u);
    ASSERT_EQ(msg.turns.size(), 1u);
    EXPECT_EQ(msg.turns[0].poses.size(), 4u);
    EXPECT_EQ(msg.contains_turns, true);
    EXPECT_EQ(msg.swaths_ordered, true);
  }

  // HL_SWATH -> TURN -> SWATH
  {
    Path path_in;
    path_in.getStates().resize(6);
    path_in.getStates()[0].type = PathSectionType::HL_SWATH;
    path_in.getStates()[1].type = PathSectionType::HL_SWATH;
    path_in.getStates()[2].type = PathSectionType::TURN;
    path_in.getStates()[3].type = PathSectionType::TURN;
    path_in.getStates()[4].type = PathSectionType::SWATH;
    path_in.getStates()[5].type = PathSectionType::SWATH;

    auto msg = util::toCoveragePathMsg(path_in, field, header_in, true);
    EXPECT_EQ(msg.swaths.size(), 1u);
    ASSERT_EQ(msg.turns.size(), 1u);
    EXPECT_EQ(msg.turns[0].poses.size(), 5u);  // 4 states + the swath start
  }

  // SWATH -> HL_SWATH -> TURN -> SWATH
  {
    Path path_in;
    path_in.getStates().resize(7);
    path_in.getStates()[0].type = PathSectionType::SWATH;
    path_in.getStates()[1].type = PathSectionType::SWATH;
    path_in.getStates()[2].type = PathSectionType::HL_SWATH;
    path_in.getStates()[3].type = PathSectionType::HL_SWATH;
    path_in.getStates()[4].type = PathSectionType::TURN;
    path_in.getStates()[5].type = PathSectionType::TURN;
    path_in.getStates()[6].type = PathSectionType::SWATH;

    auto msg = util::toCoveragePathMsg(path_in, field, header_in, true);
    EXPECT_EQ(msg.swaths.size(), 2u);
    ASSERT_EQ(msg.turns.size(), 1u);
    EXPECT_EQ(msg.turns[0].poses.size(), 5u);  // 4 states + the swath start
  }

  // TURN -> HL_SWATH: 4 states + end point
  {
    Path path_in;
    path_in.getStates().resize(4);
    path_in.getStates()[0].type = PathSectionType::TURN;
    path_in.getStates()[1].type = PathSectionType::TURN;
    path_in.getStates()[2].type = PathSectionType::HL_SWATH;
    path_in.getStates()[3].type = PathSectionType::HL_SWATH;

    auto msg = util::toCoveragePathMsg(path_in, field, header_in, true);
    EXPECT_EQ(msg.swaths.size(), 0u);
    ASSERT_EQ(msg.turns.size(), 1u);
    EXPECT_EQ(msg.turns[0].poses.size(), 5u);
  }

  // Ends in HL_SWATH: end point kept
  {
    Path path_in;
    PathState swath;
    swath.type = PathSectionType::SWATH;
    swath.point = Point(0.0, 0.0);
    swath.angle = 0.0;
    swath.len = 5.0;
    path_in.addState(swath);
    PathState hl = swath;
    hl.type = PathSectionType::HL_SWATH;
    hl.point = Point(5.0, 0.0);
    path_in.addState(hl);

    auto msg = util::toCoveragePathMsg(path_in, field, header_in, true);
    EXPECT_EQ(msg.swaths.size(), 1u);
    ASSERT_EQ(msg.turns.size(), 1u);
    ASSERT_EQ(msg.turns[0].poses.size(), 2u);
    const auto & poses = msg.turns[0].poses;
    EXPECT_NEAR(poses.back().pose.position.x - poses.front().pose.position.x, 5.0, 1e-6);
    EXPECT_NEAR(poses.back().pose.position.y, poses.front().pose.position.y, 1e-6);
  }
}

// A turn ends where the next swath starts, even after a long HL_SWATH leg
TEST(UtilsTests, TesttoCoveragePathMsgTurnReachesSwath)
{
  using f2c::types::PathSectionType;
  std_msgs::msg::Header header_in;
  F2CField field;

  Path path_in;
  PathState s;
  s.angle = 0.0;
  s.type = PathSectionType::HL_SWATH;
  s.len = 8.0;
  s.point = Point(0.0, 0.0);
  path_in.addState(s);
  s.type = PathSectionType::SWATH;
  s.len = 5.0;
  s.point = Point(8.0, 0.0);
  path_in.addState(s);

  auto msg = util::toCoveragePathMsg(path_in, field, header_in, true);
  ASSERT_EQ(msg.turns.size(), 1u);
  ASSERT_EQ(msg.swaths.size(), 1u);
  const auto & end = msg.turns[0].poses.back().pose.position;
  EXPECT_NEAR(end.x, msg.swaths[0].start.x, 1e-6);
  EXPECT_NEAR(end.y, msg.swaths[0].start.y, 1e-6);
}

// Start-pose plans: turn, swath, turn, swath, turn
TEST(UtilsTests, TestPathComponentsIteratorLeadingTurn)
{
  using PC = opennav_coverage_msgs::msg::PathComponents;
  PC msg;
  msg.contains_turns = true;
  msg.swaths_ordered = true;
  msg.swaths.resize(2);
  msg.turns.resize(3);
  for (size_t i = 0; i < msg.turns.size(); i++) {
    msg.turns[i].header.frame_id = std::to_string(i);
  }

  // Without section_types, more turns than swaths is invalid
  EXPECT_THROW(opennav_coverage::util::PathComponentsIterator it(msg), std::runtime_error);

  msg.section_types = {PC::TURN, PC::SWATH, PC::TURN, PC::SWATH, PC::TURN};
  opennav_coverage::util::PathComponentsIterator it(msg);
  ASSERT_NE(it.getLeadingTurn(), nullptr);
  EXPECT_EQ(it.getLeadingTurn()->header.frame_id, "0");
  unsigned int i = 0;
  for (; it.isValid(); it.advance()) {
    auto next = it.getNext();
    EXPECT_EQ(std::get<0>(next), &msg.swaths[i]);
    ASSERT_NE(std::get<1>(next), nullptr);
    EXPECT_EQ(std::get<1>(next)->header.frame_id, std::to_string(i + 1));
    i++;
  }
  EXPECT_EQ(i, 2u);

  // Plans starting with a swath have no leading turn
  msg.section_types.front() = PC::SWATH;
  msg.turns.resize(2);
  opennav_coverage::util::PathComponentsIterator it2(msg);
  EXPECT_EQ(it2.getLeadingTurn(), nullptr);
}

// section_types is parallel to poses
TEST(UtilsTests, TesttoNavPathMsgSectionTypes)
{
  using f2c::types::PathSectionType;
  std_msgs::msg::Header header_in;
  header_in.frame_id = "test";
  F2CField field;

  Path path_in;
  PathState s;
  s.angle = 0.0;
  s.len = 1.0;
  s.type = PathSectionType::SWATH;
  s.point = Point(0.0, 0.0);
  path_in.addState(s);
  s.type = PathSectionType::TURN;
  s.point = Point(1.0, 0.0);
  path_in.addState(s);
  s.type = PathSectionType::HL_SWATH;
  s.point = Point(2.0, 0.0);
  path_in.addState(s);

  opennav_coverage_msgs::msg::PathComponents::_section_types_type types;
  auto nav_path = util::toNavPathMsg(
    path_in, field, header_in, true, 0.1f, nullptr, nullptr, &types);
  ASSERT_EQ(types.size(), nav_path.poses.size());
  ASSERT_FALSE(types.empty());

  // Order: SWATH..., TURN, HL_SWATH...
  EXPECT_EQ(types.front(), opennav_coverage_msgs::msg::PathComponents::SWATH);
  EXPECT_EQ(types.back(), opennav_coverage_msgs::msg::PathComponents::HL_SWATH);
  EXPECT_TRUE(std::is_sorted(types.begin(), types.end()));
  EXPECT_EQ(
    std::count(types.begin(), types.end(), opennav_coverage_msgs::msg::PathComponents::TURN), 1);

  // Output is cleared on each call
  util::toNavPathMsg(path_in, field, header_in, true, 0.1f, nullptr, nullptr, &types);
  EXPECT_EQ(types.size(), nav_path.poses.size());
}

TEST(UtilsTests, TestgetFieldFromGoal)
{
  auto goal = std::make_shared<typename ComputeCoveragePath::Goal>();

  // No polygons set
  EXPECT_THROW(util::getFieldFromGoal(goal), std::invalid_argument);

  // Polygons set invalid
  goal->polygons.resize(1);
  goal->polygons[0].coordinates.resize(3);
  goal->polygons[0].coordinates[2].axis1 = 1.0;
  EXPECT_THROW(util::getFieldFromGoal(goal), std::invalid_argument);

  // Should work now, with a trivial polygon of 3 nodes of (0, 0)
  goal->polygons[0].coordinates[2].axis1 = 0.0;
  auto field = util::getFieldFromGoal(goal);
  EXPECT_EQ(field.getField().getGeometry(0).getGeometry(0).size(), 3u);

  // Test with inner polygons, first invalid
  goal->polygons.resize(2);
  goal->polygons[1].coordinates.resize(3);
  goal->polygons[1].coordinates[2].axis1 = 1.0;
  EXPECT_THROW(util::getFieldFromGoal(goal), std::invalid_argument);

  // Now valid
  goal->polygons[0].coordinates[0].axis1 = 0.0;
  goal->polygons[1].coordinates[0].axis1 = 1.0;
  auto field2 = util::getFieldFromGoal(goal);
  EXPECT_EQ(field2.getField().getGeometry(0).getGeometry(1).size(), 3u);
}

TEST(UtilsTests, TesttoNavPathMsgDiscreteSwathPointCount)
{
  // A single SWATH state with len=1.0 at step=0.1 → n_steps = round(1.0/0.1) = 10
  std_msgs::msg::Header header_in;
  header_in.frame_id = "test";
  Path path_in;
  PathState s;
  s.type = f2c::types::PathSectionType::SWATH;
  s.point = Point(0.0, 0.0);
  s.len = 1.0;
  s.angle = 0.0;
  path_in.addState(s);
  F2CField field;

  auto msg = util::toNavPathMsg(path_in, field, header_in, true, 0.1f);
  EXPECT_EQ(msg.poses.size(), 10u);
}

TEST(UtilsTests, TesttoNavPathMsgTurnUnchanged)
{
  // TURN states must pass through discretizeSwath unmodified (regression guard)
  std_msgs::msg::Header header_in;
  header_in.frame_id = "test";
  Path path_in;
  path_in.getStates().resize(10);
  for (auto & state : path_in.getStates()) {
    state.type = f2c::types::PathSectionType::TURN;
  }
  F2CField field;

  auto msg = util::toNavPathMsg(path_in, field, header_in, true, 0.1f);
  EXPECT_EQ(msg.poses.size(), 10u);
}

TEST(UtilsTests, TestGetTaskTime)
{
  Path path;
  PathState s;
  s.len = 5.0;
  s.velocity = 2.0;
  path.addState(s);

  EXPECT_NEAR(path.getTaskTime(), 2.5, 0.01);
}

TEST(UtilsTests, TestGetTaskTimeZeroVelocity)
{
  // velocity=0 → getTaskTime() returns inf; caller must guard with std::isfinite
  Path path;
  PathState s;
  s.len = 1.0;
  s.velocity = 0.0;
  path.addState(s);

  EXPECT_FALSE(std::isfinite(path.getTaskTime()));
  const double guarded = std::isfinite(path.getTaskTime()) ? path.getTaskTime() : 0.0;
  EXPECT_NEAR(guarded, 0.0, 1e-9);
}

TEST(UtilsTests, TestGetTaskTimeEmptyPath)
{
  Path empty;
  EXPECT_NEAR(empty.getTaskTime(), 0.0, 1e-9);
}

TEST(UtilsTests, TestPathComponentsIterator)
{
  opennav_coverage_msgs::msg::PathComponents msg;

  // Sizes don't match
  msg.swaths.resize(4);
  EXPECT_THROW(opennav_coverage::util::PathComponentsIterator it(msg), std::runtime_error);

  // Isn't properly filled in to contain turns
  msg.turns.resize(4);
  EXPECT_THROW(opennav_coverage::util::PathComponentsIterator it(msg), std::runtime_error);

  // Isn't properly filled in to be ordered
  msg.contains_turns = true;
  EXPECT_THROW(opennav_coverage::util::PathComponentsIterator it(msg), std::runtime_error);

  // Now should work
  msg.swaths_ordered = true;
  EXPECT_NO_THROW(opennav_coverage::util::PathComponentsIterator it(msg));

  unsigned int i = 0;
  opennav_coverage::util::PathComponentsIterator it(msg);
  for (; it.isValid(); it.advance()) {
    auto curr_row_info = it.getNext();

    // Always should be valid
    (void)std::get<0>(curr_row_info)->start;

    if (i < 3) {
      // Always should be before last
      (void)std::get<1>(curr_row_info)->poses;
    }
    i++;
  }

  // validate that our iteration value is equal to the size of the input swath
  EXPECT_EQ(i, msg.swaths.size());

  auto last_row_info = it.getNext();
  EXPECT_EQ(std::get<1>(last_row_info), nullptr);
}

// B.6-T2: empty path → velocity and is_backward vectors are empty
TEST(UtilsTests, TesttoNavPathMsgEmptyVelocity)
{
  std_msgs::msg::Header header_in;
  Path empty_path;
  F2CField field;
  std::vector<double> vels;
  std::vector<bool> dirs;

  auto nav_path = util::toNavPathMsg(empty_path, field, header_in, true, 0.1f, &vels, &dirs);
  EXPECT_TRUE(nav_path.poses.empty());
  EXPECT_TRUE(vels.empty());
  EXPECT_TRUE(dirs.empty());
}

// B.6-T3: forward-only path → all is_backward entries are false
TEST(UtilsTests, TesttoNavPathMsgForwardOnly)
{
  std_msgs::msg::Header header_in;
  header_in.frame_id = "test";
  Path path_in;
  PathState s;
  s.type = f2c::types::PathSectionType::SWATH;
  s.point = Point(0.0, 0.0);
  s.len = 1.0;
  s.angle = 0.0;
  s.velocity = 1.5;
  s.dir = f2c::types::PathDirection::FORWARD;
  path_in.addState(s);
  F2CField field;

  std::vector<double> vels;
  std::vector<bool> dirs;
  auto nav_path = util::toNavPathMsg(path_in, field, header_in, true, 0.1f, &vels, &dirs);

  EXPECT_EQ(nav_path.poses.size(), vels.size());
  EXPECT_EQ(nav_path.poses.size(), dirs.size());
  for (const auto & d : dirs) {
    EXPECT_FALSE(d);
  }
  for (const auto & v : vels) {
    EXPECT_NEAR(v, 1.5, 1e-6);
  }
}

// B.6-T1: velocity and is_backward values match PathState fields after discretizeSwath
TEST(UtilsTests, TesttoNavPathMsgWithVelocity)
{
  std_msgs::msg::Header header_in;
  header_in.frame_id = "test";
  Path path_in;

  PathState swath;
  swath.type = f2c::types::PathSectionType::SWATH;
  swath.point = Point(0.0, 0.0);
  swath.len = 1.0;
  swath.angle = 0.0;
  swath.velocity = 2.0;
  swath.dir = f2c::types::PathDirection::BACKWARD;
  path_in.addState(swath);

  PathState turn;
  turn.type = f2c::types::PathSectionType::TURN;
  turn.velocity = 0.5;
  turn.dir = f2c::types::PathDirection::FORWARD;
  path_in.addState(turn);

  F2CField field;
  std::vector<double> vels;
  std::vector<bool> dirs;
  auto nav_path = util::toNavPathMsg(path_in, field, header_in, true, 0.1f, &vels, &dirs);

  EXPECT_EQ(nav_path.poses.size(), vels.size());
  EXPECT_EQ(nav_path.poses.size(), dirs.size());
  // SWATH states: velocity=2.0, direction=BACKWARD
  EXPECT_NEAR(vels[0], 2.0, 1e-6);
  EXPECT_TRUE(dirs[0]);
  // TURN state: velocity=0.5, direction=FORWARD
  EXPECT_NEAR(vels.back(), 0.5, 1e-6);
  EXPECT_FALSE(dirs.back());
}

// HL_SWATH states must carry velocity/direction through toNavPathMsg like SWATH does.
TEST(UtilsTests, TesttoNavPathMsgHLSwathVelocity)
{
  std_msgs::msg::Header header_in;
  header_in.frame_id = "test";
  Path path_in;

  PathState hl_swath;
  hl_swath.type = f2c::types::PathSectionType::HL_SWATH;
  hl_swath.point = Point(0.0, 0.0);
  hl_swath.len = 1.0;
  hl_swath.angle = 0.0;
  hl_swath.velocity = 1.5;
  hl_swath.dir = f2c::types::PathDirection::FORWARD;
  path_in.addState(hl_swath);

  PathState turn;
  turn.type = f2c::types::PathSectionType::TURN;
  turn.velocity = 0.5;
  turn.dir = f2c::types::PathDirection::BACKWARD;
  path_in.addState(turn);

  F2CField field;
  std::vector<double> vels;
  std::vector<bool> dirs;
  auto nav_path = util::toNavPathMsg(path_in, field, header_in, true, 0.1f, &vels, &dirs);

  EXPECT_EQ(nav_path.poses.size(), vels.size());
  EXPECT_EQ(nav_path.poses.size(), dirs.size());
  // HL_SWATH state: velocity=1.5, direction=FORWARD. Now densified like SWATH
  // (the path's discretizeSwath splits HL_SWATH too), so every sub-point keeps vel/dir.
  EXPECT_NEAR(vels[0], 1.5, 1e-6);
  EXPECT_FALSE(dirs[0]);
  // TURN state: velocity=0.5, direction=BACKWARD
  EXPECT_NEAR(vels.back(), 0.5, 1e-6);
  EXPECT_TRUE(dirs.back());
}

// B.6+B.7 integration: poses, velocities, is_backward sizes must match after discretizeSwath
TEST(UtilsTests, TesttoNavPathMsgDensifyVelocitySizeMatch)
{
  std_msgs::msg::Header header_in;
  header_in.frame_id = "test";
  Path path_in;

  PathState swath;
  swath.type = f2c::types::PathSectionType::SWATH;
  swath.len = 1.0;
  swath.velocity = 1.5;
  swath.dir = f2c::types::PathDirection::FORWARD;
  path_in.addState(swath);

  PathState turn;
  turn.type = f2c::types::PathSectionType::TURN;
  turn.velocity = 0.5;
  turn.dir = f2c::types::PathDirection::BACKWARD;
  path_in.addState(turn);
  path_in.addState(turn);

  F2CField field;
  std::vector<double> vels;
  std::vector<bool> dirs;
  auto nav_path = util::toNavPathMsg(path_in, field, header_in, true, 0.1f, &vels, &dirs);

  EXPECT_EQ(nav_path.poses.size(), vels.size());
  EXPECT_EQ(nav_path.poses.size(), dirs.size());
  // SWATH poses are forward; TURN poses are backward
  EXPECT_FALSE(dirs[0]);
  EXPECT_TRUE(dirs.back());
}

// HL_SWATH must be densified, not passed through as a single waypoint.
TEST(UtilsTests, TesttoNavPathMsgHLSwathDensified)
{
  std_msgs::msg::Header header_in;
  header_in.frame_id = "test";
  Path path_in;

  PathState hl_swath;
  hl_swath.type = f2c::types::PathSectionType::HL_SWATH;
  hl_swath.point = Point(0.0, 0.0);
  hl_swath.len = 1.0;
  hl_swath.angle = 0.0;
  hl_swath.velocity = 1.0;
  hl_swath.dir = f2c::types::PathDirection::FORWARD;
  path_in.addState(hl_swath);

  F2CField field;
  auto nav_path = util::toNavPathMsg(path_in, field, header_in, true, 0.1f);

  // len 1.0 at 0.1 spacing -> ~10 sub-points
  EXPECT_GT(nav_path.poses.size(), 5u);
}

// Headland perimeter loop is built from a field boundary as HL_SWATH states,
// starting at the boundary vertex closest to the given anchor.
TEST(UtilsTests, TesttoHeadlandPerimeterPath)
{
  F2CLinearRing ring;
  ring.addPoint(0.0, 0.0);
  ring.addPoint(10.0, 0.0);
  ring.addPoint(10.0, 10.0);
  ring.addPoint(0.0, 10.0);
  ring.addPoint(0.0, 0.0);
  Field area(ring);

  // Anchor closest to (10, 10) -> loop should start there.
  Path path = util::toHeadlandPerimeterPath(area, 1.0, Point(9.0, 9.0));

  EXPECT_EQ(path.size(), 4u);
  for (const auto & s : path.getStates()) {
    EXPECT_EQ(s.type, f2c::types::PathSectionType::HL_SWATH);
    EXPECT_NEAR(s.velocity, 1.0, 1e-6);
  }
  EXPECT_NEAR(path[0].point.getX(), 10.0, 1e-6);
  EXPECT_NEAR(path[0].point.getY(), 10.0, 1e-6);
}

// A straight swath is a single F2C v2 state, so its message must end where the swath ends.
TEST(UtilsTests, TesttoCoveragePathMsgSwathEnd)
{
  using f2c::types::PathSectionType;
  Path path;
  PathState swath;
  swath.point = Point(0.0, 0.0);
  swath.angle = 0.0;
  swath.len = 10.0;
  swath.dir = f2c::types::PathDirection::FORWARD;
  swath.type = PathSectionType::SWATH;
  path.addState(swath);
  PathState turn = swath;
  turn.point = Point(10.0, 0.0);
  turn.len = 1.0;
  turn.type = PathSectionType::TURN;
  path.addState(turn);
  PathState back = swath;
  back.point = Point(10.0, 1.0);
  back.angle = M_PI;
  path.addState(back);

  std_msgs::msg::Header header;
  auto msg = util::toCoveragePathMsg(path, F2CField(), header, true);
  ASSERT_EQ(msg.swaths.size(), 2u);
  EXPECT_NEAR(msg.swaths[0].end.x, 10.0, 1e-6);
  EXPECT_NEAR(msg.swaths[1].start.x, 10.0, 1e-6);
  EXPECT_NEAR(msg.swaths[1].end.x, 0.0, 1e-6);
}

// In GPS mode the path is densified in meters before it is converted to degrees.
TEST(UtilsTests, TesttoNavPathMsgGPSDensified)
{
  F2CLinearRing ring;
  ring.addPoint(-1.0, 40.0);
  ring.addPoint(-1.0, 40.001);
  ring.addPoint(-0.999, 40.001);
  ring.addPoint(-0.999, 40.0);
  ring.addPoint(-1.0, 40.0);
  F2CCells cells;
  cells.addGeometry(F2CCell(ring));
  F2CField field(cells);
  field.setCRS("EPSG:4326");
  f2c::Transform::transformToUTM(field);

  Path path;
  PathState swath;
  swath.point = Point(0.0, 0.0);
  swath.angle = 0.0;
  swath.len = 10.0;
  swath.dir = f2c::types::PathDirection::FORWARD;
  swath.type = f2c::types::PathSectionType::SWATH;
  path.addState(swath);

  std_msgs::msg::Header header;
  auto msg = util::toNavPathMsg(path, field, header, false, 0.1);
  EXPECT_GE(msg.poses.size(), 100u);
  EXPECT_NEAR(msg.poses.front().pose.position.x, -1.0, 1e-5);
  EXPECT_NEAR(msg.poses.front().pose.position.y, 40.0, 1e-5);
}

}  // namespace opennav_coverage
