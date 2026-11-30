/****************************************************************************
 *
 * Copyright (c) 2026 UAV Project.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * Unit tests for AltitudeControlNode pre-takeoff and post-takeoff validity
 *
 ****************************************************************************/

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#define ALTITUDE_CONTROL_TESTING
#include "../src/altitude_control.cpp"  // NOLINT(build/include)

namespace
{

px4_msgs::msg::VehicleLocalPosition make_valid_ground_msg()
{
  px4_msgs::msg::VehicleLocalPosition msg{};
  msg.xy_valid = true;
  msg.z_valid = true;
  msg.heading_good_for_control = false;
  msg.x = 1.25f;
  msg.y = -0.75f;
  msg.z = -0.05f;
  msg.heading = 1.67f;
  return msg;
}

class AltitudeControlTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  void publish_and_spin(
    const std::shared_ptr<AltitudeControlNode> & control_node,
    const px4_msgs::msg::VehicleLocalPosition & msg)
  {
    auto helper_node = std::make_shared<rclcpp::Node>("test_local_pos_publisher");
    rclcpp::QoS qos(10);
    qos.best_effort();
    qos.transient_local();
    auto pub = helper_node->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
      "/fmu/out/vehicle_local_position_v1", qos);

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(control_node);
    exec.add_node(helper_node);

    pub->publish(msg);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
    while (std::chrono::steady_clock::now() < deadline) {
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }
};

// 1. Ground + valid finite heading + heading_good_for_control=false -> accepted pre-takeoff
TEST_F(AltitudeControlTest, GroundFiniteHeadingWithHeadingGoodFalseAcceptedPreTakeoff)
{
  auto msg = make_valid_ground_msg();
  EXPECT_FALSE(msg.heading_good_for_control);
  EXPECT_TRUE(AltitudeControlNode::is_telemetry_valid(msg, false));
}

// 2. Finite heading with heading_good_for_control=false must not block initial reference lock
TEST_F(AltitudeControlTest, GroundHeadingGoodFalseDoesNotBlockReferenceLock)
{
  auto node = std::make_shared<AltitudeControlNode>();
  EXPECT_FALSE(node->is_position_locked());

  auto msg = make_valid_ground_msg();
  publish_and_spin(node, msg);

  EXPECT_TRUE(node->has_local_position());
  EXPECT_TRUE(node->is_position_locked());
  EXPECT_TRUE(node->is_telemetry_fresh());
  EXPECT_NEAR(node->hold_x(), 1.25, 1e-5);
  EXPECT_NEAR(node->hold_y(), -0.75, 1e-5);
  EXPECT_NEAR(node->hold_yaw(), 1.67, 1e-5);
}

// 3. NaN / Inf heading -> rejected and does not lock reference
TEST_F(AltitudeControlTest, NonFiniteHeadingRejectedAndDoesNotLockReference)
{
  auto nan_msg = make_valid_ground_msg();
  nan_msg.heading = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(AltitudeControlNode::is_telemetry_valid(nan_msg, false));

  auto inf_msg = make_valid_ground_msg();
  inf_msg.heading = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(AltitudeControlNode::is_telemetry_valid(inf_msg, false));

  auto node = std::make_shared<AltitudeControlNode>();
  publish_and_spin(node, nan_msg);
  EXPECT_FALSE(node->has_local_position());
  EXPECT_FALSE(node->is_position_locked());

  publish_and_spin(node, inf_msg);
  EXPECT_FALSE(node->has_local_position());
  EXPECT_FALSE(node->is_position_locked());
}

// 4. Invalid XY -> rejected and does not lock reference
TEST_F(AltitudeControlTest, InvalidXYRejected)
{
  auto flag_invalid = make_valid_ground_msg();
  flag_invalid.xy_valid = false;
  EXPECT_FALSE(AltitudeControlNode::is_telemetry_valid(flag_invalid, false));

  auto x_nan = make_valid_ground_msg();
  x_nan.x = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(AltitudeControlNode::is_telemetry_valid(x_nan, false));

  auto y_inf = make_valid_ground_msg();
  y_inf.y = -std::numeric_limits<float>::infinity();
  EXPECT_FALSE(AltitudeControlNode::is_telemetry_valid(y_inf, false));

  auto node = std::make_shared<AltitudeControlNode>();
  publish_and_spin(node, flag_invalid);
  EXPECT_FALSE(node->is_position_locked());
}

// 5. Invalid Z -> rejected and does not lock reference
TEST_F(AltitudeControlTest, InvalidZRejected)
{
  auto flag_invalid = make_valid_ground_msg();
  flag_invalid.z_valid = false;
  EXPECT_FALSE(AltitudeControlNode::is_telemetry_valid(flag_invalid, false));

  auto z_nan = make_valid_ground_msg();
  z_nan.z = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(AltitudeControlNode::is_telemetry_valid(z_nan, false));

  auto node = std::make_shared<AltitudeControlNode>();
  publish_and_spin(node, flag_invalid);
  EXPECT_FALSE(node->is_position_locked());
}

// 6. Stale telemetry -> rejected before takeoff
TEST_F(AltitudeControlTest, StaleTelemetryRejectedBeforeTakeoff)
{
  auto node = std::make_shared<AltitudeControlNode>();
  EXPECT_FALSE(node->is_telemetry_fresh());

  auto msg = make_valid_ground_msg();
  publish_and_spin(node, msg);
  EXPECT_TRUE(node->is_position_locked());
  EXPECT_TRUE(node->is_telemetry_fresh());

  // Wait beyond TELEMETRY_FRESHNESS_TIMEOUT (1000 ms) without new messages
  std::this_thread::sleep_for(std::chrono::milliseconds(1100));
  EXPECT_FALSE(node->is_telemetry_fresh());
}

// 7. Post-takeoff heading-invalid behavior -> once airborne and heading_good_for_control
//    has been established, subsequent messages with heading_good_for_control=false or
//    non-finite heading are rejected.
TEST_F(AltitudeControlTest, PostTakeoffHeadingInvalidRejectedAfterInFlightAlignment)
{
  auto msg = make_valid_ground_msg();
  // Direct static policy check when require_heading_good_for_control=true
  EXPECT_FALSE(AltitudeControlNode::is_telemetry_valid(msg, true));
  msg.heading_good_for_control = true;
  EXPECT_TRUE(AltitudeControlNode::is_telemetry_valid(msg, true));

  // Node lifecycle check: ground -> climb (<1.5 m) -> in-flight alignment (>1.5 m) -> drop
  auto node = std::make_shared<AltitudeControlNode>();

  // Step A: Ground reference lock with heading_good_for_control=false
  auto ground_msg = make_valid_ground_msg();
  publish_and_spin(node, ground_msg);
  EXPECT_TRUE(node->is_position_locked());
  EXPECT_FALSE(node->has_taken_off());
  EXPECT_FALSE(node->is_heading_good_established());

  // Step B: Initial climb above 0.5 m before PX4 1.5 m mag alignment completes
  auto climb_msg = make_valid_ground_msg();
  climb_msg.z = -1.0f;
  climb_msg.heading_good_for_control = false;
  publish_and_spin(node, climb_msg);
  EXPECT_TRUE(node->has_taken_off());
  EXPECT_FALSE(node->is_heading_good_established());
  EXPECT_NEAR(node->current_z(), -1.0, 1e-5);

  // Step C: Climb above 1.5 m where PX4 sets heading_good_for_control=true
  auto aligned_msg = make_valid_ground_msg();
  aligned_msg.z = -1.8f;
  aligned_msg.heading_good_for_control = true;
  publish_and_spin(node, aligned_msg);
  EXPECT_TRUE(node->has_taken_off());
  EXPECT_TRUE(node->is_heading_good_established());
  EXPECT_NEAR(node->current_z(), -1.8, 1e-5);

  // Step D: Post-takeoff message with heading_good_for_control=false is rejected
  auto degraded_msg = make_valid_ground_msg();
  degraded_msg.z = -2.4f;
  degraded_msg.heading_good_for_control = false;
  publish_and_spin(node, degraded_msg);
  EXPECT_NEAR(node->current_z(), -1.8, 1e-5);
  EXPECT_NEAR(node->hold_yaw(), 1.67, 1e-5);
}

// 8. Constructor validation for target_altitude_m
// (rejects NaN, inf, float overflow; accepts valid & 0.0)
TEST_F(AltitudeControlTest, ConstructorTargetAltitudeValidation)
{
  std::string reason;
  EXPECT_FALSE(AltitudeControlNode::is_target_altitude_valid(
      std::numeric_limits<double>::quiet_NaN(), &reason));
  EXPECT_NE(reason.find("target_altitude_m"), std::string::npos);

  EXPECT_FALSE(AltitudeControlNode::is_target_altitude_valid(
      std::numeric_limits<double>::infinity(), &reason));
  EXPECT_NE(reason.find("target_altitude_m"), std::string::npos);

  EXPECT_FALSE(AltitudeControlNode::is_target_altitude_valid(1e39, &reason));
  EXPECT_NE(reason.find("target_altitude_m"), std::string::npos);

  EXPECT_TRUE(AltitudeControlNode::is_target_altitude_valid(0.0));
  EXPECT_TRUE(AltitudeControlNode::is_target_altitude_valid(2.5));

  // Constructor with invalid initial parameter options must throw std::invalid_argument
  rclcpp::NodeOptions nan_opts;
  nan_opts.parameter_overrides({rclcpp::Parameter("target_altitude_m",
        std::numeric_limits<double>::quiet_NaN())});
  EXPECT_THROW(std::make_shared<AltitudeControlNode>(nan_opts), std::invalid_argument);

  rclcpp::NodeOptions inf_opts;
  inf_opts.parameter_overrides({rclcpp::Parameter("target_altitude_m",
        std::numeric_limits<double>::infinity())});
  EXPECT_THROW(std::make_shared<AltitudeControlNode>(inf_opts), std::invalid_argument);

  rclcpp::NodeOptions overflow_opts;
  overflow_opts.parameter_overrides({rclcpp::Parameter("target_altitude_m", 1e39)});
  EXPECT_THROW(std::make_shared<AltitudeControlNode>(overflow_opts), std::invalid_argument);

  // Constructor with valid altitude and 0.0 (landing) must succeed
  rclcpp::NodeOptions valid_opts;
  valid_opts.parameter_overrides({rclcpp::Parameter("target_altitude_m", 3.5)});
  auto valid_node = std::make_shared<AltitudeControlNode>(valid_opts);
  EXPECT_NEAR(valid_node->target_altitude_m(), 3.5, 1e-5);

  rclcpp::NodeOptions zero_opts;
  zero_opts.parameter_overrides({rclcpp::Parameter("target_altitude_m", 0.0)});
  auto zero_node = std::make_shared<AltitudeControlNode>(zero_opts);
  EXPECT_NEAR(zero_node->target_altitude_m(), 0.0, 1e-5);
}

// 9. Dynamic parameter updates: valid, 0.0, and rejection of invalid values
TEST_F(AltitudeControlTest, RuntimeParameterUpdateValidation)
{
  auto node = std::make_shared<AltitudeControlNode>();
  EXPECT_NEAR(node->target_altitude_m(), 2.0, 1e-5);

  // Valid update to 4.0 m
  auto res1 = node->set_parameter(rclcpp::Parameter("target_altitude_m", 4.0));
  EXPECT_TRUE(res1.successful);
  EXPECT_NEAR(node->target_altitude_m(), 4.0, 1e-5);

  // Valid update to 0.0 m (landing)
  auto res2 = node->set_parameter(rclcpp::Parameter("target_altitude_m", 0.0));
  EXPECT_TRUE(res2.successful);
  EXPECT_NEAR(node->target_altitude_m(), 0.0, 1e-5);

  // Rejected update: NaN
  auto res_nan = node->set_parameter(rclcpp::Parameter("target_altitude_m",
      std::numeric_limits<double>::quiet_NaN()));
  EXPECT_FALSE(res_nan.successful);
  EXPECT_NE(res_nan.reason.find("target_altitude_m"), std::string::npos);
  EXPECT_NEAR(node->target_altitude_m(), 0.0, 1e-5);

  // Rejected update: Infinity
  auto res_inf = node->set_parameter(rclcpp::Parameter("target_altitude_m",
      std::numeric_limits<double>::infinity()));
  EXPECT_FALSE(res_inf.successful);
  EXPECT_NE(res_inf.reason.find("target_altitude_m"), std::string::npos);
  EXPECT_NEAR(node->target_altitude_m(), 0.0, 1e-5);

  // Rejected update: Float overflow
  auto res_overflow = node->set_parameter(rclcpp::Parameter("target_altitude_m", 1e39));
  EXPECT_FALSE(res_overflow.successful);
  EXPECT_NE(res_overflow.reason.find("target_altitude_m"), std::string::npos);
  EXPECT_NEAR(node->target_altitude_m(), 0.0, 1e-5);
}

// 10. Atomic batch update rejection preserves existing target altitude and publish rate
TEST_F(AltitudeControlTest, AtomicBatchUpdateRejectionPreservesOldState)
{
  auto node = std::make_shared<AltitudeControlNode>();
  EXPECT_NEAR(node->target_altitude_m(), 2.0, 1e-5);
  EXPECT_NEAR(node->publish_rate_hz(), 10.0, 1e-5);

  // Atomic batch update: valid altitude (5.0), but invalid publish rate (-1.0)
  // Entire request must be rejected; altitude must remain 2.0
  auto res1 = node->set_parameters_atomically({
      rclcpp::Parameter("target_altitude_m", 5.0),
      rclcpp::Parameter("publish_rate_hz", -1.0)
  });
  EXPECT_FALSE(res1.successful);
  EXPECT_NEAR(node->target_altitude_m(), 2.0, 1e-5);
  EXPECT_NEAR(node->publish_rate_hz(), 10.0, 1e-5);

  // Atomic batch update: invalid altitude (NaN), but valid publish rate (20.0)
  // Entire request must be rejected; publish rate must remain 10.0
  auto res2 = node->set_parameters_atomically({
      rclcpp::Parameter("target_altitude_m", std::numeric_limits<double>::quiet_NaN()),
      rclcpp::Parameter("publish_rate_hz", 20.0)
  });
  EXPECT_FALSE(res2.successful);
  EXPECT_NEAR(node->target_altitude_m(), 2.0, 1e-5);
  EXPECT_NEAR(node->publish_rate_hz(), 10.0, 1e-5);
}

// 11. Default behavior unchanged: No canonical parameters captures telemetry reference
TEST_F(AltitudeControlTest, DefaultBehaviorUnchangedTelemetryReferenceCaptured)
{
  auto node = std::make_shared<AltitudeControlNode>();
  EXPECT_FALSE(node->has_explicit_hold_reference());
  EXPECT_TRUE(std::isnan(node->hold_reference_x_m()));
  EXPECT_TRUE(std::isnan(node->hold_reference_y_m()));
  EXPECT_TRUE(std::isnan(node->hold_reference_yaw_rad()));

  auto msg = make_valid_ground_msg();  // x=1.25, y=-0.75, heading=1.67
  publish_and_spin(node, msg);

  EXPECT_TRUE(node->is_position_locked());
  EXPECT_NEAR(node->hold_x(), 1.25, 1e-5);
  EXPECT_NEAR(node->hold_y(), -0.75, 1e-5);
  EXPECT_NEAR(node->hold_yaw(), 1.67, 1e-5);
}

// 12. Explicit canonical reference: locks configured values independent of telemetry
TEST_F(AltitudeControlTest, ExplicitCanonicalReferenceOverridesTelemetry)
{
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({
      rclcpp::Parameter("target_altitude_m", 3.0),
      rclcpp::Parameter("hold_reference_x_m", 0.0),
      rclcpp::Parameter("hold_reference_y_m", 0.0),
      rclcpp::Parameter("hold_reference_yaw_rad", 1.6733)
  });
  auto node = std::make_shared<AltitudeControlNode>(opts);
  EXPECT_TRUE(node->has_explicit_hold_reference());
  EXPECT_NEAR(node->hold_reference_x_m(), 0.0, 1e-5);
  EXPECT_NEAR(node->hold_reference_y_m(), 0.0, 1e-5);
  EXPECT_NEAR(node->hold_reference_yaw_rad(), 1.6733, 1e-5);

  // Publish telemetry that has non-zero x, y, and different yaw
  px4_msgs::msg::VehicleLocalPosition msg{};
  msg.xy_valid = true;
  msg.z_valid = true;
  msg.heading_good_for_control = false;
  msg.x = 2.5f;
  msg.y = -1.8f;
  msg.z = -0.05f;
  msg.heading = 0.5f;

  publish_and_spin(node, msg);

  EXPECT_TRUE(node->is_position_locked());
  // Hold reference must be the explicit canonical setpoint, NOT telemetry values
  EXPECT_NEAR(node->hold_x(), 0.0, 1e-5);
  EXPECT_NEAR(node->hold_y(), 0.0, 1e-5);
  EXPECT_NEAR(node->hold_yaw(), 1.6733, 1e-5);
  EXPECT_NEAR(node->target_altitude_m(), 3.0, 1e-5);
}

// 13. Altitude behavior unchanged: Z / target altitude semantics remain identical
TEST_F(AltitudeControlTest, AltitudeBehaviorUnchangedWithExplicitReference)
{
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({
      rclcpp::Parameter("target_altitude_m", 2.5),
      rclcpp::Parameter("hold_reference_x_m", 1.0),
      rclcpp::Parameter("hold_reference_y_m", -2.0),
      rclcpp::Parameter("hold_reference_yaw_rad", 0.0)
  });
  auto node = std::make_shared<AltitudeControlNode>(opts);
  EXPECT_NEAR(node->target_altitude_m(), 2.5, 1e-5);

  auto msg = make_valid_ground_msg();
  publish_and_spin(node, msg);

  EXPECT_TRUE(node->is_position_locked());
  EXPECT_NEAR(node->hold_x(), 1.0, 1e-5);
  EXPECT_NEAR(node->hold_y(), -2.0, 1e-5);
  EXPECT_NEAR(node->hold_yaw(), 0.0, 1e-5);
  EXPECT_NEAR(node->target_altitude_m(), 2.5, 1e-5);
}

// 14. Invalid or partial canonical values fallback to telemetry capture
TEST_F(AltitudeControlTest, InvalidOrPartialCanonicalValuesFallbackToTelemetry)
{
  // Case A: Partial NaN (x and y finite, yaw NaN)
  {
    rclcpp::NodeOptions opts;
    opts.parameter_overrides({
        rclcpp::Parameter("hold_reference_x_m", 0.0),
        rclcpp::Parameter("hold_reference_y_m", 0.0),
        rclcpp::Parameter("hold_reference_yaw_rad", std::numeric_limits<double>::quiet_NaN())
    });
    auto node = std::make_shared<AltitudeControlNode>(opts);
    EXPECT_FALSE(node->has_explicit_hold_reference());

    auto msg = make_valid_ground_msg();
    publish_and_spin(node, msg);
    EXPECT_TRUE(node->is_position_locked());
    EXPECT_NEAR(node->hold_x(), 1.25, 1e-5);
    EXPECT_NEAR(node->hold_y(), -0.75, 1e-5);
    EXPECT_NEAR(node->hold_yaw(), 1.67, 1e-5);
  }

  // Case B: Infinity in one parameter
  {
    rclcpp::NodeOptions opts;
    opts.parameter_overrides({
        rclcpp::Parameter("hold_reference_x_m", std::numeric_limits<double>::infinity()),
        rclcpp::Parameter("hold_reference_y_m", 0.0),
        rclcpp::Parameter("hold_reference_yaw_rad", 1.6733)
    });
    auto node = std::make_shared<AltitudeControlNode>(opts);
    EXPECT_FALSE(node->has_explicit_hold_reference());

    auto msg = make_valid_ground_msg();
    publish_and_spin(node, msg);
    EXPECT_TRUE(node->is_position_locked());
    EXPECT_NEAR(node->hold_x(), 1.25, 1e-5);
    EXPECT_NEAR(node->hold_y(), -0.75, 1e-5);
    EXPECT_NEAR(node->hold_yaw(), 1.67, 1e-5);
  }
}

// 15. No runtime reference mutation:
// locked reference cannot be changed by telemetry or dynamic params
TEST_F(AltitudeControlTest, NoRuntimeReferenceMutation)
{
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({
      rclcpp::Parameter("hold_reference_x_m", 0.0),
      rclcpp::Parameter("hold_reference_y_m", 0.0),
      rclcpp::Parameter("hold_reference_yaw_rad", 1.6733)
  });
  auto node = std::make_shared<AltitudeControlNode>(opts);

  // Initial telemetry lock
  auto msg1 = make_valid_ground_msg();
  publish_and_spin(node, msg1);
  EXPECT_TRUE(node->is_position_locked());
  EXPECT_NEAR(node->hold_x(), 0.0, 1e-5);
  EXPECT_NEAR(node->hold_y(), 0.0, 1e-5);
  EXPECT_NEAR(node->hold_yaw(), 1.6733, 1e-5);

  // Subsequent telemetry with different values must NOT mutate hold reference
  px4_msgs::msg::VehicleLocalPosition msg2{};
  msg2.xy_valid = true;
  msg2.z_valid = true;
  msg2.heading_good_for_control = true;
  msg2.x = 9.99f;
  msg2.y = -8.88f;
  msg2.z = -2.00f;
  msg2.heading = -0.5f;
  publish_and_spin(node, msg2);

  EXPECT_NEAR(node->hold_x(), 0.0, 1e-5);
  EXPECT_NEAR(node->hold_y(), 0.0, 1e-5);
  EXPECT_NEAR(node->hold_yaw(), 1.6733, 1e-5);

  // Dynamic parameter modification of hold_reference must be rejected
  auto res_x = node->set_parameter(rclcpp::Parameter("hold_reference_x_m", 5.0));
  EXPECT_FALSE(res_x.successful);
  EXPECT_NE(res_x.reason.find("initialization-only"), std::string::npos);
  EXPECT_NEAR(node->hold_x(), 0.0, 1e-5);

  auto res_y = node->set_parameter(rclcpp::Parameter("hold_reference_y_m", 5.0));
  EXPECT_FALSE(res_y.successful);
  EXPECT_NE(res_y.reason.find("initialization-only"), std::string::npos);
  EXPECT_NEAR(node->hold_y(), 0.0, 1e-5);

  auto res_yaw = node->set_parameter(rclcpp::Parameter("hold_reference_yaw_rad", 0.0));
  EXPECT_FALSE(res_yaw.successful);
  EXPECT_NE(res_yaw.reason.find("initialization-only"), std::string::npos);
  EXPECT_NEAR(node->hold_yaw(), 1.6733, 1e-5);
}

// ---- B7 follow input -------------------------------------------------------------------------

using Clock = std::chrono::steady_clock;

std::shared_ptr<AltitudeControlNode> make_follow_node(bool enabled, double altitude = 3.0)
{
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({
      rclcpp::Parameter("target_altitude_m", altitude),
      rclcpp::Parameter("hold_reference_x_m", 0.0),
      rclcpp::Parameter("hold_reference_y_m", 0.0),
      rclcpp::Parameter("hold_reference_yaw_rad", 1.6733),
      rclcpp::Parameter("enable_follow_input", enabled)
  });
  return std::make_shared<AltitudeControlNode>(opts);
}

geometry_msgs::msg::PointStamped make_sp(double x, double y, int64_t stamp_ns = 1000)
{
  geometry_msgs::msg::PointStamped m;
  m.header.frame_id = "px4_local_ned";
  m.header.stamp = rclcpp::Time(stamp_ns, RCL_ROS_TIME);
  m.point.x = x;
  m.point.y = y;
  m.point.z = std::numeric_limits<double>::quiet_NaN();
  return m;
}

px4_msgs::msg::VehicleLocalPosition airborne_msg()
{
  auto msg = make_valid_ground_msg();
  msg.z = -3.0f;
  msg.heading_good_for_control = true;
  return msg;
}

TEST_F(AltitudeControlTest, FollowDefaultOffIgnoresInputAndKeepsHold)
{
  auto node = make_follow_node(false);
  publish_and_spin(node, airborne_msg());
  EXPECT_FALSE(node->follow_enabled());
  EXPECT_FALSE(node->handle_follow_setpoint(make_sp(1.0, 1.0), Clock::now()));
  node->update_follow_command(Clock::now());
  node->update_follow_command(Clock::now() + std::chrono::seconds(1));
  EXPECT_DOUBLE_EQ(node->cmd_x(), node->hold_x());
  EXPECT_DOUBLE_EQ(node->cmd_y(), node->hold_y());
}

TEST_F(AltitudeControlTest, FollowParametersAreInitOnlyAndValidated)
{
  auto node = make_follow_node(true);
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("enable_follow_input", false)).successful);
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("follow_max_speed_mps", 5.0)).successful);
  rclcpp::NodeOptions bad;
  bad.parameter_overrides({rclcpp::Parameter("follow_geofence_m", -1.0)});
  EXPECT_THROW(std::make_shared<AltitudeControlNode>(bad), std::invalid_argument);
}

TEST_F(AltitudeControlTest, FollowRejectsBadSetpoints)
{
  auto node = make_follow_node(true);
  publish_and_spin(node, airborne_msg());
  const auto t = Clock::now();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(node->handle_follow_setpoint(make_sp(nan, 0.0), t));
  EXPECT_FALSE(node->handle_follow_setpoint(
      make_sp(0.0, std::numeric_limits<double>::infinity()), t));
  auto wrong_frame = make_sp(1.0, 0.0);
  wrong_frame.header.frame_id = "map";
  EXPECT_FALSE(node->handle_follow_setpoint(wrong_frame, t));
  EXPECT_FALSE(node->handle_follow_setpoint(make_sp(8.5, 0.0), t));   // outside 8 m geofence
  EXPECT_TRUE(node->handle_follow_setpoint(make_sp(1.0, 0.0, 2000), t));
  EXPECT_FALSE(node->handle_follow_setpoint(make_sp(1.0, 0.0, 1999), t));  // stamp regress
  EXPECT_TRUE(node->handle_follow_setpoint(make_sp(1.0, 0.0, 2000), t));   // equal stamp ok
  // Short gap (< 2 * follow_timeout_s / 1.0 s) still rejects backwards stamp.
  EXPECT_FALSE(node->handle_follow_setpoint(
      make_sp(1.0, 0.0, 1500), t + std::chrono::milliseconds(300)));
  // After an outage > max(1.0, 2 * follow_timeout_s), a new stamp epoch is accepted.
  EXPECT_TRUE(node->handle_follow_setpoint(
      make_sp(1.5, 0.0, 1500), t + std::chrono::milliseconds(1200)));
  EXPECT_FALSE(node->handle_follow_setpoint(
      make_sp(1.5, 0.0, 1400), t + std::chrono::milliseconds(1250)));
}

TEST_F(AltitudeControlTest, FollowSpeedLimitedAndConvergesWithoutOvershoot)
{
  auto node = make_follow_node(true);
  publish_and_spin(node, airborne_msg());
  auto t = Clock::now();
  node->update_follow_command(t);  // no setpoint yet: only sets the tick baseline
  ASSERT_TRUE(node->handle_follow_setpoint(make_sp(3.0, 0.0), t));
  for (int i = 1; i <= 10; ++i) {
    node->update_follow_command(t + std::chrono::milliseconds(40 * i));
    EXPECT_NEAR(node->cmd_x(), 0.02 * i, 1e-6);  // 0.5 m/s * 0.04 s per tick
    EXPECT_DOUBLE_EQ(node->cmd_y(), 0.0);
  }
  // Large dt is clamped to 0.2 s, so exactly 0.1 m per call at 0.5 m/s.
  const double before = node->cmd_x();
  const auto later = Clock::now() + std::chrono::seconds(10);
  ASSERT_TRUE(node->handle_follow_setpoint(make_sp(3.0, 0.0, 3000), later));
  node->update_follow_command(later);
  EXPECT_NEAR(node->cmd_x() - before, 0.1, 1e-9);
}

TEST_F(AltitudeControlTest, FollowStaleSetpointHoldsLastCommand)
{
  auto node = make_follow_node(true);
  publish_and_spin(node, airborne_msg());
  const auto t = Clock::now();
  ASSERT_TRUE(node->handle_follow_setpoint(make_sp(3.0, 0.0), t));
  node->update_follow_command(t);
  node->update_follow_command(t + std::chrono::milliseconds(200));
  const double held = node->cmd_x();
  EXPECT_GT(held, 0.0);
  // 0.6 s after receipt (> follow_timeout_s 0.5): no more motion, no return to hold.
  node->update_follow_command(t + std::chrono::milliseconds(600));
  node->update_follow_command(t + std::chrono::milliseconds(800));
  EXPECT_DOUBLE_EQ(node->cmd_x(), held);
}

TEST_F(AltitudeControlTest, FollowDoesNotMoveBeforeTakeoff)
{
  auto node = make_follow_node(true);
  publish_and_spin(node, make_valid_ground_msg());  // z = -0.05, on the ground
  ASSERT_FALSE(node->has_taken_off());
  const auto t = Clock::now();
  ASSERT_TRUE(node->handle_follow_setpoint(make_sp(3.0, 0.0), t));
  node->update_follow_command(t);
  node->update_follow_command(t + std::chrono::milliseconds(100));
  EXPECT_DOUBLE_EQ(node->cmd_x(), node->hold_x());
}

TEST_F(AltitudeControlTest, FollowIgnoredWhileLanding)
{
  auto node = make_follow_node(true, 0.0);  // target altitude 0 = land request
  publish_and_spin(node, airborne_msg());
  const auto t = Clock::now();
  ASSERT_TRUE(node->handle_follow_setpoint(make_sp(3.0, 0.0), t));
  node->update_follow_command(t);
  node->update_follow_command(t + std::chrono::milliseconds(100));
  EXPECT_DOUBLE_EQ(node->cmd_x(), node->hold_x());
}

TEST_F(AltitudeControlTest, FollowCommandStaysInsideGeofence)
{
  auto node = make_follow_node(true);
  publish_and_spin(node, airborne_msg());
  auto t = Clock::now();
  ASSERT_TRUE(node->handle_follow_setpoint(make_sp(5.6, 5.6), t));  // |.| = 7.92 m
  node->update_follow_command(t);
  for (int i = 1; i <= 400; ++i) {
    const auto now = t + std::chrono::milliseconds(100 * i);
    node->handle_follow_setpoint(make_sp(5.6, 5.6, 1000 + i), Clock::now());
    node->update_follow_command(now);
    EXPECT_LE(std::hypot(node->cmd_x(), node->cmd_y()), 8.0);
  }
}

}  // namespace
