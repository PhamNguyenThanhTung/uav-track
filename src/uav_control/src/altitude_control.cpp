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
 * ROS 2 Altitude Controller for UAV using PX4 Offboard Mode
 *
 ****************************************************************************/

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>

using namespace std::chrono_literals;

class AltitudeControlNode : public rclcpp::Node
{
public:
  static bool is_target_altitude_valid(double altitude_m, std::string * reason = nullptr)
  {
    if (std::isnan(altitude_m)) {
      if (reason) {
        *reason = "target_altitude_m must be finite (received NaN)";
      }
      return false;
    }
    if (std::isinf(altitude_m)) {
      if (reason) {
        *reason = "target_altitude_m must be finite (received infinity)";
      }
      return false;
    }
    if (std::abs(altitude_m) > static_cast<double>(std::numeric_limits<float>::max())) {
      if (reason) {
        *reason = "target_altitude_m exceeds representable float range";
      }
      return false;
    }
    return true;
  }

  explicit AltitudeControlNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("altitude_control", options)
  {
    // Declare parameters with default values
    this->declare_parameter<double>("target_altitude_m", 2.0);
    this->declare_parameter<double>("publish_rate_hz", 10.0);
    // Optional canonical hold reference parameters (PX4 local NED frame)
    // Default NaN (unset); controller captures telemetry unless all 3 are finite.
    this->declare_parameter<double>("hold_reference_x_m", std::numeric_limits<double>::quiet_NaN());
    this->declare_parameter<double>("hold_reference_y_m", std::numeric_limits<double>::quiet_NaN());
    this->declare_parameter<double>("hold_reference_yaw_rad",
      std::numeric_limits<double>::quiet_NaN());

    // Optional follow input (B7). Disabled by default; initialization-only.
    this->declare_parameter<bool>("enable_follow_input", false);
    this->declare_parameter<double>("follow_timeout_s", 0.5);
    this->declare_parameter<double>("follow_max_speed_mps", 0.5);
    this->declare_parameter<double>("follow_geofence_m", 8.0);

    target_altitude_m_ = this->get_parameter("target_altitude_m").as_double();
    publish_rate_hz_ = this->get_parameter("publish_rate_hz").as_double();
    hold_reference_x_m_ = this->get_parameter("hold_reference_x_m").as_double();
    hold_reference_y_m_ = this->get_parameter("hold_reference_y_m").as_double();
    hold_reference_yaw_rad_ = this->get_parameter("hold_reference_yaw_rad").as_double();

    follow_enabled_ = this->get_parameter("enable_follow_input").as_bool();
    follow_timeout_s_ = this->get_parameter("follow_timeout_s").as_double();
    follow_max_speed_mps_ = this->get_parameter("follow_max_speed_mps").as_double();
    follow_geofence_m_ = this->get_parameter("follow_geofence_m").as_double();
    for (const double v : {follow_timeout_s_, follow_max_speed_mps_, follow_geofence_m_}) {
      if (!std::isfinite(v) || v <= 0.0) {
        RCLCPP_FATAL(this->get_logger(),
                     "follow_timeout_s, follow_max_speed_mps and follow_geofence_m must be "
                     "finite and positive.");
        throw std::invalid_argument("invalid follow parameter");
      }
    }

    std::string alt_reason;
    if (!is_target_altitude_valid(target_altitude_m_, &alt_reason)) {
      RCLCPP_FATAL(this->get_logger(),
                   "Invalid target_altitude_m: %f. %s.",
                   target_altitude_m_, alt_reason.c_str());
      throw std::invalid_argument(alt_reason);
    }

    if (!is_publish_rate_valid(publish_rate_hz_)) {
      RCLCPP_FATAL(this->get_logger(),
                   "Invalid publish_rate_hz: %f. Must produce a finite, representable period.",
                   publish_rate_hz_);
      throw std::invalid_argument("publish_rate_hz must produce a finite, representable period");
    }

    RCLCPP_INFO(this->get_logger(), "Starting AltitudeControlNode");
    RCLCPP_INFO(this->get_logger(), "Target altitude: %.2f m", target_altitude_m_);
    RCLCPP_INFO(this->get_logger(), "Publish rate: %.2f Hz", publish_rate_hz_);

    // Register parameter callback for dynamic runtime updates
    param_callback_handle_ = this->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        double requested_target_altitude = target_altitude_m_;
        double requested_publish_rate = publish_rate_hz_;
        bool target_altitude_changed = false;
        bool publish_rate_changed = false;

        for (const auto & param : parameters) {
          const auto & name = param.get_name();
          if (name == "hold_reference_x_m" || name == "hold_reference_y_m" ||
          name == "hold_reference_yaw_rad")
          {
            result.successful = false;
            result.reason =
            "hold_reference parameters are initialization-only and "
            "cannot be modified dynamically";
            return result;
          }

          if (name == "enable_follow_input" || name == "follow_timeout_s" ||
          name == "follow_max_speed_mps" || name == "follow_geofence_m")
          {
            result.successful = false;
            result.reason = "follow parameters are initialization-only";
            return result;
          }

          if (name == "target_altitude_m") {
            const double candidate_altitude = param.as_double();
            std::string reason;
            if (!is_target_altitude_valid(candidate_altitude, &reason)) {
              result.successful = false;
              result.reason = reason;
              return result;
            }
            requested_target_altitude = candidate_altitude;
            target_altitude_changed = true;
          } else if (name == "publish_rate_hz") {
            const double candidate_rate = param.as_double();
            if (!is_publish_rate_valid(candidate_rate)) {
              result.successful = false;
              result.reason = "publish_rate_hz must produce a finite, representable period";
              return result;
            }
            requested_publish_rate = candidate_rate;
            publish_rate_changed = true;
          }
        }

        if (target_altitude_changed) {
          target_altitude_m_ = requested_target_altitude;
          RCLCPP_INFO(this->get_logger(), "Target altitude updated to: %.2f m", target_altitude_m_);
        }
        if (publish_rate_changed) {
          // The node uses rclcpp::spin's single-threaded executor. Defer timer
          // replacement to the timer callback so the parameter service never
          // mutates the timer that may currently be executing.
          pending_publish_rate_hz_.store(requested_publish_rate, std::memory_order_release);
          RCLCPP_INFO(this->get_logger(),
                      "Publish rate update queued: %.2f Hz (applies on the next control tick)",
                      requested_publish_rate);
        }
        return result;
      });

    // QoS for PX4:
    // Publications to FMU: best effort, volatile durability
    rclcpp::QoS pub_qos(10);
    pub_qos.best_effort();
    pub_qos.durability_volatile();

    // Subscriptions from FMU: best effort, transient local
    rclcpp::QoS sub_qos(10);
    sub_qos.best_effort();
    sub_qos.transient_local();

    // Publishers
    offboard_control_mode_pub_ = this->create_publisher<px4_msgs::msg::OffboardControlMode>(
      "/fmu/in/offboard_control_mode", pub_qos);
    trajectory_setpoint_pub_ = this->create_publisher<px4_msgs::msg::TrajectorySetpoint>(
      "/fmu/in/trajectory_setpoint", pub_qos);
    vehicle_command_pub_ = this->create_publisher<px4_msgs::msg::VehicleCommand>(
      "/fmu/in/vehicle_command", pub_qos);

    // Subscribers (supporting both versioned and unversioned topic names)
    local_pos_sub_v1_ = this->create_subscription<px4_msgs::msg::VehicleLocalPosition>(
      "/fmu/out/vehicle_local_position_v1", sub_qos,
      std::bind(&AltitudeControlNode::local_position_callback, this, std::placeholders::_1));

    local_pos_sub_ = this->create_subscription<px4_msgs::msg::VehicleLocalPosition>(
      "/fmu/out/vehicle_local_position", sub_qos,
      std::bind(&AltitudeControlNode::local_position_callback, this, std::placeholders::_1));

    if (follow_enabled_) {
      rclcpp::QoS follow_qos(1);
      follow_qos.reliable();
      follow_qos.durability_volatile();
      follow_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
        "/motion_arbiter/follow_setpoint", follow_qos,
        [this](const geometry_msgs::msg::PointStamped::SharedPtr msg) {
          if (msg) {
            handle_follow_setpoint(*msg, std::chrono::steady_clock::now());
          }
        });
      rclcpp::QoS applied_qos(10);
      applied_qos.reliable();
      applied_qos.durability_volatile();
      applied_xy_pub_ = this->create_publisher<geometry_msgs::msg::PointStamped>(
        "/altitude_control/applied_xy", applied_qos);
      RCLCPP_INFO(this->get_logger(),
                  "Follow input ENABLED: timeout %.2f s, max speed %.2f m/s, geofence %.2f m",
                  follow_timeout_s_, follow_max_speed_mps_, follow_geofence_m_);
    }

    // Control loop timer
    timer_ = this->create_wall_timer(
      timer_period_from_rate(publish_rate_hz_),
      std::bind(&AltitudeControlNode::control_timer_callback, this));
  }

  static bool is_telemetry_valid(
    const px4_msgs::msg::VehicleLocalPosition & msg,
    bool require_heading_good_for_control = false)
  {
    if (!msg.xy_valid || !msg.z_valid) {
      return false;
    }
    if (require_heading_good_for_control && !msg.heading_good_for_control) {
      return false;
    }
    if (!std::isfinite(msg.x) || !std::isfinite(msg.y) || !std::isfinite(msg.z) ||
      !std::isfinite(msg.heading))
    {
      return false;
    }
    return true;
  }

  bool is_telemetry_fresh() const
  {
    if (!has_local_position_) {
      return false;
    }
    auto now = std::chrono::steady_clock::now();
    return (now - last_position_rx_time_) <= TELEMETRY_FRESHNESS_TIMEOUT;
  }

  bool follow_enabled() const
  {
    return follow_enabled_;
  }

  double cmd_x() const
  {
    return follow_enabled_ ? cmd_x_ : hold_x_;
  }

  double cmd_y() const
  {
    return follow_enabled_ ? cmd_y_ : hold_y_;
  }

  // Accepts a follow setpoint if it is well-formed and inside the geofence around the hold
  // reference. Receipt time is recorded on the steady clock (this node runs on wall time).
  bool handle_follow_setpoint(
    const geometry_msgs::msg::PointStamped & msg,
    std::chrono::steady_clock::time_point rx_time)
  {
    if (!follow_enabled_ || !position_locked_) {
      return false;
    }
    if (msg.header.frame_id != "px4_local_ned" || !std::isfinite(msg.point.x) ||
      !std::isfinite(msg.point.y))
    {
      follow_warn("follow setpoint rejected: bad frame_id or non-finite value");
      return false;
    }
    const int64_t stamp_ns = rclcpp::Time(msg.header.stamp).nanoseconds();
    // Allow re-synchronizing to a new stamp epoch after a prolonged stream outage
    // (e.g. arbiter disable/re-enable or clock rewind recovery) while still rejecting
    // backwards stamps within an active stream.
    if (have_follow_setpoint_ && rx_time > last_follow_rx_time_ &&
      std::chrono::duration<double>(rx_time - last_follow_rx_time_).count() >
      std::max(1.0, 2.0 * follow_timeout_s_))
    {
      have_follow_setpoint_ = false;
    }
    if (have_follow_setpoint_ && stamp_ns < last_follow_stamp_ns_) {
      follow_warn("follow setpoint rejected: stamp went backwards");
      return false;
    }
    if (std::hypot(msg.point.x - hold_x_, msg.point.y - hold_y_) > follow_geofence_m_) {
      follow_warn("follow setpoint rejected: outside geofence");
      return false;
    }
    follow_goal_x_ = msg.point.x;
    follow_goal_y_ = msg.point.y;
    last_follow_stamp_ns_ = stamp_ns;
    last_follow_rx_time_ = rx_time;
    have_follow_setpoint_ = true;
    return true;
  }

  // Moves the commanded XY toward the latest valid follow setpoint, or holds it.
  void update_follow_command(std::chrono::steady_clock::time_point now)
  {
    if (!follow_enabled_ || !position_locked_) {
      return;
    }
    if (!follow_cmd_initialized_) {
      cmd_x_ = hold_x_;
      cmd_y_ = hold_y_;
      follow_cmd_initialized_ = true;
    }
    double dt = 0.0;
    if (last_follow_tick_) {
      dt = std::chrono::duration<double>(now - *last_follow_tick_).count();
    }
    last_follow_tick_ = now;
    dt = std::clamp(dt, 0.0, 0.2);

    const bool active =
      has_taken_off_ && is_telemetry_fresh() && target_altitude_m_ > 0.0 &&
      have_follow_setpoint_ &&
      std::chrono::duration<double>(now - last_follow_rx_time_).count() <= follow_timeout_s_;
    if (!active) {
      return;
    }
    const double dx = follow_goal_x_ - cmd_x_;
    const double dy = follow_goal_y_ - cmd_y_;
    const double dist = std::hypot(dx, dy);
    const double max_step = follow_max_speed_mps_ * dt;
    if (dist <= max_step) {
      cmd_x_ = follow_goal_x_;
      cmd_y_ = follow_goal_y_;
    } else if (dist > 0.0) {
      cmd_x_ += dx / dist * max_step;
      cmd_y_ += dy / dist * max_step;
    }
  }

  bool is_position_locked() const
  {
    return position_locked_;
  }

  bool has_local_position() const
  {
    return has_local_position_;
  }

  bool has_taken_off() const
  {
    return has_taken_off_;
  }

  bool is_heading_good_established() const
  {
    return heading_good_established_;
  }

  double hold_x() const
  {
    return hold_x_;
  }

  double hold_y() const
  {
    return hold_y_;
  }

  double hold_yaw() const
  {
    return hold_yaw_;
  }

  double hold_reference_x_m() const
  {
    return hold_reference_x_m_;
  }

  double hold_reference_y_m() const
  {
    return hold_reference_y_m_;
  }

  double hold_reference_yaw_rad() const
  {
    return hold_reference_yaw_rad_;
  }

  bool has_explicit_hold_reference() const
  {
    return std::isfinite(hold_reference_x_m_) &&
           std::isfinite(hold_reference_y_m_) &&
           std::isfinite(hold_reference_yaw_rad_);
  }

  double current_x() const
  {
    return current_x_;
  }

  double current_y() const
  {
    return current_y_;
  }

  double current_z() const
  {
    return current_z_;
  }

  double current_yaw() const
  {
    return current_yaw_;
  }

  double target_altitude_m() const
  {
    return target_altitude_m_;
  }

  double publish_rate_hz() const
  {
    return publish_rate_hz_;
  }

  static bool is_publish_rate_valid(double rate_hz)
  {
    if (!std::isfinite(rate_hz) || rate_hz <= 0.0) {
      return false;
    }
    const long double period_ns = 1'000'000'000.0L / static_cast<long double>(rate_hz);
    return std::isfinite(period_ns) &&
           period_ns <= static_cast<long double>(std::numeric_limits<int64_t>::max());
  }

private:
  static std::chrono::nanoseconds timer_period_from_rate(double rate_hz)
  {
    if (!is_publish_rate_valid(rate_hz)) {
      throw std::invalid_argument("publish_rate_hz must produce a finite, representable period");
    }
    const long double period_ns = 1'000'000'000.0L / static_cast<long double>(rate_hz);
    const auto whole_nanoseconds = static_cast<int64_t>(period_ns);
    return std::chrono::nanoseconds(std::max<int64_t>(1, whole_nanoseconds));
  }

  void apply_pending_publish_rate()
  {
    const double requested_rate = pending_publish_rate_hz_.exchange(0.0, std::memory_order_acq_rel);
    if (requested_rate <= 0.0 || requested_rate == publish_rate_hz_) {
      return;
    }

    const auto new_period = timer_period_from_rate(requested_rate);
    auto previous_timer = timer_;
    if (previous_timer) {
      previous_timer->cancel();
    }
    timer_ = this->create_wall_timer(
      new_period, std::bind(&AltitudeControlNode::control_timer_callback, this));
    publish_rate_hz_ = requested_rate;
    RCLCPP_INFO(this->get_logger(), "Control timer now running at %.2f Hz", publish_rate_hz_);
  }

  void local_position_callback(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg)
  {
    if (!msg) {
      return;
    }

    const bool require_heading_good = has_taken_off_ && heading_good_established_;
    if (!is_telemetry_valid(*msg, require_heading_good)) {
      auto now = std::chrono::steady_clock::now();
      if (now - last_invalid_log_time_ >= std::chrono::seconds(1)) {
        last_invalid_log_time_ = now;
        RCLCPP_WARN(this->get_logger(),
          "Rejecting invalid local position (require_heading_good=%d): "
          "xy_valid=%d, z_valid=%d, heading_good=%d, x=%.2f, y=%.2f, z=%.2f, heading=%.2f",
          require_heading_good, msg->xy_valid, msg->z_valid, msg->heading_good_for_control,
          msg->x, msg->y, msg->z, msg->heading);
      }
      return;
    }

    last_position_rx_time_ = std::chrono::steady_clock::now();
    current_x_ = msg->x;
    current_y_ = msg->y;
    current_z_ = msg->z;
    current_yaw_ = msg->heading;
    has_local_position_ = true;

    if (!position_locked_) {
      if (has_explicit_hold_reference()) {
        hold_x_ = hold_reference_x_m_;
        hold_y_ = hold_reference_y_m_;
        hold_yaw_ = hold_reference_yaw_rad_;
        position_locked_ = true;
        RCLCPP_INFO(this->get_logger(),
                    "Locked explicit hold reference (PX4 local NED): X=%.2f, Y=%.2f, Yaw=%.2f rad",
                    hold_x_, hold_y_, hold_yaw_);
      } else {
        hold_x_ = current_x_;
        hold_y_ = current_y_;
        hold_yaw_ = current_yaw_;
        position_locked_ = true;
        RCLCPP_INFO(this->get_logger(),
                    "Locked reference hold position: X=%.2f, Y=%.2f, Yaw=%.2f rad",
                    hold_x_, hold_y_, hold_yaw_);
      }
    }

    const double current_alt = -current_z_;
    if (current_alt > 0.5) {
      has_taken_off_ = true;
    }
    if (has_taken_off_ && msg->heading_good_for_control && !heading_good_established_) {
      heading_good_established_ = true;
      RCLCPP_INFO(this->get_logger(),
                  "In-flight heading alignment complete: heading_good_for_control=true "
                  "(alt=%.2f m, yaw=%.2f rad)",
                  current_alt, current_yaw_);
    }
  }

  void control_timer_callback()
  {
    apply_pending_publish_rate();

    // Readiness check 1: reference position must be locked from valid telemetry
    if (!position_locked_) {
      auto now = std::chrono::steady_clock::now();
      if (now - last_waiting_log_time_ >= std::chrono::seconds(1)) {
        last_waiting_log_time_ = now;
        RCLCPP_INFO(this->get_logger(),
                    "Waiting for valid local position telemetry to lock reference...");
      }
      return;
    }

    // Readiness check 2: before takeoff / control starts, telemetry must be fresh
    if (!has_taken_off_ && !is_telemetry_fresh()) {
      offboard_warmup_started_.reset();
      last_startup_command_time_.reset();
      auto now = std::chrono::steady_clock::now();
      if (now - last_waiting_log_time_ >= std::chrono::seconds(1)) {
        last_waiting_log_time_ = now;
        RCLCPP_WARN(this->get_logger(),
                    "Telemetry is stale (>%ld ms) before takeoff. Refusing to arm/control.",
                    TELEMETRY_FRESHNESS_TIMEOUT.count());
      }
      return;
    }

    const auto control_cycle_time = std::chrono::steady_clock::now();
    if (!has_taken_off_ && !offboard_warmup_started_) {
      offboard_warmup_started_ = control_cycle_time;
    }

    update_follow_command(control_cycle_time);

    // 1. OffboardControlMode and TrajectorySetpoint must be published continuously
    publish_offboard_control_mode();
    publish_trajectory_setpoint();

    // 2. Offboard transition & Arming sequence. Keep the previous intended
    //    one-second warmup independent of the configured timer frequency.
    double current_alt = -current_z_;  // In NED: -z is altitude in meters
    if (current_alt > 0.5) {
      has_taken_off_ = true;
    }
    const auto now = std::chrono::steady_clock::now();
    if (!has_taken_off_ && offboard_warmup_started_ && current_alt < 0.3 &&
      now - *offboard_warmup_started_ >= OFFBOARD_WARMUP_DURATION &&
      (!last_startup_command_time_ ||
      now - *last_startup_command_time_ >= STARTUP_COMMAND_INTERVAL))
    {
      RCLCPP_INFO(this->get_logger(), "Requesting Offboard mode and Arming...");
      set_offboard_mode();
      arm();
      last_startup_command_time_ = now;
    }

    // 3. Periodic telemetry status log every ~1 second
    if (now - last_status_log_time_ >= std::chrono::seconds(1)) {
      last_status_log_time_ = now;
      RCLCPP_INFO(this->get_logger(),
                  "Current Altitude: %5.2f m | Target: %5.2f m | Hold: (X=%.2f, Y=%.2f)",
                  current_alt, target_altitude_m_, hold_x_, hold_y_);
    }
  }

  void publish_offboard_control_mode()
  {
    px4_msgs::msg::OffboardControlMode msg{};
    msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
    msg.position = true;
    msg.velocity = false;
    msg.acceleration = false;
    msg.attitude = false;
    msg.body_rate = false;
    msg.thrust_and_torque = false;
    msg.direct_actuator = false;

    offboard_control_mode_pub_->publish(msg);
  }

  void publish_trajectory_setpoint()
  {
    px4_msgs::msg::TrajectorySetpoint msg{};
    msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;

    // NED frame:
    // x = north, y = east, z = down (negative altitude)
    msg.position[0] = static_cast<float>(cmd_x());
    msg.position[1] = static_cast<float>(cmd_y());
    msg.position[2] = static_cast<float>(-target_altitude_m_);

    // Maintain initial heading
    msg.yaw = static_cast<float>(hold_yaw_);

    trajectory_setpoint_pub_->publish(msg);

    if (applied_xy_pub_) {
      geometry_msgs::msg::PointStamped applied;
      applied.header.stamp = this->get_clock()->now();
      applied.header.frame_id = "px4_local_ned";
      applied.point.x = cmd_x();
      applied.point.y = cmd_y();
      applied.point.z = -target_altitude_m_;
      applied_xy_pub_->publish(applied);
    }
  }

  void follow_warn(const char * text)
  {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "%s", text);
  }

  void set_offboard_mode()
  {
    // PX4 MAVLink DO_SET_MODE: param1 = 1 (custom mode), param2 = 6 (OFFBOARD)
    publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 6.0f);
  }

  void arm()
  {
    publish_vehicle_command(
      px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM,
      static_cast<float>(px4_msgs::msg::VehicleCommand::ARMING_ACTION_ARM));
  }

  void publish_vehicle_command(uint32_t command, float param1 = 0.0f, float param2 = 0.0f)
  {
    px4_msgs::msg::VehicleCommand msg{};
    msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
    msg.param1 = param1;
    msg.param2 = param2;
    msg.command = command;
    msg.target_system = 1;
    msg.target_component = 1;
    msg.source_system = 1;
    msg.source_component = 1;
    msg.from_external = true;

    vehicle_command_pub_->publish(msg);
  }

  // Node parameters
  double target_altitude_m_{2.0};
  double publish_rate_hz_{10.0};
  std::atomic<double> pending_publish_rate_hz_{0.0};
  double hold_reference_x_m_{std::numeric_limits<double>::quiet_NaN()};
  double hold_reference_y_m_{std::numeric_limits<double>::quiet_NaN()};
  double hold_reference_yaw_rad_{std::numeric_limits<double>::quiet_NaN()};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;

  // Optional follow input (B7), default off.
  bool follow_enabled_{false};
  double follow_timeout_s_{0.5};
  double follow_max_speed_mps_{0.5};
  double follow_geofence_m_{8.0};
  bool have_follow_setpoint_{false};
  bool follow_cmd_initialized_{false};
  double follow_goal_x_{0.0};
  double follow_goal_y_{0.0};
  double cmd_x_{0.0};
  double cmd_y_{0.0};
  int64_t last_follow_stamp_ns_{0};
  std::chrono::steady_clock::time_point last_follow_rx_time_{};
  std::optional<std::chrono::steady_clock::time_point> last_follow_tick_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr follow_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr applied_xy_pub_;

  // Reference hold positions
  bool position_locked_{false};
  bool has_local_position_{false};
  bool has_taken_off_{false};
  bool heading_good_established_{false};

  double hold_x_{0.0};
  double hold_y_{0.0};
  double hold_yaw_{0.0};

  // Current measurements
  double current_x_{0.0};
  double current_y_{0.0};
  double current_z_{0.0};
  double current_yaw_{0.0};

  static constexpr std::chrono::seconds OFFBOARD_WARMUP_DURATION{1};
  static constexpr std::chrono::seconds STARTUP_COMMAND_INTERVAL{1};
  std::optional<std::chrono::steady_clock::time_point> offboard_warmup_started_;
  std::optional<std::chrono::steady_clock::time_point> last_startup_command_time_;
  static constexpr std::chrono::milliseconds TELEMETRY_FRESHNESS_TIMEOUT{1000};
  std::chrono::steady_clock::time_point last_position_rx_time_{};
  std::chrono::steady_clock::time_point last_waiting_log_time_{};
  std::chrono::steady_clock::time_point last_invalid_log_time_{};
  std::chrono::steady_clock::time_point last_status_log_time_{};

  // ROS 2 Interfaces
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_control_mode_pub_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr trajectory_setpoint_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicle_command_pub_;

  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_pos_sub_v1_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_pos_sub_;

  rclcpp::TimerBase::SharedPtr timer_;
};

#ifndef ALTITUDE_CONTROL_TESTING
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<AltitudeControlNode>();
    rclcpp::spin(node);
  } catch (const std::invalid_argument & e) {
    RCLCPP_ERROR(rclcpp::get_logger("altitude_control"), "Initialization error: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
#endif
