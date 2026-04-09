// Copyright 2025 ros2_control development team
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

#include "swerve_drive_controller/swerve_drive_controller.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <queue>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/logging.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace
{

constexpr auto DEFAULT_COMMAND_TOPIC = "~/cmd_vel";
constexpr auto DEFAULT_COMMAND_UNSTAMPED_TOPIC = "~/cmd_vel_unstamped";
constexpr auto DEFAULT_ODOMETRY_TOPIC = "~/odom";
constexpr auto DEFAULT_TRANSFORM_TOPIC = "/tf";

}  // namespace

namespace swerve_drive_controller
{

using namespace std::chrono_literals;
using controller_interface::interface_configuration_type;
using controller_interface::InterfaceConfiguration;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;
using lifecycle_msgs::msg::State;

Wheel::Wheel(
  std::reference_wrapper<hardware_interface::LoanedCommandInterface> velocity,
  std::reference_wrapper<const hardware_interface::LoanedStateInterface> feedback, std::string name)
: velocity_(velocity), feedback_(feedback), name_(std::move(name))
{
}

void Wheel::set_velocity(double velocity) { velocity_.get().set_value(velocity); }

double Wheel::get_feedback() { return Wheel::feedback_.get().get_optional().value(); }

Axle::Axle(
  std::reference_wrapper<hardware_interface::LoanedCommandInterface> position,
  std::reference_wrapper<const hardware_interface::LoanedStateInterface> feedback, std::string name)
: position_(position), feedback_(feedback), name_(std::move(name))
{
}

void Axle::set_position(double position) { position_.get().set_value(position); }

double Axle::get_feedback() { return Axle::feedback_.get().get_optional().value(); }

SwerveController::SwerveController()

: controller_interface::ChainableControllerInterface()
{
}

CallbackReturn SwerveController::on_init()
{
  auto node = get_node();
  if (!node)
  {
    RCLCPP_ERROR(node->get_logger(), "Node is null in on_init");
    return controller_interface::CallbackReturn::ERROR;
  }
  try
  {
    // Create the parameter listener and get the parameters
    param_listener_ = std::make_shared<ParamListener>(get_node());
    params_ = param_listener_->get_params();

    swerveDriveKinematics_.calculate_wheel_position(
      params_.wheelbase, params_.trackwidth, params_.offset[0], params_.offset[1]);
  }
  catch (const std::exception & e)
  {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration SwerveController::command_interface_configuration() const
{
  std::vector<std::string> conf_names;
  conf_names.push_back(params_.front_left_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.front_right_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.rear_left_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.rear_right_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.front_left_axle_joint + "/" + HW_IF_POSITION);
  conf_names.push_back(params_.front_right_axle_joint + "/" + HW_IF_POSITION);
  conf_names.push_back(params_.rear_left_axle_joint + "/" + HW_IF_POSITION);
  conf_names.push_back(params_.rear_right_axle_joint + "/" + HW_IF_POSITION);
  return {interface_configuration_type::INDIVIDUAL, conf_names};
}

InterfaceConfiguration SwerveController::state_interface_configuration() const
{
  std::vector<std::string> conf_names;
  conf_names.push_back(params_.front_left_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.front_right_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.rear_left_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.rear_right_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.front_left_axle_joint + "/" + HW_IF_POSITION);
  conf_names.push_back(params_.front_right_axle_joint + "/" + HW_IF_POSITION);
  conf_names.push_back(params_.rear_left_axle_joint + "/" + HW_IF_POSITION);
  conf_names.push_back(params_.rear_right_axle_joint + "/" + HW_IF_POSITION);
  return {interface_configuration_type::INDIVIDUAL, conf_names};
}

CallbackReturn SwerveController::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
{
  auto logger = get_node()->get_logger();
  try
  {
    if (params_.front_left_wheel_joint.empty())
    {
      RCLCPP_ERROR(logger, "front_left_wheel_joint_name is not set");
      return CallbackReturn::ERROR;
    }
    if (params_.front_right_wheel_joint.empty())
    {
      RCLCPP_ERROR(logger, "front_right_wheel_joint_name is not set");
      return CallbackReturn::ERROR;
    }
    if (params_.rear_left_wheel_joint.empty())
    {
      RCLCPP_ERROR(logger, "rear_left_wheel_joint_name is not set");
      return CallbackReturn::ERROR;
    }
    if (params_.rear_right_wheel_joint.empty())
    {
      RCLCPP_ERROR(logger, "rear_right_wheel_joint_name is not set");
      return CallbackReturn::ERROR;
    }
    if (params_.front_left_axle_joint.empty())
    {
      RCLCPP_ERROR(logger, "front_left_axle_joint_name is not set");
      return CallbackReturn::ERROR;
    }
    if (params_.front_right_axle_joint.empty())
    {
      RCLCPP_ERROR(logger, "front_right_axle_joint_name is not set");
      return CallbackReturn::ERROR;
    }
    if (params_.rear_left_axle_joint.empty())
    {
      RCLCPP_ERROR(logger, "rear_left_axle_joint_name_ is not set");
      return CallbackReturn::ERROR;
    }
    if (params_.rear_right_axle_joint.empty())
    {
      RCLCPP_ERROR(logger, "rear_right_axle_joint_name_ is not set");
      return CallbackReturn::ERROR;
    }
    wheel_joint_names[0] = params_.front_left_wheel_joint;
    wheel_joint_names[1] = params_.front_right_wheel_joint;
    wheel_joint_names[2] = params_.rear_left_wheel_joint;
    wheel_joint_names[3] = params_.rear_right_wheel_joint;
    axle_joint_names[0] = params_.front_left_axle_joint;
    axle_joint_names[1] = params_.front_right_axle_joint;
    axle_joint_names[2] = params_.rear_left_axle_joint;
    axle_joint_names[3] = params_.rear_right_axle_joint;
    cmd_vel_timeout_ =
      std::chrono::milliseconds(static_cast<int>(params_.cmd_vel_timeout * 1000.0));
    if (!reset())
    {
      return CallbackReturn::ERROR;
    }

    // Allocate reference interfaces for chainable controller (linear.x, linear.y, angular.z)
    const int nr_ref_itfs = 3;
    reference_interfaces_.resize(nr_ref_itfs, std::numeric_limits<double>::quiet_NaN());

    TwistStamped empty_twist;
    empty_twist.header.stamp = get_node()->now();
    empty_twist.twist.linear.x = 0.0;
    empty_twist.twist.linear.y = 0.0;
    empty_twist.twist.angular.z = 0.0;
    command_msg_ = empty_twist;
    received_velocity_msg_.set(empty_twist);

    velocity_command_subscriber_ = get_node()->create_subscription<TwistStamped>(
      DEFAULT_COMMAND_TOPIC, rclcpp::SystemDefaultsQoS(),
      [this, logger](const std::shared_ptr<TwistStamped> msg) -> void
      {
        if (!subscriber_is_active_)
        {
          RCLCPP_WARN(logger, "Can't accept new commands. subscriber is inactive");
          return;
        }
        if ((msg->header.stamp.sec == 0) && (msg->header.stamp.nanosec == 0))
        {
          RCLCPP_WARN_ONCE(
            logger,
            "Received TwistStamped with zero timestamp, setting it to current "
            "time, this message will only be shown once");
          msg->header.stamp = get_node()->get_clock()->now();
        }
        received_velocity_msg_.try_set(*msg);
      });

    odometry_publisher_ = get_node()->create_publisher<nav_msgs::msg::Odometry>(
      DEFAULT_ODOMETRY_TOPIC, rclcpp::SystemDefaultsQoS());

    realtime_odometry_publisher_ =
      std::make_shared<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>>(
        odometry_publisher_);

    std::string tf_prefix = "";
    tf_prefix = std::string(get_node()->get_namespace());
    if (tf_prefix == "/")
    {
      tf_prefix = "";
    }
    else
    {
      tf_prefix = tf_prefix + "/";
    }

    const auto odom_frame_id = tf_prefix + params_.odom;
    const auto base_frame_id = tf_prefix + params_.base_footprint;
    // odometry_message_ = realtime_odometry_publisher_->msg_;
    odometry_message_.header.frame_id = odom_frame_id;
    odometry_message_.child_frame_id = base_frame_id;

    odometry_message_.twist =
      geometry_msgs::msg::TwistWithCovariance(rosidl_runtime_cpp::MessageInitialization::ALL);

    constexpr std::size_t NUM_DIMENSIONS = 6;
    for (std::size_t index = 0; index < 6; ++index)
    {
      const std::size_t diagonal_index = NUM_DIMENSIONS * index + index;
      odometry_message_.pose.covariance[diagonal_index] = params_.pose_covariance_diagonal[index];
      odometry_message_.twist.covariance[diagonal_index] = params_.twist_covariance_diagonal[index];
    }
    odometry_transform_publisher_ = get_node()->create_publisher<tf2_msgs::msg::TFMessage>(
      DEFAULT_TRANSFORM_TOPIC, rclcpp::SystemDefaultsQoS());

    realtime_odometry_transform_publisher_ =
      std::make_shared<realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>>(
        odometry_transform_publisher_);

    odometry_transform_message_.transforms.resize(1);
    odometry_transform_message_.transforms.front().header.frame_id = odom_frame_id;
    odometry_transform_message_.transforms.front().child_frame_id = base_frame_id;

    previous_update_timestamp_ = get_node()->get_clock()->now();
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(logger, "EXCEPTION DURING on_configure: %s", e.what());
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn SwerveController::on_activate(const rclcpp_lifecycle::State &)
{
  auto logger = get_node()->get_logger();

  wheel_handles_.resize(4);
  for (std::size_t i = 0; i < 4; i++)
  {
    wheel_handles_[i] = get_wheel(command_interfaces_, state_interfaces_, wheel_joint_names[i]);
  }

  axle_handles_.resize(4);
  for (std::size_t i = 0; i < 4; i++)
  {
    axle_handles_[i] = get_axle(command_interfaces_, state_interfaces_, axle_joint_names[i]);
  }

  for (std::size_t i = 0; i < wheel_handles_.size(); ++i)
  {
    if (!wheel_handles_[i])
    {
      RCLCPP_ERROR(logger, "ERROR IN FETCHING wheel handle for: %s", wheel_joint_names[i].c_str());
      return CallbackReturn::ERROR;
    }
    wheel_handles_[i]->set_velocity(0.0);
  }

  for (std::size_t i = 0; i < axle_handles_.size(); ++i)
  {
    if (!axle_handles_[i])
    {
      RCLCPP_ERROR(logger, "ERROR IN FETCHING axle handle for: %s", axle_joint_names[i].c_str());
      return CallbackReturn::ERROR;
    }
    // Hold the current (normalized) position — do NOT jump to 0.0.
    // A blind set_position(0.0) can cause a large unwanted rotation if the
    // motor is not already at 0, and it conflicts with the first update cycle
    // which tries to restore the feedback angle (two competing targets → instability).
    double current = angles::normalize_angle(axle_handles_[i]->get_feedback());
    axle_handles_[i]->set_position(current);
    previous_steering_angles_[i] = current;
    RCLCPP_INFO(
      logger, "Axle [%s] activated at %.4f rad (%.1f deg)",
      axle_joint_names[i].c_str(), current, current * 180.0 / M_PI);
  }

  is_halted_ = false;
  subscriber_is_active_ = true;

  // Initialize steering profiles to current positions
  for (std::size_t i = 0; i < 4; ++i)
  {
    double current_angle = previous_steering_angles_[i];
    steering_profiles_[i] = SteeringProfile{};
    steering_profiles_[i].target = current_angle;
    steering_profiles_[i].start = current_angle;
    steering_profiles_[i].active = false;
    previous_steering_targets_[i] = current_angle;
  }

  RCLCPP_INFO(logger, "Subscriber and publisher are now active.");
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type SwerveController::update_reference_from_subscribers(
  const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
{
  auto logger = get_node()->get_logger();

  auto current_ref_op = received_velocity_msg_.try_get();
  if (current_ref_op.has_value())
  {
    command_msg_ = current_ref_op.value();
  }

  const auto age_of_last_command = time - command_msg_.header.stamp;
  // Brake if cmd_vel has timeout, override the stored command
  if (age_of_last_command > cmd_vel_timeout_)
  {
    reference_interfaces_[0] = 0.0;
    reference_interfaces_[1] = 0.0;
    reference_interfaces_[2] = 0.0;
  }
  else if (
    std::isfinite(command_msg_.twist.linear.x) && std::isfinite(command_msg_.twist.linear.y) &&
    std::isfinite(command_msg_.twist.angular.z))
  {
    reference_interfaces_[0] = command_msg_.twist.linear.x;
    reference_interfaces_[1] = command_msg_.twist.linear.y;
    reference_interfaces_[2] = command_msg_.twist.angular.z;
  }
  else
  {
    RCLCPP_WARN_SKIPFIRST_THROTTLE(
      logger, *get_node()->get_clock(),
      static_cast<rcutils_duration_value_t>(cmd_vel_timeout_.count()),
      "Command message contains NaNs. Not updating reference interfaces.");
  }

  return controller_interface::return_type::OK;
}

controller_interface::return_type SwerveController::update_and_write_commands(
  const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
{
  auto logger = get_node()->get_logger();

  // If handles are empty (controller deactivated), return early
  if (wheel_handles_.empty() || axle_handles_.empty())
  {
    return controller_interface::return_type::OK;
  }

  double linear_x_cmd = reference_interfaces_[0];
  double linear_y_cmd = reference_interfaces_[1];
  double angular_cmd = reference_interfaces_[2];

  if (!std::isfinite(linear_x_cmd) || !std::isfinite(linear_y_cmd) || !std::isfinite(angular_cmd))
  {
    // NaNs occur on initialization when the reference interfaces are not yet set
    return controller_interface::return_type::OK;
  }

  auto wheel_command = swerveDriveKinematics_.compute_wheel_commands(
    linear_x_cmd, linear_y_cmd, angular_cmd, params_.wheel_radius);

  std::array<double, 4> current_steering_angles{};
  for (std::size_t i = 0; i < 4; ++i)
  {
    if (axle_handles_[i].has_value())
    {
      // Normalize to [-π, π] so that multi-turn motor positions
      // (e.g. 5.0 rad ≈ −1.28 rad) are handled correctly.
      current_steering_angles[i] = angles::normalize_angle(axle_handles_[i]->get_feedback());
    }
    else
    {
      current_steering_angles[i] = previous_steering_angles_[i];
    }
  }

  auto original_command = wheel_command;
  wheel_command =
    swerveDriveKinematics_.optimize_wheel_commands(wheel_command, current_steering_angles);

  // Enforce steering limits.
  // If the (possibly optimized) angle is outside the configured steering range,
  // try in order:
  //   1) Revert to the pre-optimization angle (handles bad flips, e.g. -45° → 135°)
  //   2) Flip the angle by π and reverse velocity (handles raw angles just
  //      outside limits, e.g. -95.7° → 84.3°), picking the option closer to
  //      the current steering position
  //   3) Clamp to the nearest limit (last resort)
  for (std::size_t i = 0; i < 4; ++i)
  {
    double min_angle =
      (i < 2) ? params_.front_steering_min_angle : params_.rear_steering_min_angle;
    double max_angle =
      (i < 2) ? params_.front_steering_max_angle : params_.rear_steering_max_angle;

    auto in_range = [min_angle, max_angle](double a)
    { return a >= min_angle && a <= max_angle; };

    if (!in_range(wheel_command[i].steering_angle))
    {
      // Try 1: revert to original (un-optimized) command
      if (in_range(original_command[i].steering_angle))
      {
        wheel_command[i] = original_command[i];
      }
      else
      {
        // Try 2: flip (angle + π, reverse velocity).
        //   The flip is physically equivalent (same wheel motion), so it is
        //   always preferred over clamping which loses accuracy.
        //   e.g. -95.7° → 84.3° with reversed velocity
        double flipped =
          angles::normalize_angle(wheel_command[i].steering_angle + M_PI);

        if (in_range(flipped))
        {
          wheel_command[i].steering_angle = flipped;
          wheel_command[i].drive_velocity = -wheel_command[i].drive_velocity;
          wheel_command[i].drive_angular_velocity =
            -wheel_command[i].drive_angular_velocity;
        }
        else
        {
          // Try 3: neither original nor flip is in range — just clamp
          wheel_command[i].steering_angle =
            std::clamp(wheel_command[i].steering_angle, min_angle, max_angle);
        }
      }
    }
  }

  std::vector<std::tuple<WheelCommand &, double, std::string>> wheel_data = {
    {wheel_command[0], params_.front_left_velocity_threshold / params_.wheel_radius,
     "front_left_wheel"},
    {wheel_command[1], params_.front_right_velocity_threshold / params_.wheel_radius,
     "front_right_wheel"},
    {wheel_command[2], params_.rear_left_velocity_threshold / params_.wheel_radius,
     "rear_left_wheel"},
    {wheel_command[3], params_.rear_right_velocity_threshold / params_.wheel_radius,
     "rear_right_wheel"}};

  for (const auto & [wheel_command_, threshold, label] : wheel_data)
  {
    if (wheel_command_.drive_velocity > threshold)
    {
      wheel_command_.drive_velocity = threshold;
    }
  }

  // Suppress wheel velocity until the steering is within tolerance of the
  // target angle.  This prevents wheels from spinning while the steering
  // is still transitioning to the commanded direction.
  const double steering_tolerance = params_.steering_angle_tolerance;
  for (std::size_t i = 0; i < 4; i++)
  {
    double steering_error = std::abs(
      angles::shortest_angular_distance(
        current_steering_angles[i], wheel_command[i].steering_angle));

    double velocity_scale = 1.0;
    if (steering_tolerance > 0.0)
    {
      if (steering_error > steering_tolerance)
      {
        // Steering has not reached the target yet — no wheel motion
        velocity_scale = 0.0;
      }
      else
      {
        // Linear ramp: 0 at tolerance edge → 1 at zero error
        velocity_scale = 1.0 - (steering_error / steering_tolerance);
      }
    }

    // Apply velocity scaling
    wheel_command[i].drive_velocity *= velocity_scale;
    wheel_command[i].drive_angular_velocity *= velocity_scale;
  }

  // Reload params in case steering profile params changed at runtime
  if (param_listener_->is_old(params_))
  {
    params_ = param_listener_->get_params();
  }
  const double steer_max_vel = params_.steering_profile_max_velocity;
  const double steer_max_acc = params_.steering_profile_max_acceleration;
  const bool profiling_enabled = (steer_max_vel > 0.0 && steer_max_acc > 0.0);

  // Compute dt for profile advancement
  const auto update_dt = time - previous_update_timestamp_;
  previous_update_timestamp_ = time;
  const double dt = update_dt.seconds();

  for (std::size_t i = 0; i < 4; i++)
  {
    if (!axle_handles_[i].has_value() || !wheel_handles_[i].has_value())
    {
      throw std::runtime_error(
        "Axle or Wheel handle is nullptr for: " + axle_joint_names[i] + " / " +
        wheel_joint_names[i]);
    }

    const bool is_stop = (std::fabs(linear_x_cmd) < EPS) && (std::fabs(linear_y_cmd) < EPS) &&
                         (std::fabs(angular_cmd) < EPS);

    double desired_angle;
    if (is_stop)
    {
      desired_angle = previous_steering_angles_[i];
    }
    else
    {
      desired_angle = wheel_command[i].steering_angle;
      previous_steering_angles_[i] = wheel_command[i].steering_angle;
    }

    // Clamp steering angles to configured limits
    if (i < 2)  // front_left (0) and front_right (1)
    {
      desired_angle = std::clamp(
        desired_angle, params_.front_steering_min_angle, params_.front_steering_max_angle);
    }
    else  // rear_left (2) and rear_right (3)
    {
      desired_angle = std::clamp(
        desired_angle, params_.rear_steering_min_angle, params_.rear_steering_max_angle);
    }
    previous_steering_angles_[i] = desired_angle;

    // Apply trapezoidal profile to smooth the steering transition
    if (profiling_enabled)
    {
      // Replan if the target changed
      constexpr double TARGET_CHANGE_THRESHOLD = 1e-4;  // ~0.006 deg
      if (std::abs(desired_angle - previous_steering_targets_[i]) > TARGET_CHANGE_THRESHOLD)
      {
        double current_pos = angles::normalize_angle(axle_handles_[i]->get_feedback());
        steering_profiles_[i].replan(current_pos, desired_angle, steer_max_vel, steer_max_acc);
        previous_steering_targets_[i] = desired_angle;
      }

      double profiled_angle = steering_profiles_[i].advance(dt);
      if (i < 2)  // clamp front wheels
      {
        profiled_angle = std::clamp(
          profiled_angle, params_.front_steering_min_angle, params_.front_steering_max_angle);
      }
      else  // clamp rear wheels
      {
        profiled_angle = std::clamp(
          profiled_angle, params_.rear_steering_min_angle, params_.rear_steering_max_angle);
      }
      axle_handles_[i]->set_position(profiled_angle);
    }
    else
    {
      axle_handles_[i]->set_position(desired_angle);
    }

    wheel_handles_[i]->set_velocity(wheel_command[i].drive_angular_velocity);
  }

  std::array<double, 4> velocity_array{};
  std::array<double, 4> steering_angle_array{};

  for (std::size_t i = 0; i < 4; ++i)
  {
    if (params_.open_loop)
    {
      velocity_array[i] = wheel_command[i].drive_velocity;
      steering_angle_array[i] = wheel_command[i].steering_angle;
    }
    else
    {
      velocity_array[i] = wheel_handles_[i]->get_feedback() * params_.wheel_radius;
      steering_angle_array[i] = axle_handles_[i]->get_feedback();
    }
  }
  odometry_ = swerveDriveKinematics_.update_odometry(
    velocity_array, steering_angle_array, update_dt.seconds());

  tf2::Quaternion orientation;
  orientation.setRPY(0.0, 0.0, odometry_.theta);

  if (realtime_odometry_publisher_)
  {
    odometry_message_.header.stamp = time;
    odometry_message_.pose.pose.position.x = odometry_.x;
    odometry_message_.pose.pose.position.y = odometry_.y;
    odometry_message_.pose.pose.orientation.x = orientation.x();
    odometry_message_.pose.pose.orientation.y = orientation.y();
    odometry_message_.pose.pose.orientation.z = orientation.z();
    odometry_message_.pose.pose.orientation.w = orientation.w();
    odometry_message_.twist.twist.linear.x = odometry_.vx;
    odometry_message_.twist.twist.linear.y = odometry_.vy;
    odometry_message_.twist.twist.angular.z = odometry_.wz;
    realtime_odometry_publisher_->try_publish(odometry_message_);
  }

  if (params_.enable_odom_tf && realtime_odometry_transform_publisher_)
  {
    auto & transform = odometry_transform_message_.transforms.front();
    transform.header.stamp = time;
    transform.transform.translation.x = odometry_.x;
    transform.transform.translation.y = odometry_.y;
    transform.transform.translation.z = 0.0;
    transform.transform.rotation.x = orientation.x();
    transform.transform.rotation.y = orientation.y();
    transform.transform.rotation.z = orientation.z();
    transform.transform.rotation.w = orientation.w();
    realtime_odometry_transform_publisher_->try_publish(odometry_transform_message_);
  }
  previous_publish_timestamp_ = time;
  return controller_interface::return_type::OK;
}

CallbackReturn SwerveController::on_deactivate(const rclcpp_lifecycle::State &)
{
  subscriber_is_active_ = false;
  halt();
  wheel_handles_.clear();
  axle_handles_.clear();
  return CallbackReturn::SUCCESS;
}

CallbackReturn SwerveController::on_cleanup(const rclcpp_lifecycle::State &)
{
  if (!reset())
  {
    return CallbackReturn::ERROR;
  }

  TwistStamped empty_twist;
  received_velocity_msg_.set(empty_twist);
  return CallbackReturn::SUCCESS;
}

CallbackReturn SwerveController::on_error(const rclcpp_lifecycle::State &)
{
  if (!reset())
  {
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

bool SwerveController::reset()
{
  subscriber_is_active_ = false;
  velocity_command_subscriber_.reset();

  TwistStamped zero_twist;
  zero_twist.header.stamp = get_node()->get_clock()->now();
  zero_twist.twist.linear.x = 0.0;
  zero_twist.twist.linear.y = 0.0;
  zero_twist.twist.angular.z = 0.0;
  command_msg_ = zero_twist;
  received_velocity_msg_.set(zero_twist);
  is_halted_ = false;
  return true;
}

CallbackReturn SwerveController::on_shutdown(const rclcpp_lifecycle::State &)
{
  return CallbackReturn::SUCCESS;
}

void SwerveController::halt()
{
  for (std::size_t i = 0; i < wheel_handles_.size(); ++i)
  {
    wheel_handles_[i]->set_velocity(0.0);
  }
  // Hold current steering positions — do NOT jump to 0.0
  // A blind set_position(0.0) causes unwanted rotation on deactivation.
}

bool SwerveController::on_set_chained_mode(bool /*chained_mode*/) { return true; }

std::vector<hardware_interface::CommandInterface> SwerveController::on_export_reference_interfaces()
{
  reference_interfaces_.resize(3, std::numeric_limits<double>::quiet_NaN());

  std::vector<hardware_interface::CommandInterface> reference_interfaces;
  reference_interfaces.reserve(reference_interfaces_.size());

  std::vector<std::string> reference_interface_names = {"/linear/x", "/linear/y", "/angular/z"};

  for (size_t i = 0; i < reference_interfaces_.size(); ++i)
  {
    reference_interfaces.push_back(
      hardware_interface::CommandInterface(
        get_node()->get_name() + reference_interface_names[i], hardware_interface::HW_IF_VELOCITY,
        &reference_interfaces_[i]));
  }

  return reference_interfaces;
}

}  // namespace swerve_drive_controller

#include "class_loader/register_macro.hpp"

CLASS_LOADER_REGISTER_CLASS(
  swerve_drive_controller::SwerveController, controller_interface::ChainableControllerInterface)
