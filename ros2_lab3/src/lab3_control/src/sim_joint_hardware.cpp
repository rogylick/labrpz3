#include "lab3_control/sim_joint_hardware.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace lab3_control
{

namespace
{
double parseDoubleParam(
  const hardware_interface::HardwareInfo & info,
  const std::string & name,
  double default_val)
{
  auto it = info.hardware_parameters.find(name);
  if (it != info.hardware_parameters.end()) {
    return std::stod(it->second);
  }
  return default_val;
}
}  // namespace

SimJointHardware::CallbackReturn SimJointHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  if (info_.joints.size() != 1) {
    RCLCPP_FATAL(
      rclcpp::get_logger("SimJointHardware"),
      "Expected 1 joint, got %zu", info_.joints.size());
    return CallbackReturn::ERROR;
  }

  const auto & joint = info_.joints[0];
  if (joint.command_interfaces.size() != 1 ||
    joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
  {
    RCLCPP_FATAL(
      rclcpp::get_logger("SimJointHardware"),
      "Joint '%s' must expose exactly one velocity command interface",
      joint.name.c_str());
    return CallbackReturn::ERROR;
  }

  if (joint.state_interfaces.size() != 2) {
    RCLCPP_FATAL(
      rclcpp::get_logger("SimJointHardware"),
      "Joint '%s' must expose position and velocity state interfaces",
      joint.name.c_str());
    return CallbackReturn::ERROR;
  }

  a_max_ = parseDoubleParam(info_, "a_max", 0.5);
  actuation_delay_ = parseDoubleParam(info_, "actuation_delay", 0.1);
  feedback_delay_ = parseDoubleParam(info_, "feedback_delay", 0.05);

  RCLCPP_INFO(
    rclcpp::get_logger("SimJointHardware"),
    "Initialized SimJointHardware for '%s' (a_max=%.3f, act_delay=%.3fs, fb_delay=%.3fs)",
    joint.name.c_str(), a_max_, actuation_delay_, feedback_delay_);

  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> SimJointHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  const auto & joint_name = info_.joints[0].name;
  state_interfaces.emplace_back(
    hardware_interface::StateInterface(joint_name, hardware_interface::HW_IF_POSITION, &hw_pos_));
  state_interfaces.emplace_back(
    hardware_interface::StateInterface(joint_name, hardware_interface::HW_IF_VELOCITY, &hw_vel_));
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> SimJointHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  const auto & joint_name = info_.joints[0].name;
  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      joint_name, hardware_interface::HW_IF_VELOCITY, &hw_cmd_vel_));
  return command_interfaces;
}

SimJointHardware::CallbackReturn SimJointHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  hw_cmd_vel_ = 0.0;
  const size_t act_steps = static_cast<size_t>(std::llround(actuation_delay_ / sim_dt_));
  const size_t fb_steps = static_cast<size_t>(std::llround(feedback_delay_ / sim_dt_));

  cmd_delay_queue_.assign(act_steps, 0.0);
  fb_delay_queue_.assign(fb_steps, {true_pos_, true_vel_});
  hw_pos_ = true_pos_;
  hw_vel_ = true_vel_;

  RCLCPP_INFO(rclcpp::get_logger("SimJointHardware"), "SimJointHardware activated");
  return CallbackReturn::SUCCESS;
}

SimJointHardware::CallbackReturn SimJointHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  hw_cmd_vel_ = 0.0;
  RCLCPP_INFO(rclcpp::get_logger("SimJointHardware"), "SimJointHardware deactivated");
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type SimJointHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  const double dt_total = std::max(period.seconds(), sim_dt_);
  const int substeps = std::max(1, static_cast<int>(std::llround(dt_total / sim_dt_)));
  const double dt = dt_total / static_cast<double>(substeps);

  for (int i = 0; i < substeps; ++i) {
    double v_applied = hw_cmd_vel_;
    if (!cmd_delay_queue_.empty()) {
      cmd_delay_queue_.push_back(hw_cmd_vel_);
      v_applied = cmd_delay_queue_.front();
      cmd_delay_queue_.pop_front();
    }

    const double max_dv = a_max_ * dt;
    const double dv = std::clamp(v_applied - true_vel_, -max_dv, max_dv);
    true_vel_ += dv;
    true_pos_ += true_vel_ * dt;

    if (!fb_delay_queue_.empty()) {
      fb_delay_queue_.push_back({true_pos_, true_vel_});
      const auto & delayed = fb_delay_queue_.front();
      hw_pos_ = delayed.first;
      hw_vel_ = delayed.second;
      fb_delay_queue_.pop_front();
    } else {
      hw_pos_ = true_pos_;
      hw_vel_ = true_vel_;
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type SimJointHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // hw_cmd_vel_ is consumed by the simulated actuator in read()
  return hardware_interface::return_type::OK;
}

}  // namespace lab3_control

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  lab3_control::SimJointHardware,
  hardware_interface::SystemInterface)
