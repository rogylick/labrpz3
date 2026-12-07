#include "lab3_control/p_position_controller.hpp"

#include <memory>

namespace lab3_control
{

controller_interface::InterfaceConfiguration
PPositionController::command_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::INDIVIDUAL, {"joint1/velocity"}};
}

controller_interface::InterfaceConfiguration
PPositionController::state_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
    {"joint1/position", "joint1/velocity"}};
}

controller_interface::CallbackReturn PPositionController::on_init()
{
  auto_declare<double>("kp", 5.0);
  auto_declare<double>("target", 0.05);
  auto_declare<double>("loop_delay", 0.15);
  auto_declare<bool>("compensate", false);
  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn PPositionController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  kp_ = get_node()->get_parameter("kp").as_double();
  target_.store(get_node()->get_parameter("target").as_double());
  loop_delay_ = get_node()->get_parameter("loop_delay").as_double();
  compensate_ = get_node()->get_parameter("compensate").as_bool();

  target_sub_ = get_node()->create_subscription<std_msgs::msg::Float64>(
    "~/target", 10, [this](const std_msgs::msg::Float64::SharedPtr msg) {
      target_.store(msg->data);
      RCLCPP_INFO(
        get_node()->get_logger(),
        "Updated target position to %.4f rad", msg->data);
    });

  auto pub = get_node()->create_publisher<std_msgs::msg::Float64MultiArray>("~/state", 10);
  state_pub_ = std::make_shared<
    realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>>(pub);

  RCLCPP_INFO(
    get_node()->get_logger(),
    "Configured PPositionController (kp=%.2f, target=%.4f, loop_delay=%.3f, compensate=%s)",
    kp_, target_.load(), loop_delay_, compensate_ ? "true" : "false");

  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn PPositionController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  (void)command_interfaces_[0].set_value(0.0);
  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn PPositionController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  (void)command_interfaces_[0].set_value(0.0);
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type PPositionController::update(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  const double x_meas = state_interfaces_[0].get_optional().value_or(0.0);
  const double v_meas = state_interfaces_[1].get_optional().value_or(0.0);
  const double target = target_.load();

  const double x_pred = compensate_ ? (x_meas + v_meas * loop_delay_) : x_meas;
  const double cmd_vel = kp_ * (target - x_pred);

  (void)command_interfaces_[0].set_value(cmd_vel);

  if (state_pub_ && state_pub_->trylock()) {
    state_pub_->msg_.data = {x_meas, v_meas, target, cmd_vel, x_pred};
    state_pub_->unlockAndPublish();
  }

  return controller_interface::return_type::OK;
}

}  // namespace lab3_control

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  lab3_control::PPositionController,
  controller_interface::ControllerInterface)
