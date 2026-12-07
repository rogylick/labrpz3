#include <memory>
#include <string>
#include <thread>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "lab3_interfaces/action/execute_task.hpp"

using ExecuteTask = lab3_interfaces::action::ExecuteTask;
using GoalHandleExecuteTask = rclcpp_action::ServerGoalHandle<ExecuteTask>;

class RoomServiceExecutor : public rclcpp::Node {
public:
  RoomServiceExecutor() : Node("room_service_executor") {
    this->declare_parameter<int>("cleaning_failures", 2);
    max_failures_ = this->get_parameter("cleaning_failures").as_int();

    action_server_ = rclcpp_action::create_server<ExecuteTask>(
      this, "/execute_task",
      std::bind(&RoomServiceExecutor::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&RoomServiceExecutor::handle_cancel, this, std::placeholders::_1),
      std::bind(&RoomServiceExecutor::handle_accepted, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "Виконавець навичок запущено (action: /execute_task)");
  }

private:
  rclcpp_action::Server<ExecuteTask>::SharedPtr action_server_;
  bool has_pillow_ = false;
  int stain_attempts_ = 0;
  int max_failures_ = 2;

  rclcpp_action::GoalResponse handle_goal(
      const rclcpp_action::GoalUUID &, std::shared_ptr<const ExecuteTask::Goal> goal) {
    RCLCPP_INFO(this->get_logger(), "Отримано ціль: task='%s' argument='%s'",
                goal->task_name.c_str(), goal->argument.c_str());
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleExecuteTask>) {
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandleExecuteTask> goal_handle) {
    std::thread{std::bind(&RoomServiceExecutor::execute, this, goal_handle)}.detach();
  }

  void execute(const std::shared_ptr<GoalHandleExecuteTask> goal_handle) {
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<ExecuteTask::Result>();
    std::this_thread::sleep_for(std::chrono::milliseconds(800));

    if (goal->task_name == "check_bedding") {
      if (!has_pillow_) {
        result->success = false;
        result->message = "Бракує: pillow";
        RCLCPP_WARN(this->get_logger(), "[FAILURE] check_bedding: %s", result->message.c_str());
      } else {
        result->success = true;
        result->message = "Комплект повний";
        RCLCPP_INFO(this->get_logger(), "[SUCCESS] check_bedding: %s", result->message.c_str());
      }
    } else if (goal->task_name == "restock_bedding") {
      has_pillow_ = true;
      result->success = true;
      result->message = "Доставлено з візка: " + goal->argument;
      RCLCPP_INFO(this->get_logger(), "[SUCCESS] restock_bedding: %s", result->message.c_str());
    } else if (goal->task_name == "clean_stain") {
      stain_attempts_++;
      if (stain_attempts_ <= max_failures_) {
        result->success = false;
        result->message = "Пляма залишилась (спроба " + std::to_string(stain_attempts_) + ")";
        RCLCPP_WARN(this->get_logger(), "[FAILURE] clean_stain: %s", result->message.c_str());
      } else {
        result->success = true;
        result->message = "Пляму видалено (спроба " + std::to_string(stain_attempts_) + ")";
        RCLCPP_INFO(this->get_logger(), "[SUCCESS] clean_stain: %s", result->message.c_str());
      }
    } else if (goal->task_name == "replace_linen") {
      result->success = true;
      result->message = "Постільну білизну замінено";
      RCLCPP_INFO(this->get_logger(), "[SUCCESS] replace_linen: %s", result->message.c_str());
    } else if (goal->task_name == "replace_blanket") {
      result->success = true;
      result->message = "Встановлено ковдру: " + goal->argument;
      RCLCPP_INFO(this->get_logger(), "[SUCCESS] replace_blanket: %s", result->message.c_str());
    } else if (goal->task_name == "report_issue") {
      result->success = true;
      result->message = "Персонал повідомлено: пляму не вдалося вивести";
      RCLCPP_INFO(this->get_logger(), "[SUCCESS] report_issue: %s", result->message.c_str());
    } else {
      result->success = false;
      result->message = "Невідоме завдання: " + goal->task_name;
      RCLCPP_ERROR(this->get_logger(), "[FAILURE] %s", result->message.c_str());
    }

    goal_handle->succeed(result);
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RoomServiceExecutor>());
  rclcpp::shutdown();
  return 0;
}
