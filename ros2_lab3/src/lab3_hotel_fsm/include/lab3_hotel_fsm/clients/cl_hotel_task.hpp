#pragma once

#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <string>

#include "lab3_interfaces/action/execute_task.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "smacc2/smacc.hpp"

namespace lab3_hotel_fsm
{

class ClHotelTask : public smacc2::ISmaccClient
{
public:
  using ExecuteTask = lab3_interfaces::action::ExecuteTask;
  using GoalHandleExecuteTask = rclcpp_action::ClientGoalHandle<ExecuteTask>;

  ClHotelTask() = default;
  virtual ~ClHotelTask() = default;

  void onInitialize() override
  {
    action_client_ = rclcpp_action::create_client<ExecuteTask>(
      this->getNode(), "/execute_task");
    RCLCPP_INFO(this->getLogger(), "[ClHotelTask] Action-клієнт створено для /execute_task");
  }

  std::string resolveSeasonalBlanket()
  {
    std::string season = "winter";
    if (this->getNode()->has_parameter("season")) {
      season = this->getNode()->get_parameter("season").as_string();
    }
    if (season == "winter") {
      return "warm_duvet";
    }
    if (season == "summer") {
      return "light_blanket";
    }
    return "all_season_duvet";
  }

  bool executeTask(
    const std::string & task_name,
    const std::string & argument,
    const std::function<bool()> & is_shutdown)
  {
    if (!action_client_) {
      RCLCPP_ERROR(this->getLogger(), "[ClHotelTask] Action-клієнт не ініціалізовано");
      return false;
    }

    for (int i = 0; i < 50 && rclcpp::ok() && !is_shutdown(); ++i) {
      if (action_client_->wait_for_action_server(std::chrono::milliseconds(100))) {
        break;
      }
    }

    if (!action_client_->action_server_is_ready()) {
      RCLCPP_ERROR(this->getLogger(), "[ClHotelTask] Сервер /execute_task недоступний");
      return false;
    }

    ExecuteTask::Goal goal;
    goal.task_name = task_name;
    goal.argument = (argument == "{season}") ? resolveSeasonalBlanket() : argument;

    RCLCPP_INFO(
      this->getLogger(),
      "[ClHotelTask] Відправка цілі: task='%s', argument='%s'",
      goal.task_name.c_str(),
      goal.argument.c_str());

    auto result_promise = std::make_shared<std::promise<bool>>();
    auto result_future = result_promise->get_future();

    rclcpp_action::Client<ExecuteTask>::SendGoalOptions options;
    options.goal_response_callback =
      [this, result_promise](const GoalHandleExecuteTask::SharedPtr & gh) {
        if (!gh) {
          RCLCPP_ERROR(this->getLogger(), "[ClHotelTask] Ціль відхилено сервером");
          try {
            result_promise->set_value(false);
          } catch (const std::future_error &) {
          }
        }
      };

    options.result_callback =
      [this, result_promise, task_name](const GoalHandleExecuteTask::WrappedResult & wrapped) {
        const bool ok =
          (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED) &&
          wrapped.result &&
          wrapped.result->success;
        const std::string msg = wrapped.result ? wrapped.result->message : "no result";
        if (ok) {
          RCLCPP_INFO(
            this->getLogger(),
            "[ClHotelTask] '%s' -> SUCCESS (%s)",
            task_name.c_str(),
            msg.c_str());
        } else {
          RCLCPP_WARN(
            this->getLogger(),
            "[ClHotelTask] '%s' -> FAILURE (%s)",
            task_name.c_str(),
            msg.c_str());
        }
        try {
          result_promise->set_value(ok);
        } catch (const std::future_error &) {
        }
      };

    action_client_->async_send_goal(goal, options);

    while (rclcpp::ok() && !is_shutdown()) {
      if (result_future.wait_for(std::chrono::milliseconds(50)) == std::future_status::ready) {
        return result_future.get();
      }
    }
    return false;
  }

private:
  rclcpp_action::Client<ExecuteTask>::SharedPtr action_client_;
};

}  // namespace lab3_hotel_fsm
