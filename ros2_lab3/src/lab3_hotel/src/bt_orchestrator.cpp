#include <atomic>
#include <chrono>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/loggers/bt_cout_logger.h"
#include "lab3_interfaces/action/execute_task.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using ExecuteTask = lab3_interfaces::action::ExecuteTask;
using GoalHandleExecuteTask = rclcpp_action::ClientGoalHandle<ExecuteTask>;

class ExecuteTaskNode : public BT::StatefulActionNode {
public:
  ExecuteTaskNode(
    const std::string & name,
    const BT::NodeConfig & config,
    rclcpp::Node::SharedPtr node,
    rclcpp_action::Client<ExecuteTask>::SharedPtr client)
  : BT::StatefulActionNode(name, config),
    node_(std::move(node)),
    client_(std::move(client))
  {
  }

  static BT::PortsList providedPorts() {
    return {
      BT::InputPort<std::string>("task"),
      BT::InputPort<std::string>("arg", "")
    };
  }

  BT::NodeStatus onStart() override {
    std::string task, arg;
    if (!getInput("task", task) || task.empty()) {
      RCLCPP_ERROR(node_->get_logger(), "ExecuteTaskNode '%s' missing 'task' port", name().c_str());
      return BT::NodeStatus::FAILURE;
    }
    getInput("arg", arg);

    if (!client_->wait_for_action_server(std::chrono::seconds(5))) {
      RCLCPP_ERROR(node_->get_logger(), "Action-сервер /execute_task недоступний");
      return BT::NodeStatus::FAILURE;
    }

    auto goal_msg = ExecuteTask::Goal();
    goal_msg.task_name = task;
    goal_msg.argument = arg;

    done_.store(false);
    success_.store(false);

    auto options = rclcpp_action::Client<ExecuteTask>::SendGoalOptions();
    options.goal_response_callback =
      [this](const GoalHandleExecuteTask::SharedPtr & gh) {
        if (!gh) {
          RCLCPP_ERROR(node_->get_logger(), "Ціль відхилено сервером /execute_task");
          success_.store(false);
          done_.store(true);
        }
      };
    options.result_callback =
      [this, task](const GoalHandleExecuteTask::WrappedResult & wrapped) {
        if (wrapped.result) {
          success_.store(wrapped.result->success);
          RCLCPP_INFO(
            node_->get_logger(),
            "[BT] '%s' -> %s (%s)",
            task.c_str(),
            wrapped.result->success ? "SUCCESS" : "FAILURE",
            wrapped.result->message.c_str());
        } else {
          success_.store(false);
        }
        done_.store(true);
      };

    client_->async_send_goal(goal_msg, options);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override {
    if (!done_.load()) {
      return BT::NodeStatus::RUNNING;
    }
    return success_.load() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

  void onHalted() override {
    done_.store(true);
    success_.store(false);
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<ExecuteTask>::SharedPtr client_;
  std::atomic<bool> done_{false};
  std::atomic<bool> success_{false};
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("bt_orchestrator");

  node->declare_parameter<std::string>("season", "winter");
  const std::string default_tree =
    ament_index_cpp::get_package_share_directory("lab3_hotel") + "/trees/hotel_cleaning.xml";
  node->declare_parameter<std::string>("tree_file", default_tree);

  const std::string season = node->get_parameter("season").as_string();
  const std::string tree_file = node->get_parameter("tree_file").as_string();

  RCLCPP_INFO(node->get_logger(), "Запуск BT оркестратора (season='%s')", season.c_str());

  {
    std::ifstream xml_in(tree_file);
    if (xml_in.is_open()) {
      std::stringstream ss;
      ss << xml_in.rdbuf();
      std::cout << "=== Behavior Tree XML (" << tree_file << ") ===\n"
                << ss.str() << "==========================================\n";
    }
  }

  auto client = rclcpp_action::create_client<ExecuteTask>(node, "/execute_task");

  BT::BehaviorTreeFactory factory;
  factory.registerBuilder<ExecuteTaskNode>(
    "ExecuteTask",
    [node, client](const std::string & name, const BT::NodeConfig & config) {
      return std::make_unique<ExecuteTaskNode>(name, config, node, client);
    });

  auto blackboard = BT::Blackboard::create();
  blackboard->set("season", season);

  BT::Tree tree = factory.createTreeFromFile(tree_file, blackboard);
  BT::StdCoutLogger cout_logger(tree);

  BT::NodeStatus status = BT::NodeStatus::RUNNING;
  rclcpp::WallRate loop_rate(std::chrono::milliseconds(20));

  while (rclcpp::ok() && status == BT::NodeStatus::RUNNING) {
    rclcpp::spin_some(node);
    status = tree.tickOnce();
    loop_rate.sleep();
  }

  std::cout << "\n=== Фінальний статус місії BehaviorTree: "
            << BT::toStr(status) << " ===\n";

  RCLCPP_INFO(
    node->get_logger(),
    "Місію завершено зі статусом: %s",
    std::string(BT::toStr(status)).c_str());

  rclcpp::shutdown();
  return (status == BT::NodeStatus::SUCCESS) ? 0 : 1;
}
