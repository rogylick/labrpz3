#pragma once

#include <string>
#include <utility>

#include "lab3_hotel_fsm/clients/cl_hotel_task.hpp"
#include "lab3_hotel_fsm/events.hpp"
#include "smacc2/smacc.hpp"

namespace lab3_hotel_fsm
{

struct SmHotelCleaning;

class CbExecuteTask : public smacc2::SmaccAsyncClientBehavior
{
public:
  CbExecuteTask(std::string task_name, std::string argument = "")
  : task_name_(std::move(task_name)),
    argument_(std::move(argument))
  {
  }

  void runtimeConfigure() override
  {
    this->requiresClient(client_);
    sm_ = dynamic_cast<SmHotelCleaning *>(this->getStateMachine());
  }

  void onEntry() override
  {
    if (!client_) {
      RCLCPP_ERROR(getLogger(), "[CbExecuteTask] Клієнт ClHotelTask недоступний");
      this->postEvent<EvTaskFailure>();
      return;
    }

    const bool ok = client_->executeTask(
      task_name_,
      argument_,
      [this]() { return this->isShutdownRequested(); });

    if (this->isShutdownRequested()) {
      return;
    }

    if (ok) {
      this->postEvent<EvTaskSuccess>();
    } else if (task_name_ == "clean_stain") {
      if (sm_ && sm_->clean_attempts_ < 3) {
        this->postEvent<EvRetryClean>();
      } else {
        this->postEvent<EvMaxAttemptsReached>();
      }
    } else {
      this->postEvent<EvTaskFailure>();
    }
  }

private:
  std::string task_name_;
  std::string argument_;
  ClHotelTask * client_{nullptr};
  SmHotelCleaning * sm_{nullptr};
};

}  // namespace lab3_hotel_fsm
