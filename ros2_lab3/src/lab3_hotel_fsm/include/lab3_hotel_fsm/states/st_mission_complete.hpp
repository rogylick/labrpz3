#pragma once

#include "smacc2/smacc.hpp"

namespace lab3_hotel_fsm
{

struct StMissionComplete : smacc2::SmaccState<StMissionComplete, SmHotelCleaning>
{
  using SmaccState::SmaccState;

  static void staticConfigure() {}

  void onEntry()
  {
    RCLCPP_INFO(
      getLogger(),
      "[State: StMissionComplete] Room service cleaning mission completed successfully!");
  }
};

}  // namespace lab3_hotel_fsm
