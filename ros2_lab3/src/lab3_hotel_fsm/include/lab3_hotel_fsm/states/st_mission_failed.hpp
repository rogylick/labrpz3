#pragma once

#include "smacc2/smacc.hpp"

namespace lab3_hotel_fsm
{

struct StMissionFailed : smacc2::SmaccState<StMissionFailed, SmHotelCleaning>
{
  using SmaccState::SmaccState;

  static void staticConfigure() {}

  void onEntry()
  {
    RCLCPP_ERROR(
      getLogger(),
      "[State: StMissionFailed] Mission aborted after reporting issue to hotel staff.");
  }
};

}  // namespace lab3_hotel_fsm
