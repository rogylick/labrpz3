#pragma once

#include "smacc2/smacc.hpp"

namespace lab3_hotel_fsm
{

struct StReplaceBlanket : smacc2::SmaccState<StReplaceBlanket, SmHotelCleaning>
{
  using SmaccState::SmaccState;

  typedef boost::mpl::list<
    smacc2::Transition<EvTaskSuccess, StMissionComplete, smacc2::SUCCESS>,
    smacc2::Transition<EvTaskFailure, StReportIssue, smacc2::ABORT>
  > reactions;

  static void staticConfigure()
  {
    configure_orthogonal<OrRobot, CbExecuteTask>("replace_blanket", "{season}");
  }

  void onEntry()
  {
    RCLCPP_INFO(getLogger(), "[State: StReplaceBlanket] Встановлення сезонної ковдри...");
  }
};

}  // namespace lab3_hotel_fsm
