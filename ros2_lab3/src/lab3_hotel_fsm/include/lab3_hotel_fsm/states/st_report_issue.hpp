#pragma once

#include "smacc2/smacc.hpp"

namespace lab3_hotel_fsm
{

struct StReportIssue : smacc2::SmaccState<StReportIssue, SmHotelCleaning>
{
  using SmaccState::SmaccState;

  typedef boost::mpl::list<
    smacc2::Transition<EvTaskSuccess, StMissionFailed, smacc2::SUCCESS>,
    smacc2::Transition<EvTaskFailure, StMissionFailed, smacc2::ABORT>
  > reactions;

  static void staticConfigure()
  {
    configure_orthogonal<OrRobot, CbExecuteTask>("report_issue", "");
  }

  void onEntry()
  {
    RCLCPP_ERROR(getLogger(), "[State: StReportIssue] Сповіщення персоналу про неможливість очищення...");
  }
};

}  // namespace lab3_hotel_fsm
