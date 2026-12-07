#pragma once

#include "smacc2/smacc.hpp"

namespace lab3_hotel_fsm
{

struct StCleanStain : smacc2::SmaccState<StCleanStain, SmHotelCleaning>
{
  using SmaccState::SmaccState;

  typedef boost::mpl::list<
    smacc2::Transition<EvTaskSuccess, StReplaceLinen, smacc2::SUCCESS>,
    smacc2::Transition<EvRetryClean, StCleanStain, smacc2::ABORT>,
    smacc2::Transition<EvMaxAttemptsReached, StReportIssue, smacc2::ABORT>
  > reactions;

  static void staticConfigure()
  {
    configure_orthogonal<OrRobot, CbExecuteTask>("clean_stain", "");
  }

  void onEntry()
  {
    auto & sm = this->context<SmHotelCleaning>();
    sm.clean_attempts_++;
    RCLCPP_INFO(
      getLogger(),
      "[State: StCleanStain] Очищення плями (спроба %d/3)...",
      sm.clean_attempts_);
  }
};

}  // namespace lab3_hotel_fsm
