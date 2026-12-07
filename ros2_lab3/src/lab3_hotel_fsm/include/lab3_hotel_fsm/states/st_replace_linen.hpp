#pragma once

#include "smacc2/smacc.hpp"

namespace lab3_hotel_fsm
{

struct StReplaceLinen : smacc2::SmaccState<StReplaceLinen, SmHotelCleaning>
{
  using SmaccState::SmaccState;

  typedef boost::mpl::list<
    smacc2::Transition<EvTaskSuccess, StReplaceBlanket, smacc2::SUCCESS>,
    smacc2::Transition<EvTaskFailure, StReportIssue, smacc2::ABORT>
  > reactions;

  static void staticConfigure()
  {
    configure_orthogonal<OrRobot, CbExecuteTask>("replace_linen", "");
  }

  void onEntry()
  {
    RCLCPP_INFO(getLogger(), "[State: StReplaceLinen] Заміна постільної білизни...");
  }
};

}  // namespace lab3_hotel_fsm
