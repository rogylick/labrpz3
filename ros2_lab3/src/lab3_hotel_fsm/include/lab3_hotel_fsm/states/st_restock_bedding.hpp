#pragma once

#include "smacc2/smacc.hpp"

namespace lab3_hotel_fsm
{

struct StRestockBedding : smacc2::SmaccState<StRestockBedding, SmHotelCleaning>
{
  using SmaccState::SmaccState;

  typedef boost::mpl::list<
    smacc2::Transition<EvTaskSuccess, StCleanStain, smacc2::SUCCESS>,
    smacc2::Transition<EvTaskFailure, StReportIssue, smacc2::ABORT>
  > reactions;

  static void staticConfigure()
  {
    configure_orthogonal<OrRobot, CbExecuteTask>("restock_bedding", "pillow");
  }

  void onEntry()
  {
    RCLCPP_INFO(getLogger(), "[State: StRestockBedding] Поповнення комплекту з візка (pillow)...");
  }
};

}  // namespace lab3_hotel_fsm
