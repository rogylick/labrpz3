#pragma once

#include "smacc2/smacc.hpp"

namespace lab3_hotel_fsm
{

struct StCheckBedding : smacc2::SmaccState<StCheckBedding, SmHotelCleaning>
{
  using SmaccState::SmaccState;

  typedef boost::mpl::list<
    smacc2::Transition<EvTaskSuccess, StCleanStain, smacc2::SUCCESS>,
    smacc2::Transition<EvTaskFailure, StRestockBedding, smacc2::ABORT>
  > reactions;

  static void staticConfigure()
  {
    configure_orthogonal<OrRobot, CbExecuteTask>("check_bedding", "");
  }

  void onEntry()
  {
    RCLCPP_INFO(getLogger(), "[State: StCheckBedding] Перевірка комплекту постільної білизни...");
  }
};

}  // namespace lab3_hotel_fsm
