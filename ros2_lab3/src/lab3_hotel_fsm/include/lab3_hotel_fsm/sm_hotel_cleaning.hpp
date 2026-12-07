#pragma once

#include "lab3_hotel_fsm/clients/cl_hotel_task.hpp"
#include "lab3_hotel_fsm/events.hpp"
#include "smacc2/smacc.hpp"

namespace lab3_hotel_fsm
{

struct StCheckBedding;
struct StRestockBedding;
struct StCleanStain;
struct StReplaceLinen;
struct StReplaceBlanket;
struct StReportIssue;
struct StMissionComplete;
struct StMissionFailed;

struct OrRobot : public smacc2::Orthogonal<OrRobot>
{
  void onInitialize() override
  {
    this->createClient<ClHotelTask>();
  }
};

struct SmHotelCleaning
  : public smacc2::SmaccStateMachineBase<SmHotelCleaning, StCheckBedding>
{
  using SmaccStateMachineBase::SmaccStateMachineBase;

  int clean_attempts_{0};

  void onInitialize() override
  {
    this->getNode()->declare_parameter<std::string>("season", "winter");
    const std::string season = this->getNode()->get_parameter("season").as_string();
    RCLCPP_INFO(
      this->getNode()->get_logger(),
      "[SmHotelCleaning] Ініціалізовано скінченний автомат SMACC2 (season='%s')",
      season.c_str());

    this->createOrthogonal<OrRobot>();
  }
};

}  // namespace lab3_hotel_fsm

#include "lab3_hotel_fsm/client_behaviors/cb_execute_task.hpp"
#include "lab3_hotel_fsm/states/st_check_bedding.hpp"
#include "lab3_hotel_fsm/states/st_restock_bedding.hpp"
#include "lab3_hotel_fsm/states/st_clean_stain.hpp"
#include "lab3_hotel_fsm/states/st_replace_linen.hpp"
#include "lab3_hotel_fsm/states/st_replace_blanket.hpp"
#include "lab3_hotel_fsm/states/st_report_issue.hpp"
#include "lab3_hotel_fsm/states/st_mission_complete.hpp"
#include "lab3_hotel_fsm/states/st_mission_failed.hpp"
