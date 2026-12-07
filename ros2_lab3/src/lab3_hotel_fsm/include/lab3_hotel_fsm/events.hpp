#pragma once

#include <boost/statechart/event.hpp>

namespace lab3_hotel_fsm
{

struct EvTaskSuccess : boost::statechart::event<EvTaskSuccess> {};
struct EvTaskFailure : boost::statechart::event<EvTaskFailure> {};
struct EvRetryClean : boost::statechart::event<EvRetryClean> {};
struct EvMaxAttemptsReached : boost::statechart::event<EvMaxAttemptsReached> {};

}  // namespace lab3_hotel_fsm
