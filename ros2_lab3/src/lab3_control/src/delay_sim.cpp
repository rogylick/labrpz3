#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "lab3_control/joint_sim.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{

struct SimMetrics
{
  double x_max{0.0};
  double overshoot_pct{0.0};
  double settling_time_s{-1.0};
  bool settled{false};
};

SimMetrics runEpisode(
  const SimParams & params,
  double duration_s,
  const std::string & csv_path = "")
{
  JointDelaySimulator sim(params);
  const size_t total_steps = static_cast<size_t>(std::llround(duration_s / params.dt));
  const size_t ctrl_steps = std::max<size_t>(1, static_cast<size_t>(std::llround(params.period / params.dt)));
  const double band = 0.02 * std::abs(params.x_target);

  std::ofstream csv;
  if (!csv_path.empty()) {
    csv.open(csv_path);
    csv << "t,x,v,u,x_target\n";
    csv << std::fixed << std::setprecision(6);
  }

  double x_max = -std::numeric_limits<double>::infinity();
  size_t last_outside_step = 0;
  double u = 0.0;

  for (size_t step = 0; step <= total_steps; ++step) {
    const double t = static_cast<double>(step) * params.dt;

    if (step % ctrl_steps == 0) {
      u = sim.compute_control(t);
    }
    sim.step_physics(t);

    const double x = sim.x();
    const double v = sim.v();
    x_max = std::max(x_max, x);

    if (std::abs(x - params.x_target) > band) {
      last_outside_step = step;
    }

    if (csv.is_open() && (step % 10 == 0 || step == total_steps)) {
      csv << t << "," << x << "," << v << "," << u << "," << params.x_target << "\n";
    }
  }

  SimMetrics m;
  m.x_max = x_max;
  if (std::abs(params.x_target) > 1e-12) {
    m.overshoot_pct = std::max(0.0, (x_max - params.x_target) / params.x_target * 100.0);
  }
  if (last_outside_step < total_steps) {
    m.settled = true;
    m.settling_time_s = static_cast<double>(last_outside_step + 1) * params.dt;
  } else {
    m.settled = false;
    m.settling_time_s = -1.0;
  }
  return m;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("delay_sim");

  node->declare_parameter<double>("kp", 5.0);
  node->declare_parameter<double>("period", 0.05);
  node->declare_parameter<double>("a_max", 0.5);
  node->declare_parameter<double>("x_target", 0.05);
  node->declare_parameter<double>("actuation_delay", 0.0);
  node->declare_parameter<double>("feedback_delay", 0.0);
  node->declare_parameter<bool>("compensate", false);
  node->declare_parameter<double>("duration", 10.0);
  node->declare_parameter<std::string>("output_csv", "delay_sim.csv");
  node->declare_parameter<bool>("sweep", false);

  const bool sweep = node->get_parameter("sweep").as_bool();
  const std::string output_csv = node->get_parameter("output_csv").as_string();

  if (!sweep) {
    SimParams p;
    p.kp = node->get_parameter("kp").as_double();
    p.period = node->get_parameter("period").as_double();
    p.a_max = node->get_parameter("a_max").as_double();
    p.x_target = node->get_parameter("x_target").as_double();
    p.actuation_delay = node->get_parameter("actuation_delay").as_double();
    p.feedback_delay = node->get_parameter("feedback_delay").as_double();
    p.compensate = node->get_parameter("compensate").as_bool();
    const double duration = node->get_parameter("duration").as_double();

    const SimMetrics m = runEpisode(p, duration, output_csv);
    const double loop_delay_ms = (p.actuation_delay + p.feedback_delay) * 1000.0;

    std::cout << std::fixed << std::setprecision(4)
              << "=== Simulation Results (" << output_csv << ") ===\n"
              << "  Kp              : " << std::setprecision(2) << p.kp << "\n"
              << "  Period T        : " << std::setprecision(0) << (p.period * 1000.0) << " ms\n"
              << "  Loop delay      : " << loop_delay_ms << " ms\n"
              << "  Compensate      : " << (p.compensate ? "true" : "false") << "\n"
              << "  x_max           : " << std::setprecision(4) << m.x_max << " rad\n"
              << "  Overshoot       : " << std::setprecision(1) << m.overshoot_pct << " %\n"
              << "  Settling (±2%)  : "
              << (m.settled ? (std::to_string(m.settling_time_s).substr(0, 4) + " s") : "unsettled")
              << "\n";
  } else {
    struct DelayConfig
    {
      double act;
      double fb;
      bool comp;
    };
    const std::vector<double> kp_list = {2.0, 5.0, 10.0};
    const std::vector<double> period_list = {0.05, 0.10};
    const std::vector<DelayConfig> delay_list = {
      {0.0, 0.0, false},
      {0.10, 0.05, false},
      {0.10, 0.05, true},
      {0.20, 0.10, false},
      {0.20, 0.10, true}
    };

    std::ofstream csv(output_csv);
    csv << "kp,T_ms,actuation_delay_ms,feedback_delay_ms,dt_loop_ms,compensate,x_max,overshoot_pct,settling_time_s,stable\n";
    csv << std::fixed << std::setprecision(4);

    std::cout << "=== Parameter Sweep (30 combinations, 20s horizon) ===\n";
    std::cout << "Kp   | T(ms) | dt_loop(ms) | Comp  | x_max  | Overshoot(%) | Settling(s) | Stable\n";
    std::cout << "-----------------------------------------------------------------------------------\n";

    for (double kp : kp_list) {
      for (double period : period_list) {
        for (const auto & dc : delay_list) {
          SimParams p;
          p.kp = kp;
          p.period = period;
          p.a_max = node->get_parameter("a_max").as_double();
          p.x_target = node->get_parameter("x_target").as_double();
          p.actuation_delay = dc.act;
          p.feedback_delay = dc.fb;
          p.compensate = dc.comp;

          const SimMetrics m = runEpisode(p, 20.0);
          const double loop_ms = (dc.act + dc.fb) * 1000.0;

          csv << kp << ","
              << (period * 1000.0) << ","
              << (dc.act * 1000.0) << ","
              << (dc.fb * 1000.0) << ","
              << loop_ms << ","
              << (dc.comp ? "true" : "false") << ","
              << m.x_max << ","
              << std::setprecision(2) << m.overshoot_pct << ","
              << (m.settled ? m.settling_time_s : -1.0) << ","
              << (m.settled ? "yes" : "no") << "\n"
              << std::setprecision(4);

          std::cout << std::setw(4) << std::setprecision(1) << kp << " | "
                    << std::setw(5) << std::setprecision(0) << (period * 1000.0) << " | "
                    << std::setw(11) << loop_ms << " | "
                    << std::setw(5) << (dc.comp ? "Yes" : "No") << " | "
                    << std::setw(6) << std::setprecision(4) << m.x_max << " | "
                    << std::setw(12) << std::setprecision(1) << m.overshoot_pct << " | "
                    << std::setw(11) << (m.settled ? std::to_string(m.settling_time_s).substr(0, 4) : "inf") << " | "
                    << (m.settled ? "yes" : "no") << "\n";
        }
      }
    }
    std::cout << "Saved sweep table to: " << output_csv << "\n";
  }

  rclcpp::shutdown();
  return 0;
}
