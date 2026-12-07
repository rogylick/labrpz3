#pragma once
#include <algorithm>
#include <cmath>
#include <deque>
#include <utility>

struct SimParams {
  double kp = 5.0;
  double period = 0.05;           // T = 50 мс
  double a_max = 0.5;             // 0.5 рад/с^2
  double x_target = 0.05;         // 0.05 рад
  double actuation_delay = 0.0;   // с
  double feedback_delay = 0.0;    // с
  bool compensate = false;
  double dt = 0.001;              // крок інтегрування 1 мс
};

class JointDelaySimulator {
public:
  explicit JointDelaySimulator(const SimParams &p) : p_(p) {
    size_t fb_steps = static_cast<size_t>(std::round(p_.feedback_delay / p_.dt));
    fb_history_.assign(fb_steps + 1, {0.0, 0.0});
  }

  void step_physics(double t) {
    // Застосування відкладених команд актуації
    while (!cmd_queue_.empty() && cmd_queue_.front().first <= t + 1e-9) {
      active_u_ = cmd_queue_.front().second;
      cmd_queue_.pop_front();
    }

    // Інтегрування швидкості з обмеженням прискорення a_max
    double dv_desired = active_u_ - v_;
    double max_dv = p_.a_max * p_.dt;
    double dv = std::clamp(dv_desired, -max_dv, max_dv);
    v_ += dv;
    x_ += v_ * p_.dt;

    // Запис істинного стану в буфер затримки енкодера
    fb_history_.push_back({x_, v_});
    if (fb_history_.size() > static_cast<size_t>(std::round(p_.feedback_delay / p_.dt)) + 1) {
      fb_history_.pop_front();
    }
  }

  double compute_control(double t) {
    auto [x_meas, v_meas] = fb_history_.front();
    double dt_loop = p_.actuation_delay + p_.feedback_delay;
    double x_eval = p_.compensate ? (x_meas + v_meas * dt_loop) : x_meas;
    double error = p_.x_target - x_eval;
    double u = p_.kp * error;

    cmd_queue_.push_back({t + p_.actuation_delay, u});
    return u;
  }

  double x() const { return x_; }
  double v() const { return v_; }

private:
  SimParams p_;
  double x_ = 0.0;
  double v_ = 0.0;
  double active_u_ = 0.0;
  std::deque<std::pair<double, double>> fb_history_;
  std::deque<std::pair<double, double>> cmd_queue_;
};
