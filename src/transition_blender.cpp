// Owner: Member 6. Transition blending (see transition_blender.h).
#include "go1_ctrl/transition_blender.h"

#include <algorithm>
#include <cmath>

#include <ros/ros.h>

namespace go1 {

LegCommand mixLegCommands(const LegCommand& a, const LegCommand& b, double w) {
  // tau_motor = tau + kp q_des - kp q + kd dq_des - kd dq. Mixing tau, kp, kd linearly and
  // choosing q_des, dq_des so that kp q_des and kd dq_des also mix linearly makes the motor
  // torque the same linear mix for every q, dq.
  LegCommand m;
  for (int j = 0; j < kJointsPerLeg; ++j) {
    m.kp[j] = (1.0 - w) * a.kp[j] + w * b.kp[j];
    m.kd[j] = (1.0 - w) * a.kd[j] + w * b.kd[j];
    m.tau[j] = (1.0 - w) * a.tau[j] + w * b.tau[j];
    const double kq = (1.0 - w) * a.kp[j] * a.q[j] + w * b.kp[j] * b.q[j];
    const double kdq = (1.0 - w) * a.kd[j] * a.dq[j] + w * b.kd[j] * b.dq[j];
    m.q[j] = m.kp[j] > 1e-9 ? kq / m.kp[j] : (1.0 - w) * a.q[j] + w * b.q[j];
    m.dq[j] = m.kd[j] > 1e-9 ? kdq / m.kd[j] : (1.0 - w) * a.dq[j] + w * b.dq[j];
  }
  return m;
}

std::string TransitionParams::validate() const {
  if (!std::isfinite(late_window) || late_window < 0.0 || late_window > 1.0)
    return "late_window must be in [0, 1]";
  if (!std::isfinite(early_window) || early_window < 0.0 || early_window > 1.0)
    return "early_window must be in [0, 1]";
  if (!std::isfinite(late_time) || late_time < 0.0) return "late_time must be >= 0";
  if (!std::isfinite(ramp_time) || ramp_time < 0.0) return "ramp_time must be >= 0";
  if (!std::isfinite(liftoff_ramp_time) || liftoff_ramp_time < 0.0 || liftoff_ramp_time > 0.1)
    return "liftoff_ramp_time must be in [0, 0.1] s";
  return "";
}

void TransitionBlender::loadParams(ros::NodeHandle& nh) {
  TransitionParams p = p_;
  nh.param("transition/late_window", p.late_window, p.late_window);
  nh.param("transition/late_time", p.late_time, p.late_time);
  nh.param("transition/early_window", p.early_window, p.early_window);
  nh.param("transition/ramp_time", p.ramp_time, p.ramp_time);
  nh.param("transition/liftoff_ramp_time", p.liftoff_ramp_time, p.liftoff_ramp_time);
  const std::string err = p.validate();
  if (!err.empty()) {
    ROS_ERROR("[transition] rejected transition/ parameters (%s), keeping the defaults",
              err.c_str());
  } else {
    p_ = p;
  }
  ROS_INFO("[transition] late touchdown: window %.2f, max %.0f ms | early touchdown: window %.2f"
           " | ramp %.0f ms, liftoff fade %.0f ms | dt %.1f ms",
           p_.late_window, p_.late_time * 1e3, p_.early_window, p_.ramp_time * 1e3,
           p_.liftoff_ramp_time * 1e3, dt_ * 1e3);
}

void TransitionBlender::setDt(double dt) {
  if (std::isfinite(dt) && dt > 0.0 && dt < 0.1) {
    dt_ = dt;
  } else {
    ROS_ERROR("[transition] invalid control period %.4f s, keeping %.4f s", dt, dt_);
  }
}

void TransitionBlender::reset() {
  w_.fill(0.0);
  wait_.fill(0.0);
  held_valid_.fill(false);
}

void TransitionBlender::blend(const GaitState& g, const std::array<bool, kNumLegs>& contact,
                              const RobotCommand& swing, const RobotCommand& stance,
                              RobotCommand& out) {
  for (int leg = 0; leg < kNumLegs; ++leg) {
    const LegGait& lg = g.leg[leg];

    bool use_stance;
    if (lg.contact) {
      wait_[leg] = contact[leg] ? 0.0 : wait_[leg] + dt_;
      use_stance = contact[leg] || lg.stance_progress >= p_.late_window ||
                   wait_[leg] >= p_.late_time;
    } else {
      wait_[leg] = 0.0;
      use_stance = contact[leg] && lg.swing_progress >= p_.early_window;
    }

    if (use_stance) {
      // Touchdown ramp towards the live stance command.
      w_[leg] = p_.ramp_time > 0.0 ? std::min(1.0, w_[leg] + dt_ / p_.ramp_time) : 1.0;
      held_[leg] = stance.leg[leg];
      held_valid_[leg] = true;
      out.leg[leg] = w_[leg] >= 1.0 ? stance.leg[leg]
                                    : mixLegCommands(swing.leg[leg], stance.leg[leg], w_[leg]);
    } else {
      // Liftoff (or a stance command given up again): fade out the last stance command.
      w_[leg] = (p_.liftoff_ramp_time > 0.0 && held_valid_[leg])
                    ? std::max(0.0, w_[leg] - dt_ / p_.liftoff_ramp_time)
                    : 0.0;
      out.leg[leg] = w_[leg] <= 0.0 ? swing.leg[leg]
                                    : mixLegCommands(swing.leg[leg], held_[leg], w_[leg]);
    }
  }
}

}  // namespace go1
