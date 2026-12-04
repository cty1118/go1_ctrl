// Owner: Member 6. Safe stop (see gait_stopper.h).
#include "go1_ctrl/gait_stopper.h"

#include <algorithm>
#include <cmath>

#include <ros/ros.h>

namespace go1 {

std::string StopParams::validate() const {
  if (!std::isfinite(settle_time) || settle_time < 0.0) return "settle_time must be >= 0";
  if (!std::isfinite(timeout) || timeout <= 0.0) return "timeout must be > 0";
  if (timeout <= settle_time) return "timeout must be greater than settle_time";
  if (!std::isfinite(com_ramp_time) || com_ramp_time < 0.0) return "com_ramp_time must be >= 0";
  if (!std::isfinite(planted_progress) || planted_progress <= 0.0 || planted_progress >= 1.0)
    return "planted_progress must be in (0, 1)";
  return "";
}

void GaitStopper::loadParams(ros::NodeHandle& nh) {
  StopParams p = p_;
  nh.param("stop/settle_time", p.settle_time, p.settle_time);
  nh.param("stop/timeout", p.timeout, p.timeout);
  nh.param("stop/com_ramp_time", p.com_ramp_time, p.com_ramp_time);
  nh.param("stop/planted_progress", p.planted_progress, p.planted_progress);
  const std::string err = p.validate();
  if (!err.empty()) {
    ROS_ERROR("[stop] rejected stop/ parameters (%s), keeping the defaults", err.c_str());
  } else {
    p_ = p;
  }
  ROS_INFO("[stop] safe stop: settle %.0f ms after all feet are planted, timeout %.1f s",
           p_.settle_time * 1e3, p_.timeout);
}

void GaitStopper::start(double t) {
  if (active_) return;
  active_ = true;
  done_ = false;
  t_start_ = t;
  t_all_ = -1.0;
  com_valid_ = false;
  planted_.fill(false);
}

int GaitStopper::plantedCount() const {
  return static_cast<int>(std::count(planted_.begin(), planted_.end(), true));
}

GaitState GaitStopper::apply(const GaitState& g, const std::array<bool, kNumLegs>& contact,
                             double t) {
  if (!active_) return g;
  GaitState out = g;

  // Walk CoM shift -> 0 (smoothstep), from its value at the first stopping cycle.
  if (!com_valid_) {
    com_start_ = g.com_shift;
    com_valid_ = true;
  }
  const double a = p_.com_ramp_time > 0.0
                       ? std::min(1.0, std::max(0.0, (t - t_start_) / p_.com_ramp_time))
                       : 1.0;
  out.com_shift = (1.0 - a * a * (3.0 - 2.0 * a)) * com_start_;

  bool all = true;
  for (int leg = 0; leg < kNumLegs; ++leg) {
    if (!planted_[leg] && g.leg[leg].contact && contact[leg]) planted_[leg] = true;
    if (planted_[leg]) {
      LegGait& l = out.leg[leg];
      l.contact = true;
      l.stance_progress = p_.planted_progress;
      l.swing_progress = 0.0;
      l.phase = 0.0;
    }
    all = all && planted_[leg] && contact[leg];
  }

  if (all) {
    if (t_all_ < 0.0) t_all_ = t;
    done_ = t - t_all_ >= p_.settle_time;
  } else {
    t_all_ = -1.0;  // a foot lost contact: settle again
    done_ = false;
  }
  return out;
}

}  // namespace go1
