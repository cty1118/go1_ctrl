// Owner: Member 6. Contact detection (see contact_detector.h).
#include "go1_ctrl/contact_detector.h"

#include <cmath>

#include <ros/ros.h>

namespace go1 {

std::string ContactParams::validate() const {
  if (!std::isfinite(on_force) || !std::isfinite(off_force)) return "thresholds must be finite";
  if (off_force < 0.0) return "off_force must be >= 0";
  if (on_force <= off_force) return "on_force must be greater than off_force";
  return "";
}

void ContactDetector::loadParams(ros::NodeHandle& nh) {
  ContactParams p = p_;
  nh.param("contact/on_force", p.on_force, p.on_force);
  nh.param("contact/off_force", p.off_force, p.off_force);
  const std::string err = p.validate();
  if (!err.empty()) {
    ROS_ERROR("[contact] rejected contact/ parameters (%s), keeping on %.1f N off %.1f N",
              err.c_str(), p_.on_force, p_.off_force);
    return;
  }
  p_ = p;
  ROS_INFO("[contact] hysteresis: on above %.1f N, off below %.1f N", p_.on_force, p_.off_force);
}

std::array<bool, kNumLegs> ContactDetector::update(const RobotState& s) {
  for (int leg = 0; leg < kNumLegs; ++leg) {
    const double f = s.foot_force[leg];
    if (contact_[leg]) {
      if (f < p_.off_force) contact_[leg] = false;
    } else if (f > p_.on_force) {
      contact_[leg] = true;
    }
  }
  return contact_;
}

}  // namespace go1
