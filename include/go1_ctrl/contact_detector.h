#pragma once
// Owner: Member 6. Contact detection.
//
// Phase 1: force threshold with hysteresis (first written by Member 4 as a local test version,
// now maintained by Member 6). A foot is in contact once its force rises above on_force and
// stays in contact until the force drops below off_force, so it does not flicker when a foot
// carries 20-40 N in the four-leg phase of a trot.
//
// Parameters: config/transition.yaml, contact: block (loadParams). main.cpp calls update():
// keep its signature (see the README).
#include <array>
#include <string>

#include "go1_ctrl/types.h"

namespace ros {
class NodeHandle;
}

namespace go1 {

struct ContactParams {
  double on_force = 15.0;  // contact starts above this foot force [N]
  double off_force = 5.0;  // and ends below this one [N]

  // Empty if the values are usable, otherwise what is wrong.
  std::string validate() const;
};

class ContactDetector {
 public:
  explicit ContactDetector(const ContactParams& p = ContactParams()) : p_(p) {}

  // Reads the contact: block (e.g. ~contact/on_force) from nh. Missing keys keep their
  // current value; invalid values are rejected with an error and the defaults are kept.
  void loadParams(ros::NodeHandle& nh);
  void setParams(const ContactParams& p) { p_ = p; }
  const ContactParams& params() const { return p_; }

  // Actual contact per leg from the foot forces.
  std::array<bool, kNumLegs> update(const RobotState& s);

  void reset() { contact_.fill(false); }

 private:
  ContactParams p_;
  std::array<bool, kNumLegs> contact_{};
};

}  // namespace go1
