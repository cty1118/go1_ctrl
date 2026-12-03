#pragma once
// Owner: Member 6. Blending between swing and stance commands at touchdown and liftoff.
//
// Phase 1: contact-aware switch with a ramped stance command (first written by Member 4 as a
// local test version, now maintained by Member 6). Uses both the scheduled contact (gait
// scheduler) and the detected contact (ContactDetector).
//
// Parameters: config/transition.yaml, transition: block (loadParams). main.cpp calls blend():
// keep its signature (see the README).
#include <array>
#include <string>

#include "go1_ctrl/types.h"

namespace ros {
class NodeHandle;
}

namespace go1 {

struct TransitionParams {
  // Per leg:
  //  - late touchdown / bounce: scheduled stance, no detected contact, stance_progress below
  //    late_window and for at most late_time -> keep the swing command;
  //  - early touchdown: scheduled swing, detected contact, swing_progress above
  //    early_window -> stance command;
  //  - the stance command is ramped in from the swing command over ramp_time.
  double late_window = 0.25;   // [stance progress, 0..1]
  double late_time = 0.08;     // [s] longest wait for a late touchdown
  double early_window = 0.75;  // [swing progress, 0..1]
  double ramp_time = 0.04;     // [s] 0 = hard switch

  // Empty if the values are usable, otherwise what is wrong.
  std::string validate() const;
};

class TransitionBlender {
 public:
  explicit TransitionBlender(const TransitionParams& p = TransitionParams()) : p_(p) {}

  // Reads the transition: block (e.g. ~transition/ramp_time) from nh. Missing keys keep
  // their current value; invalid values are rejected with an error and the defaults kept.
  void loadParams(ros::NodeHandle& nh);
  void setParams(const TransitionParams& p) { p_ = p; }
  const TransitionParams& params() const { return p_; }

  // Control period [s]. Timing uses dt, not the gait phase: the phase stops while the Walk
  // scheduler waits for support, and the blender must not wait with it. main.cpp sets it
  // from the loop rate.
  void setDt(double dt);
  double dt() const { return dt_; }

  // Per leg: mix swing and stance commands around touchdown and liftoff (see TransitionParams).
  void blend(const GaitState& g, const std::array<bool, kNumLegs>& contact,
             const RobotCommand& swing, const RobotCommand& stance, RobotCommand& out);

  void reset() {
    w_.fill(0.0);
    wait_.fill(0.0);
  }

 private:
  TransitionParams p_;
  double dt_ = 0.002;                    // control period [s] (500 Hz)
  std::array<double, kNumLegs> w_{};     // stance weight per leg, 0..1
  std::array<double, kNumLegs> wait_{};  // time in scheduled stance without detected contact
};

}  // namespace go1
