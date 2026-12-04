#pragma once
// Owner: Member 6. Blending between swing and stance commands at touchdown and liftoff.
//
// Per leg, a stance weight w in [0, 1]; the command sent is mix(swing, stance, w), chosen so
// that the motor torque  tau + kp (q_des - q) + kd (dq_des - dq)  is exactly
// (1 - w) * swing torque + w * stance torque for any q, dq.
//
//  - stance command wanted (use_stance): scheduled stance with detected contact, or a late
//    touchdown that has waited long enough (see below), or an early touchdown;
//  - touchdown: w ramps 0 -> 1 over ramp_time, from the swing to the live stance command;
//  - liftoff: w ramps 1 -> 0 over liftoff_ramp_time, from the leg's LAST stance command (held
//    from the final stance cycle) to the swing command. The live stance output is not used
//    then: the stance controller computes a command for every leg, and for a leg in swing it
//    pushes the foot down. Without this fade the motor torque jumped ~9 Nm (median, trot) in
//    one cycle at every liftoff (Phase 2 recordings);
//  - late touchdown / bounce: scheduled stance, no detected contact, stance progress below
//    late_window and for at most late_time -> keep the swing command, whose reach-down moves
//    the foot towards the ground (main.cpp keeps SwingParams::reach_window = late_window and
//    touch_force = contact/on_force). Ground recordings: trot feet land 40-90 ms late, but
//    a longer window (0.40 / 120 ms, Phase 3) made trot worse: the reach-down is slower than
//    the stance command's push, so the feet landed even later;
//  - early touchdown: scheduled swing, detected contact, swing progress above early_window
//    -> stance command.
//
// Timing uses the control period dt, not the gait phase: the phase stops while the Walk
// scheduler waits for support, and the blender must not wait with it.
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
  double late_window = 0.25;        // [stance progress, 0..1]
  double late_time = 0.08;          // [s] longest wait for a late touchdown
  double early_window = 0.75;       // [swing progress, 0..1]
  double ramp_time = 0.04;          // [s] touchdown ramp; 0 = hard switch
  double liftoff_ramp_time = 0.02;  // [s] liftoff fade; 0 = hard switch

  // Empty if the values are usable, otherwise what is wrong.
  std::string validate() const;
};

// Mixes two leg commands so that the motor torque is (1 - w) * a + w * b for any q, dq.
LegCommand mixLegCommands(const LegCommand& a, const LegCommand& b, double w);

class TransitionBlender {
 public:
  explicit TransitionBlender(const TransitionParams& p = TransitionParams()) : p_(p) {}

  // Reads the transition: block (e.g. ~transition/ramp_time) from nh. Missing keys keep
  // their current value; invalid values are rejected with an error and the defaults kept.
  void loadParams(ros::NodeHandle& nh);
  void setParams(const TransitionParams& p) { p_ = p; }
  const TransitionParams& params() const { return p_; }

  // Control period [s]; main.cpp sets it from the loop rate.
  void setDt(double dt);
  double dt() const { return dt_; }

  // Per leg: mix swing and stance commands around touchdown and liftoff.
  void blend(const GaitState& g, const std::array<bool, kNumLegs>& contact,
             const RobotCommand& swing, const RobotCommand& stance, RobotCommand& out);

  // Stance weight of the last blend() (0 = swing command, 1 = stance command).
  double weight(int leg) const { return w_[leg]; }

  // Call when a gait (re)starts, so no ramp or wait carries over from the previous gait.
  void reset();

 private:
  TransitionParams p_;
  double dt_ = 0.002;                    // control period [s] (500 Hz)
  std::array<double, kNumLegs> w_{};     // stance weight per leg, 0..1
  std::array<double, kNumLegs> wait_{};  // time in scheduled stance without detected contact
  std::array<LegCommand, kNumLegs> held_{};  // last stance command, faded out at liftoff
  std::array<bool, kNumLegs> held_valid_{};
};

}  // namespace go1
