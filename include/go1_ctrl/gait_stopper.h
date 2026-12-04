#pragma once
// Owner: Member 6. Safe stop: GAIT -> STAND only once every foot is on the ground.
//
// Before, the stop key switched straight to STAND, which interpolates the joints from wherever
// they are to the standing pose. A leg in mid-swing then drops or drags its foot and a leg
// in stance is moved while it carries the body: the robot rolled up to 14 deg (canter) during
// the stand-up (Phase 0/2 recordings).
//
// While a stop is active (main.cpp, velocity command zero), apply() edits the scheduler's
// GaitState before the swing / stance controllers and the blender see it:
//  - a leg that is scheduled in stance AND detected in contact is PLANTED: from then on it
//    is reported in stance (contact = true, stance_progress = planted_progress, past the
//    blender's late-touchdown window), so it is never lifted again and keeps the stance
//    command even if its contact flickers;
//  - a leg in swing (or a late touchdown) keeps the scheduler's state: it finishes its swing
//    and is planted when it lands;
//  - the Walk CoM shift is ramped to zero over com_ramp_time, so the body centres over the
//    feet (the stance controller then holds its position: station keeping).
// done() once all four legs are planted and in contact for settle_time; timedOut() after
// timeout (main.cpp then goes to STAND anyway, as before).
//
// Parameters: config/transition.yaml, stop: block (loadParams).
#include <array>
#include <string>

#include "go1_ctrl/types.h"

namespace ros {
class NodeHandle;
}

namespace go1 {

struct StopParams {
  double settle_time = 0.3;        // all feet planted and in contact this long -> done [s]
  double timeout = 1.5;            // give up and go to STAND anyway [s]
  double com_ramp_time = 0.3;      // Walk CoM shift -> 0 over this time [s]
  double planted_progress = 0.5;   // stance progress reported for planted legs

  // Empty if the values are usable, otherwise what is wrong.
  std::string validate() const;
};

class GaitStopper {
 public:
  explicit GaitStopper(const StopParams& p = StopParams()) : p_(p) {}

  void loadParams(ros::NodeHandle& nh);
  void setParams(const StopParams& p) { p_ = p; }
  const StopParams& params() const { return p_; }

  // Begin a stop at time t (no effect if one is already active).
  void start(double t);
  // Abort the stop (e.g. a gait key was pressed): the scheduler's GaitState is used again.
  void cancel() { active_ = false; }
  bool active() const { return active_; }

  // The GaitState to use this cycle while stopping. `contact` = detected contact.
  GaitState apply(const GaitState& g, const std::array<bool, kNumLegs>& contact, double t);

  bool planted(int leg) const { return planted_[leg]; }
  int plantedCount() const;
  bool done() const { return done_; }
  bool timedOut(double t) const { return active_ && t - t_start_ >= p_.timeout; }
  double elapsed(double t) const { return active_ ? t - t_start_ : 0.0; }

 private:
  StopParams p_;
  bool active_ = false;
  bool done_ = false;
  double t_start_ = 0.0;
  double t_all_ = -1.0;  // time since which all legs are planted and in contact
  Vec3 com_start_ = Vec3::Zero();
  bool com_valid_ = false;
  std::array<bool, kNumLegs> planted_{};
};

}  // namespace go1
