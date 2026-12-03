#pragma once
// Owner: Member 6. Contact detection.
//
// Per leg, every control cycle (only in GAIT; main.cpp calls update(), keep its signature):
//
//   1. foot force from the foot sensor (or, after a sensor fault, from the joint torques)
//   2. optional low-pass filter (filter_hz) for noisy hardware sensors
//   3. hysteresis: contact starts above on_force, ends below off_force. In the middle of a
//      scheduled swing a touchdown is unlikely, so contact then needs on_force_swing instead
//      (rejects scuffs and noise). Ending a contact never depends on the schedule: a foot that
//      carries no load is reported as not in contact, also during scheduled stance, because
//      the estimator and the Walk support check rely on that.
//   4. debounce: a new state must hold for debounce_time before it is reported
//   5. contact probability: force evidence combined with the schedule (Bayes), for logging and
//      the transition blender; the boolean flag does not use it
//
// Sensor health (needs setKinematics): in the middle of each scheduled stance the foot sensor
// is compared with the force estimated from the joint torques, F = -(J^T)^-1 tau, low-passed.
// That estimate is far too noisy for contact timing (it swings by +-100-250 N while the leg
// swings) but fine as a stance average. If the sensor reads no load while the torques say the
// foot carries weight for fault_stances stances in a row, the sensor is marked faulty (ROS
// warning) and, with torque_fallback, that leg uses the torque estimate with its own
// thresholds. It recovers after the same number of stances where the sensor agrees again.
// Limitation: a leg that carries little weight in mid-stance (FR and RL in our canter) cannot
// be checked this way, because the torque estimate never shows enough load.
//
// Test noise (simulation only, off by default): noise_std / noise_bias / noise_scale /
// dropout_prob corrupt the foot force before step 1, to test the detector against
// hardware-like sensors in Gazebo.
//
// Parameters: config/transition.yaml, contact: block (loadParams).
#include <array>
#include <memory>
#include <random>
#include <string>

#include "go1_ctrl/kinematics.h"
#include "go1_ctrl/types.h"

namespace ros {
class NodeHandle;
}

namespace go1 {

struct ContactParams {
  // Hysteresis on the (filtered) foot force [N].
  double on_force = 15.0;        // contact starts above this force
  double off_force = 5.0;        // and ends below this one; must be < on_force
  double on_force_swing = 40.0;  // contact start threshold in the middle of a scheduled swing
  double swing_gate_start = 0.15;  // "middle of the swing" = swing progress in
  double swing_gate_end = 0.60;    // [swing_gate_start, swing_gate_end]

  double filter_hz = 0.0;        // low-pass cutoff on the foot force [Hz]; 0 = off
  double debounce_time = 0.004;  // a new state must hold this long [s]; 0 = off

  // Contact probability: logistic in the force around (on_force + off_force) / 2 with this
  // width, combined with the schedule prior below.
  double prob_force_width = 4.0;  // [N]
  double prior_stance = 0.9;      // P(contact) from the schedule in mid-stance
  double prior_swing = 0.1;       // ... in mid-swing
  double prior_edge = 0.5;        // ... near touchdown / liftoff (first/last 15 % of a phase)

  // Sensor health check and torque fallback (needs setKinematics).
  double torque_filter_hz = 10.0;  // low-pass cutoff on the torque-based force [Hz]
  double fault_force = 30.0;       // torque estimate above this while the sensor reads < off_force
  int fault_stances = 3;           // ... in this many stances in a row = sensor fault
  bool torque_fallback = true;     // a faulty leg uses the torque estimate
  double torque_on_force = 25.0;   // thresholds for the torque estimate [N]
  double torque_off_force = 10.0;

  // Test noise on the foot force (simulation only).
  double noise_std = 0.0;     // Gaussian noise [N]
  double noise_bias = 0.0;    // offset [N]
  double noise_scale = 1.0;   // gain error (1 = none)
  double dropout_prob = 0.0;  // probability per cycle that a reading is 0

  // Empty if the values are usable, otherwise what is wrong.
  std::string validate() const;
  bool testNoiseOn() const {
    return noise_std > 0.0 || noise_bias != 0.0 || noise_scale != 1.0 || dropout_prob > 0.0;
  }
};

class ContactDetector {
 public:
  explicit ContactDetector(const ContactParams& p = ContactParams());

  // Reads the contact: block (e.g. ~contact/on_force) from nh. Missing keys keep their
  // current value; invalid values are rejected with an error and the current ones kept.
  void loadParams(ros::NodeHandle& nh);
  void setParams(const ContactParams& p) { p_ = p; }
  const ContactParams& params() const { return p_; }

  // Enables the torque-based force (sensor health check and fallback).
  void setKinematics(const Kinematics& kin) { kin_.reset(new Kinematics(kin)); }

  // Gait schedule for the next update(). main.cpp passes this cycle's GaitState after the
  // scheduler ran, so update() uses the schedule of the previous cycle (2 ms old). A schedule
  // older than 0.05 s is ignored (no gating, neutral prior).
  void setSchedule(const GaitState& g, double t);

  // Actual contact per leg.
  std::array<bool, kNumLegs> update(const RobotState& s);

  // Per-leg outputs of the last update(), for logging and the blender.
  double probability(int leg) const { return prob_[leg]; }
  double force(int leg) const { return force_[leg]; }          // force used for the decision [N]
  double torqueForce(int leg) const { return torque_f_[leg]; }  // filtered torque estimate [N]
  bool sensorFault(int leg) const { return fault_[leg]; }

  void reset();

 private:
  double scheduleUpdate(int leg, double f_sensor);  // health check; returns prior
  double readForce(int leg, double raw);            // test noise

  ContactParams p_;
  std::unique_ptr<Kinematics> kin_;
  GaitState sched_;
  double sched_t_ = -1.0;
  double t_prev_ = -1.0;
  double dt_ = 0.002;
  bool sched_valid_ = false;

  std::array<bool, kNumLegs> contact_{};
  std::array<double, kNumLegs> pending_t_{};  // time the raw state has differed from contact_
  std::array<double, kNumLegs> filt_{};       // filtered sensor force
  std::array<double, kNumLegs> force_{};
  std::array<double, kNumLegs> torque_f_{};
  std::array<double, kNumLegs> prob_{};
  // health check, per leg: mid-stance samples of the current stance, and how many of them
  // looked faulty; consecutive faulty / healthy stances; previous scheduled contact
  std::array<int, kNumLegs> mid_n_{}, mid_bad_{}, bad_stances_{}, good_stances_{};
  std::array<bool, kNumLegs> was_stance_{}, fault_{};
  std::mt19937 rng_{12345};
};

}  // namespace go1
