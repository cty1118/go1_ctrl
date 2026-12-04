#pragma once
// Full state + command log, one message per control cycle, in every mode (PASSIVE, STAND, GAIT).
// Published by main.cpp on go1_ctrl/state_log (std_msgs/Float64MultiArray). The field names, in
// the same order as the data, are published once (latched) on go1_ctrl/state_log_fields as a
// comma-separated std_msgs/String, so a bag is self-describing:
//
//   rosbag record -O run.bag /go1_ctrl/state_log /go1_ctrl/state_log_fields /go1_ctrl/mode
//   python3 scripts/evaluation/state_log_to_csv.py run.bag --plot
//
// Joint fields use the leg order FR, FL, RR, RL and the joint order hip, thigh, calf, named
// e.g. q_FR_hip. The command fields are the command actually sent to io->write(), after Safety.

#include <array>
#include <string>
#include <vector>

#include "go1_ctrl/types.h"

namespace go1 {

struct StateLogExtras {
  int mode = 0;          // 0 PASSIVE, 1 STAND, 2 GAIT
  int gait = -1;         // GaitType while in GAIT, else -1
  int io_status = 0;     // IOInterface::status(): RealIO = PowerProtect result (< 0 tripped)
  BodyCmd body;          // velocity command used this cycle
  std::array<Vec3, kNumLegs> stance_force{};  // StanceController::lastForce (GAIT only)
  double i_roll = 0.0;   // stance attitude integrals [Nm]
  double i_pitch = 0.0;
  std::array<bool, kNumLegs> scheduled_contact{};  // gait scheduler (GAIT only)
  std::array<bool, kNumLegs> detected_contact{};   // contact detector (GAIT only)
  // Ground reaction force on each foot estimated from the measured joint torques,
  // F = -(J^T)^-1 tau_est, rotated to world-aligned axes (z up, so ~ +mg/n when standing).
  // Independent of the foot sensors: used to calibrate them (calibrate_foot_force.py).
  // Ignores the legs' own weight and joint friction (a few N).
  std::array<Vec3, kNumLegs> torque_grf{};
  // Contact detector internals (Member 6, GAIT only): contact probability (force evidence
  // combined with the schedule), the force used for the decision [N] (filtered sensor, or the
  // torque estimate after a sensor fault) and the sensor fault flag.
  std::array<double, kNumLegs> contact_prob{};
  std::array<double, kNumLegs> contact_force{};
  std::array<bool, kNumLegs> contact_fault{};
  // Transition blender stance weight (Member 6, GAIT only): 0 = swing command, 1 = stance.
  std::array<double, kNumLegs> blend_weight{};
  // Safe stop (Member 6): stop in progress, and which legs are planted.
  bool stopping = false;
  std::array<bool, kNumLegs> stop_planted{};
};

// Field names, in the order fillStateLog() writes them.
std::vector<std::string> stateLogFields();

// Comma-separated stateLogFields(), for the latched fields topic.
std::string stateLogFieldsCsv();

// Writes one row (same length and order as stateLogFields()) into out.
void fillStateLog(const RobotState& s, const RobotCommand& cmd, const StateLogExtras& x,
                  std::vector<double>& out);

}  // namespace go1
