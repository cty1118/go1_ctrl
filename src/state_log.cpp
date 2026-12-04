// Full state + command log (see state_log.h).
#include "go1_ctrl/state_log.h"

namespace go1 {
namespace {

const char* const kLegNames[kNumLegs] = {"FR", "FL", "RR", "RL"};
const char* const kJointNames[kJointsPerLeg] = {"hip", "thigh", "calf"};
const char* const kAxes[3] = {"x", "y", "z"};

void addJointNames(const std::string& prefix, std::vector<std::string>& f) {
  for (int leg = 0; leg < kNumLegs; ++leg)
    for (int j = 0; j < kJointsPerLeg; ++j)
      f.push_back(prefix + "_" + kLegNames[leg] + "_" + kJointNames[j]);
}

void addVec3Names(const std::string& prefix, std::vector<std::string>& f) {
  for (int a = 0; a < 3; ++a) f.push_back(prefix + "_" + kAxes[a]);
}

void addLegNames(const std::string& prefix, std::vector<std::string>& f) {
  for (int leg = 0; leg < kNumLegs; ++leg) f.push_back(prefix + "_" + kLegNames[leg]);
}

void addVec3(const Vec3& v, std::vector<double>& out) {
  for (int a = 0; a < 3; ++a) out.push_back(v[a]);
}

}  // namespace

std::vector<std::string> stateLogFields() {
  std::vector<std::string> f;
  f.push_back("t");
  f.push_back("mode");
  f.push_back("gait");
  f.push_back("io_status");
  // measured
  addJointNames("q", f);
  addJointNames("dq", f);
  addJointNames("tau_est", f);
  f.push_back("quat_w");
  f.push_back("quat_x");
  f.push_back("quat_y");
  f.push_back("quat_z");
  addVec3Names("gyro", f);
  addVec3Names("acc", f);
  addLegNames("foot_force", f);
  addVec3Names("pos", f);
  addVec3Names("vel", f);
  // operator command
  f.push_back("cmd_vel_x");
  f.push_back("cmd_vel_y");
  f.push_back("cmd_yaw_rate");
  // motor command sent to io->write()
  addJointNames("cmd_q", f);
  addJointNames("cmd_dq", f);
  addJointNames("cmd_kp", f);
  addJointNames("cmd_kd", f);
  addJointNames("cmd_tau", f);
  // stance controller (Member 5) and contacts
  for (int leg = 0; leg < kNumLegs; ++leg) addVec3Names(std::string("stance_F_") + kLegNames[leg], f);
  f.push_back("stance_i_roll");
  f.push_back("stance_i_pitch");
  addLegNames("contact_sched", f);
  addLegNames("contact_det", f);
  for (int leg = 0; leg < kNumLegs; ++leg) addVec3Names(std::string("torque_grf_") + kLegNames[leg], f);
  addLegNames("contact_prob", f);   // contact detector (Member 6)
  addLegNames("contact_force", f);
  addLegNames("contact_fault", f);
  addLegNames("blend_w", f);        // transition blender (Member 6)
  f.push_back("stopping");          // safe stop (Member 6)
  addLegNames("stop_planted", f);
  return f;
}

std::string stateLogFieldsCsv() {
  std::string csv;
  for (const std::string& name : stateLogFields()) {
    if (!csv.empty()) csv += ",";
    csv += name;
  }
  return csv;
}

void fillStateLog(const RobotState& s, const RobotCommand& cmd, const StateLogExtras& x,
                  std::vector<double>& out) {
  out.clear();
  out.push_back(s.t);
  out.push_back(x.mode);
  out.push_back(x.gait);
  out.push_back(x.io_status);
  for (int i = 0; i < kNumJoints; ++i) out.push_back(s.q[i]);
  for (int i = 0; i < kNumJoints; ++i) out.push_back(s.dq[i]);
  for (int i = 0; i < kNumJoints; ++i) out.push_back(s.tau[i]);
  out.push_back(s.quat.w());
  out.push_back(s.quat.x());
  out.push_back(s.quat.y());
  out.push_back(s.quat.z());
  addVec3(s.gyro, out);
  addVec3(s.acc, out);
  for (int leg = 0; leg < kNumLegs; ++leg) out.push_back(s.foot_force[leg]);
  addVec3(s.pos, out);
  addVec3(s.vel, out);
  out.push_back(x.body.vel.x());
  out.push_back(x.body.vel.y());
  out.push_back(x.body.yaw_rate);
  for (int leg = 0; leg < kNumLegs; ++leg) addVec3(cmd.leg[leg].q, out);
  for (int leg = 0; leg < kNumLegs; ++leg) addVec3(cmd.leg[leg].dq, out);
  for (int leg = 0; leg < kNumLegs; ++leg) addVec3(cmd.leg[leg].kp, out);
  for (int leg = 0; leg < kNumLegs; ++leg) addVec3(cmd.leg[leg].kd, out);
  for (int leg = 0; leg < kNumLegs; ++leg) addVec3(cmd.leg[leg].tau, out);
  for (int leg = 0; leg < kNumLegs; ++leg) addVec3(x.stance_force[leg], out);
  out.push_back(x.i_roll);
  out.push_back(x.i_pitch);
  for (int leg = 0; leg < kNumLegs; ++leg) out.push_back(x.scheduled_contact[leg] ? 1.0 : 0.0);
  for (int leg = 0; leg < kNumLegs; ++leg) out.push_back(x.detected_contact[leg] ? 1.0 : 0.0);
  for (int leg = 0; leg < kNumLegs; ++leg) addVec3(x.torque_grf[leg], out);
  for (int leg = 0; leg < kNumLegs; ++leg) out.push_back(x.contact_prob[leg]);
  for (int leg = 0; leg < kNumLegs; ++leg) out.push_back(x.contact_force[leg]);
  for (int leg = 0; leg < kNumLegs; ++leg) out.push_back(x.contact_fault[leg] ? 1.0 : 0.0);
  for (int leg = 0; leg < kNumLegs; ++leg) out.push_back(x.blend_weight[leg]);
  out.push_back(x.stopping ? 1.0 : 0.0);
  for (int leg = 0; leg < kNumLegs; ++leg) out.push_back(x.stop_planted[leg] ? 1.0 : 0.0);
}

}  // namespace go1
