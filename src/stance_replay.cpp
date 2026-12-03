// Owner: Member 5. Offline replay of the stance controller on a recorded run.
//
// Gazebo does not reproduce the real robot's sensor noise, so stance gains are hard to
// tune in simulation. This tool feeds the logged sensor data of a real run (data.csv from
// record_run.sh) through StanceController row by row and writes the torque it commands.
// Use it through scripts/evaluation/stance_replay.py, which loads the run's params.yaml
// and compares the result with what the robot actually got.
//
//   stance_replay data.csv out.csv [name=value | name=v1,v2,v3 ...]
//
// Rows outside GAIT are skipped (the controller resets itself after a 0.1 s gap).
// The contact schedule comes from contact_sched_<leg>; the walk CoM shift is not logged,
// so Walk runs are not replayed exactly.
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "go1_ctrl/stance_controller.h"

using namespace go1;

namespace {

std::vector<std::string> split(const std::string& s, char sep) {
  std::vector<std::string> out;
  std::stringstream ss(s);
  std::string x;
  while (std::getline(ss, x, sep)) out.push_back(x);
  return out;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "usage: stance_replay data.csv out.csv [name=value | name=v1,v2,v3 ...]\n";
    return 1;
  }

  // Parameters from the command line.
  std::map<std::string, std::vector<double>> params;
  for (int i = 3; i < argc; ++i) {
    const std::string a = argv[i];
    const auto eq = a.find('=');
    if (eq == std::string::npos) {
      std::cerr << "bad parameter " << a << " (expected name=value)\n";
      return 1;
    }
    std::vector<double> v;
    for (const auto& x : split(a.substr(eq + 1), ',')) {
      if (x == "true" || x == "false")
        v.push_back(x == "true" ? 1.0 : 0.0);
      else
        v.push_back(std::atof(x.c_str()));
    }
    params[a.substr(0, eq)] = v;
  }
  StanceParams p;
  loadStanceParams(
      [&](const std::string& n, double& v) {
        auto it = params.find(n);
        if (it == params.end() || it->second.size() != 1) return false;
        v = it->second[0];
        return true;
      },
      [&](const std::string& n, std::vector<double>& v) {
        auto it = params.find(n);
        if (it == params.end()) return false;
        v = it->second;
        return true;
      },
      [&](const std::string& n, bool& v) {
        auto it = params.find(n);
        if (it == params.end() || it->second.size() != 1) return false;
        v = it->second[0] != 0.0;
        return true;
      },
      p);
  StanceController stance(p);

  std::ifstream in(argv[1]);
  if (!in) {
    std::cerr << "cannot open " << argv[1] << "\n";
    return 1;
  }
  std::string line;
  std::getline(in, line);
  std::map<std::string, int> col;
  {
    const auto h = split(line, ',');
    for (int i = 0; i < static_cast<int>(h.size()); ++i) col[h[i]] = i;
  }
  const char* legs[] = {"FR", "FL", "RR", "RL"};
  const char* joints[] = {"hip", "thigh", "calf"};
  auto idx = [&](const std::string& n) {
    auto it = col.find(n);
    if (it == col.end()) {
      std::cerr << "column " << n << " missing in " << argv[1] << "\n";
      std::exit(1);
    }
    return it->second;
  };

  std::ofstream out(argv[2]);
  out << "t";
  for (auto l : legs)
    for (auto j : joints) out << ",tau_" << l << "_" << j;
  for (auto l : legs)
    for (auto j : joints) out << ",kd_" << l << "_" << j;
  for (auto l : legs) out << ",F_" << l << "_x,F_" << l << "_y,F_" << l << "_z";
  out << ",yaw_error\n";

  long n = 0;
  while (std::getline(in, line)) {
    const auto f = split(line, ',');
    auto v = [&](const std::string& name) { return std::atof(f[idx(name)].c_str()); };
    if (static_cast<int>(v("mode")) != 2) continue;  // Mode::GAIT

    RobotState s;
    s.t = v("t");
    for (int leg = 0; leg < kNumLegs; ++leg)
      for (int j = 0; j < kJointsPerLeg; ++j) {
        const std::string x = std::string(legs[leg]) + "_" + joints[j];
        s.q[jointIndex(leg, j)] = v("q_" + x);
        s.dq[jointIndex(leg, j)] = v("dq_" + x);
        s.tau[jointIndex(leg, j)] = v("tau_est_" + x);
      }
    s.quat = Eigen::Quaterniond(v("quat_w"), v("quat_x"), v("quat_y"), v("quat_z"));
    s.gyro = Vec3(v("gyro_x"), v("gyro_y"), v("gyro_z"));
    s.acc = Vec3(v("acc_x"), v("acc_y"), v("acc_z"));
    for (int leg = 0; leg < kNumLegs; ++leg)
      s.foot_force[leg] = v(std::string("foot_force_") + legs[leg]);
    s.pos = Vec3(v("pos_x"), v("pos_y"), v("pos_z"));
    s.vel = Vec3(v("vel_x"), v("vel_y"), v("vel_z"));

    GaitState g;
    for (int leg = 0; leg < kNumLegs; ++leg)
      g.leg[leg].contact = v(std::string("contact_sched_") + legs[leg]) > 0.5;

    BodyCmd cmd;
    cmd.vel = Vec3(v("cmd_vel_x"), v("cmd_vel_y"), 0.0);
    cmd.yaw_rate = v("cmd_yaw_rate");

    RobotCommand rc;
    stance.compute(s, g, cmd, rc);

    out << s.t;
    for (int leg = 0; leg < kNumLegs; ++leg)
      for (int j = 0; j < kJointsPerLeg; ++j) out << "," << rc.leg[leg].tau[j];
    for (int leg = 0; leg < kNumLegs; ++leg)
      for (int j = 0; j < kJointsPerLeg; ++j) out << "," << rc.leg[leg].kd[j];
    for (int leg = 0; leg < kNumLegs; ++leg) {
      const Vec3& F = stance.lastForce(leg);
      out << "," << F.x() << "," << F.y() << "," << F.z();
    }
    out << "," << stance.yawError() << "\n";
    ++n;
  }
  std::cerr << "replayed " << n << " GAIT rows\n";
  return n > 0 ? 0 : 2;
}
