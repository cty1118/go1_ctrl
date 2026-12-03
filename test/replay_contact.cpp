// Owner: Member 6. Offline replay of a recorded run through ContactDetector (open loop).
//
//   rosrun go1_ctrl replay_contact data.csv [--noise STD] [--dropout P] [--dead-leg 0..3]
//                                           [--param NAME=VALUE ...]
//
// data.csv comes from record_run.sh / state_log_to_csv.py. Only GAIT rows are used. The gait
// progress is rebuilt from the logged scheduled-contact flags. Compares the Phase 0
// placeholder (hysteresis only) with the current detector (with the joint torques for the
// sensor health check), for the clean recorded foot force or with test noise / a dead sensor.
// --param sets a ContactParams field of the current detector, e.g. --param fault_force=40.
//
// Columns: lost = scheduled stance, no contact; swingc = scheduled swing, contact;
// flips/s per leg; fault = fraction of samples with a sensor fault flagged; dead-leg = how
// often the zeroed leg still shows contact in scheduled stance (needs --dead-leg).
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "go1_ctrl/contact_detector.h"
#include "go1_ctrl/estimator.h"  // defaultGo1Geometry()

using namespace go1;

namespace {

const char* const kLegs[kNumLegs] = {"FR", "FL", "RR", "RL"};
const char* const kJoints[kJointsPerLeg] = {"hip", "thigh", "calf"};

bool setParam(ContactParams& p, const std::string& kv) {
  const size_t eq = kv.find('=');
  if (eq == std::string::npos) return false;
  const std::string k = kv.substr(0, eq);
  const double v = std::atof(kv.c_str() + eq + 1);
  std::map<std::string, double*> d = {
      {"on_force", &p.on_force}, {"off_force", &p.off_force},
      {"on_force_swing", &p.on_force_swing}, {"swing_gate_start", &p.swing_gate_start},
      {"swing_gate_end", &p.swing_gate_end}, {"filter_hz", &p.filter_hz},
      {"debounce_time", &p.debounce_time}, {"torque_filter_hz", &p.torque_filter_hz},
      {"fault_force", &p.fault_force}, {"torque_on_force", &p.torque_on_force},
      {"torque_off_force", &p.torque_off_force}};
  if (k == "fault_stances") { p.fault_stances = static_cast<int>(v); return true; }
  if (k == "torque_fallback") { p.torque_fallback = v != 0.0; return true; }
  auto it = d.find(k);
  if (it == d.end()) return false;
  *it->second = v;
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: %s data.csv [--noise STD] [--dropout P] [--dead-leg N]"
                         " [--param NAME=VALUE ...]\n", argv[0]);
    return 1;
  }
  double noise = 0.0, dropout = 0.0;
  int dead = -1;
  ContactParams cur;
  for (int i = 2; i < argc; ++i) {
    const bool has = i + 1 < argc;
    if (!std::strcmp(argv[i], "--noise") && has) noise = std::atof(argv[++i]);
    else if (!std::strcmp(argv[i], "--dropout") && has) dropout = std::atof(argv[++i]);
    else if (!std::strcmp(argv[i], "--dead-leg") && has) dead = std::atoi(argv[++i]);
    else if (!std::strcmp(argv[i], "--param") && has) {
      if (!setParam(cur, argv[++i])) { std::fprintf(stderr, "unknown --param %s\n", argv[i]); return 1; }
    } else { std::fprintf(stderr, "unknown argument %s\n", argv[i]); return 1; }
  }
  if (!cur.validate().empty()) { std::fprintf(stderr, "invalid params: %s\n", cur.validate().c_str()); return 1; }

  // ---- read the GAIT rows ----
  std::ifstream f(argv[1]);
  if (!f) { std::fprintf(stderr, "cannot open %s\n", argv[1]); return 1; }
  std::string line;
  std::getline(f, line);
  std::map<std::string, int> col;
  {
    std::stringstream ss(line);
    std::string c;
    for (int i = 0; std::getline(ss, c, ','); ++i) col[c] = i;
  }
  auto need = [&col](const std::string& name) {
    if (!col.count(name)) { std::fprintf(stderr, "column %s missing\n", name.c_str()); std::exit(1); }
    return col[name];
  };
  std::vector<std::vector<double>> rows;
  const int c_mode = need("mode");
  while (std::getline(f, line)) {
    std::vector<double> r;
    std::stringstream ss(line);
    std::string c;
    while (std::getline(ss, c, ',')) r.push_back(c.empty() ? 0.0 : std::atof(c.c_str()));
    if (static_cast<int>(r.size()) > c_mode && r[c_mode] == 2.0) rows.push_back(r);
  }
  const int n = rows.size();
  if (n < 100) { std::fprintf(stderr, "only %d GAIT rows\n", n); return 1; }
  const int c_t = need("t");

  // ---- gait progress from the scheduled-contact flags ----
  std::vector<std::array<LegGait, kNumLegs>> sched(n);
  for (int l = 0; l < kNumLegs; ++l) {
    const int k = need(std::string("contact_sched_") + kLegs[l]);
    for (int i = 0; i < n;) {
      int j = i;
      while (j < n && rows[j][k] == rows[i][k]) ++j;
      const double T = rows[std::min(j, n - 1)][c_t] - rows[i][c_t];
      const bool c = rows[i][k] > 0.5;
      for (int m = i; m < j; ++m) {
        const double p = T > 0.0 ? (rows[m][c_t] - rows[i][c_t]) / T : 0.0;
        sched[m][l].contact = c;
        sched[m][l].stance_progress = c ? p : 0.0;
        sched[m][l].swing_progress = c ? 0.0 : p;
      }
      i = j;
    }
  }

  // ---- detectors ----
  ContactParams placeholder;  // Phase 0: hysteresis only
  placeholder.debounce_time = 0.0;
  placeholder.on_force_swing = placeholder.on_force;
  placeholder.torque_fallback = false;
  struct Cfg { const char* name; ContactParams p; bool kin; };
  std::vector<Cfg> cfgs = {{"placeholder", placeholder, false}, {"current", cur, true}};
  const double dur = rows[n - 1][c_t] - rows[0][c_t];
  std::printf("%s: %d GAIT rows, %.1f s, noise %.1f N, dropout %.3f%s\n", argv[1], n, dur, noise,
              dropout, dead >= 0 ? (std::string(", dead sensor ") + kLegs[dead]).c_str() : "");

  for (Cfg& cf : cfgs) {
    cf.p.noise_std = noise;
    cf.p.dropout_prob = dropout;
    ContactDetector d(cf.p);
    if (cf.kin) d.setKinematics(Kinematics(defaultGo1Geometry()));
    long lost = 0, swingc = 0, flips = 0, faults = 0, tot = 0, dead_st = 0, dead_c = 0;
    std::array<bool, kNumLegs> prev{};
    for (int i = 0; i < n; ++i) {
      const std::vector<double>& r = rows[i];
      RobotState s;
      s.t = r[c_t];
      s.quat = Eigen::Quaterniond(r[need("quat_w")], r[need("quat_x")], r[need("quat_y")], r[need("quat_z")]);
      for (int l = 0; l < kNumLegs; ++l) {
        s.foot_force[l] = l == dead ? 0.0 : r[need(std::string("foot_force_") + kLegs[l])];
        for (int j = 0; j < kJointsPerLeg; ++j) {
          const std::string suffix = std::string(kLegs[l]) + "_" + kJoints[j];
          s.q[kJointsPerLeg * l + j] = r[need("q_" + suffix)];
          s.tau[kJointsPerLeg * l + j] = r[need("tau_est_" + suffix)];
        }
      }
      const std::array<bool, kNumLegs> c = d.update(s);
      GaitState g;
      g.leg = sched[i];
      d.setSchedule(g, s.t + 0.002);  // like main.cpp: used by the next update
      for (int l = 0; l < kNumLegs; ++l) {
        const bool sc = sched[i][l].contact;
        ++tot;
        lost += sc && !c[l];
        swingc += !sc && c[l];
        if (i > 0 && c[l] != prev[l]) ++flips;
        faults += d.sensorFault(l);
        if (l == dead && sc) { ++dead_st; dead_c += c[l]; }
      }
      prev = c;
    }
    std::printf("  %-11s lost %5.1f%%  swingc %4.1f%%  flips/s/leg %5.2f  fault %5.1f%%", cf.name,
                100.0 * lost / tot, 100.0 * swingc / tot, flips / dur / kNumLegs, 100.0 * faults / tot);
    if (dead >= 0) std::printf("  dead-leg contact in stance %3.0f%%", dead_st ? 100.0 * dead_c / dead_st : 0.0);
    std::printf("\n");
  }
  return 0;
}
