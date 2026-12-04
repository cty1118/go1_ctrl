#pragma once
// Owner: Member 5. Stance leg impedance control.
// main.cpp calls compute(): keep its signature (see the README).
//
// Each stance leg acts as a virtual spring-damper between the body and its foot:
//   F_i = K (p_ref - p) + D (v_ref - v) + F_ff        (world-aligned axes, at the foot)
//   + attitude PD: extra vertical force from the roll / pitch errors
//   tau_i = J^T R^T F_i                                (rotate into the body/leg frame)
// F is the force the leg applies to the ground, so the gravity share F_ff points DOWN.
//
// On top of tau, a light joint PD holds each stance leg towards a LEVEL body at the
// target height (see joint_kp below). It resists roll, pitch and sinking directly in
// the joints, which the force terms alone did not do strongly enough on 2 legs (trot).
#include <array>
#include <vector>
#include "go1_ctrl/kinematics.h"
#include "go1_ctrl/types.h"

namespace go1 {

struct StanceParams {
  double mass = 13.1;  // total robot mass [kg] (sum of go1.urdf links)
  double gravity = 9.81;

  // Body height target [m]. <= 0 uses BodyCmd::height (0.30 by default).
  double height = 0.0;

  // Virtual spring-damper per leg (x, y, z), world-aligned axes.
  Vec3 kp = Vec3(300.0, 300.0, 800.0);  // [N/m]
  Vec3 kd = Vec3(30.0, 30.0, 60.0);     // [N s/m]

  // Attitude PD: corrective body torque from roll / pitch error and rate.
  // Raised from 50/3 (roll) and 80/5 (pitch): on the ground the trot rolled 15-20 deg
  // every step (Member 7, PR #11), 20 deg gave only ~17 Nm of correction.
  double kp_roll = 150.0;   // [Nm/rad]
  double kd_roll = 6.0;     // [Nm s/rad]
  double kp_pitch = 150.0;  // [Nm/rad]
  double kd_pitch = 6.0;    // [Nm s/rad]

  // Attitude integral. Every ground test leaned nose-down and left-down (the CoM is not
  // at the body origin, but gravity is shared equally between the stance legs), and a PD
  // only corrects once the error is there. The integral builds up the missing torque.
  double ki_roll = 60.0;   // [Nm/(rad s)]
  double ki_pitch = 60.0;  // [Nm/(rad s)]
  double i_max = 10.0;     // clamp on each integral torque [Nm]

  // Joint PD during stance. The joint target is the IK of the foot at its CURRENT
  // horizontal position and the target height below a level body, so it resists roll,
  // pitch and sinking but does not hold the foot back while the body walks over it.
  // Was 0 / 1 (pure torque control).
  Vec3 joint_kp = Vec3(0.0, 0.0, 0.0);
  Vec3 joint_kd = Vec3(1.5, 1.5, 1.5);

  // ---- Balance controller (force distribution over all stance legs) ----
  // With only two diagonal feet on the ground, vertical forces cannot make a torque
  // about the line between them, so the per-leg law above cannot stop the body from
  // rolling over that line (ground tests, Nov 14). The balance controller solves for
  // the ground reaction forces of all stance feet together, horizontal ones included:
  //   minimise |A f - [F_des; T_des]|_W^2 + reg |f|^2,   A = [I ... I; [r_1]x ... [r_n]x]
  // then clips every force to the friction cone. balance = false: per-leg law only.
  bool balance = true;
  double kp_height = 1000.0;  // vertical force per height error [N/m]
  double kd_height = 100.0;   // [N s/m]
  double kd_vel_xy = 150.0;   // horizontal force per velocity error [N s/m]
  double kp_com = 600.0;      // Walk: horizontal force per metre of g.com_shift [N/m]
  // Station keeping: with no velocity command (and no Walk CoM shift), pull the body back
  // to where it stopped. Without it the in-place gallop drifted sideways.
  double kp_hold = 200.0;     // [N/m]
  double hold_max = 30.0;     // clamp on the station-keeping force [N]
  double kd_yaw = 5.0;        // yaw torque per yaw-rate error [Nm s/rad]
  // Heading hold: yaw torque per heading error [Nm/rad], 0 = off (rate damping only).
  // The reference is the heading at GAIT entry, advanced by the commanded yaw rate.
  double kp_yaw = 0.0;
  double yaw_err_max = 0.35;     // heading error is limited to this [rad] (no wind-up)
  double yaw_torque_max = 5.0;   // clamp on the heading-hold torque [Nm]
  // Low-pass time constant on the leg-odometry body velocity used by kd_vel_xy and
  // kd_height [s], 0 = off. The real joint velocities are noisy (see stance_controller.cpp).
  double vel_filter_tau = 0.0;
  double w_torque = 10.0;     // weight of the torque rows against the force rows
  double reg = 1e-3;          // regularisation on the forces
  double friction = 0.6;      // friction coefficient for the cone clip
  double fz_min = 5.0;        // minimum normal force of a stance foot [N]
  double fz_max = 250.0;      // maximum normal force of a stance foot [N]
  double support_force = 10.0;  // a stance foot counts as support above this force [N]
  // ... and stays support until its force drops below this [N]. >= support_force: no
  // hysteresis (the old behaviour). Real robot: lower, the foot sensors are noisy.
  double support_release = 10.0;

  // Clamp on the stance torque per joint (hip, thigh, calf) [Nm].
  // Below the motor limits in fsm.yaml; Safety clamps again after the blender.
  Vec3 tau_max = Vec3(20.0, 20.0, 30.0);
};

// Fill p from a parameter source (ROS ~stance/..., or a recorded run's params.yaml in the
// replay tool). Each getter returns false when the parameter is not set; p keeps its value.
template <class GetD, class GetV, class GetB>
void loadStanceParams(GetD getd, GetV getv, GetB getb, StanceParams& p) {
  auto d = [&](const char* n, double& v) { double x; if (getd(n, x)) v = x; };
  auto v3 = [&](const char* n, Vec3& v) {
    std::vector<double> x;
    if (getv(n, x) && x.size() == 3) v = Vec3(x[0], x[1], x[2]);
  };
  d("mass", p.mass);           d("gravity", p.gravity);     d("height", p.height);
  v3("kp", p.kp);              v3("kd", p.kd);
  d("kp_roll", p.kp_roll);     d("kd_roll", p.kd_roll);     d("kp_pitch", p.kp_pitch);
  d("kd_pitch", p.kd_pitch);   d("ki_roll", p.ki_roll);     d("ki_pitch", p.ki_pitch);
  d("i_max", p.i_max);
  v3("joint_kp", p.joint_kp);  v3("joint_kd", p.joint_kd);  v3("tau_max", p.tau_max);
  bool b;
  if (getb("balance", b)) p.balance = b;
  d("kp_height", p.kp_height); d("kd_height", p.kd_height); d("kd_vel_xy", p.kd_vel_xy);
  d("kp_com", p.kp_com);       d("kp_hold", p.kp_hold);     d("hold_max", p.hold_max);
  d("kd_yaw", p.kd_yaw);       d("kp_yaw", p.kp_yaw);       d("yaw_err_max", p.yaw_err_max);
  d("yaw_torque_max", p.yaw_torque_max);                    d("vel_filter_tau", p.vel_filter_tau);
  d("w_torque", p.w_torque);   d("reg", p.reg);             d("friction", p.friction);
  d("fz_min", p.fz_min);       d("fz_max", p.fz_max);       d("support_force", p.support_force);
  d("support_release", p.support_release);
}

class StanceController {
 public:
  // Default Go1 geometry (Member 2's defaultGo1Geometry()). Reads the gains from the ROS
  // parameters ~stance/... if they exist (config/stance.yaml, loaded by sim.launch),
  // otherwise keeps the defaults in StanceParams.
  StanceController();
  explicit StanceController(const StanceParams& p);
  StanceController(const StanceParams& p, const std::array<LegGeometry, kNumLegs>& geometry);

  // Command for every leg as if it were in stance; the blender picks per leg.
  void compute(const RobotState& s, const GaitState& g, const BodyCmd& cmd, RobotCommand& out);

  const StanceParams& params() const { return p_; }
  // Last foot force per leg (world-aligned axes, force the leg applies to the ground),
  // for the debug topic and plots.
  const Vec3& lastForce(int leg) const { return force_[leg]; }
  // Current integral torques about x (roll) and y (pitch) [Nm], for debugging.
  double integralRoll() const { return i_roll_; }
  double integralPitch() const { return i_pitch_; }
  double yawError() const { return yaw_error_; }  // heading-hold error [rad] (0 if off)

 private:
  StanceParams p_;
  std::array<LegGeometry, kNumLegs> geometry_;
  Kinematics kin_;  // Member 2
  std::array<Vec3, kNumLegs> force_{{Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero()}};

  // Attitude integral state. Reset when compute() was not called for a while
  // (a new GAIT session).
  double i_roll_ = 0.0;
  double i_pitch_ = 0.0;
  double t_prev_ = 0.0;
  bool has_t_ = false;
  Vec3 hold_pos_ = Vec3::Zero();  // world position held while there is no command
  bool hold_valid_ = false;
  double yaw_ref_ = 0.0;          // heading-hold reference [rad]
  bool yaw_ref_valid_ = false;
  double yaw_error_ = 0.0;
  Vec3 v_body_f_ = Vec3::Zero();  // filtered leg-odometry velocity
  bool v_body_f_valid_ = false;
  std::array<bool, kNumLegs> was_support_{{false, false, false, false}};
};

}  // namespace go1
