// Owner: Member 6. Unit tests for TransitionBlender (synthetic commands, no ROS master needed).
//   catkin_make run_tests_go1_ctrl_gtest_test_transition_blender
#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "go1_ctrl/transition_blender.h"

using namespace go1;

namespace {

constexpr double kDt = 0.002;

// Motor torque of a leg command at joint state (q, dq), as the motor computes it.
Vec3 motorTorque(const LegCommand& c, const Vec3& q, const Vec3& dq) {
  return c.tau + c.kp.cwiseProduct(c.q - q) + c.kd.cwiseProduct(c.dq - dq);
}

RobotCommand swingCmd() {  // position control
  RobotCommand c;
  for (LegCommand& l : c.leg) {
    l.q = Vec3(0.1, 0.9, -1.6);
    l.dq = Vec3(0.0, 0.5, -0.5);
    l.kp = Vec3(60, 60, 60);
    l.kd = Vec3(3, 3, 3);
    l.tau = Vec3(0.5, -1.0, 1.0);
  }
  return c;
}

RobotCommand stanceCmd(double tau = 10.0) {  // torque control with light damping
  RobotCommand c;
  for (LegCommand& l : c.leg) {
    l.q = Vec3(0.0, 0.7, -1.3);
    l.kp = Vec3::Zero();
    l.kd = Vec3(1.5, 1.5, 1.5);
    l.tau = Vec3(tau, -tau, 2 * tau);
  }
  return c;
}

GaitState sched(bool contact, double progress) {
  GaitState g;
  for (LegGait& l : g.leg) {
    l.contact = contact;
    l.stance_progress = contact ? progress : 0.0;
    l.swing_progress = contact ? 0.0 : progress;
  }
  return g;
}

std::array<bool, kNumLegs> all(bool c) {
  std::array<bool, kNumLegs> a;
  a.fill(c);
  return a;
}

}  // namespace

TEST(TransitionBlender, MixKeepsMotorTorqueLinear) {
  std::mt19937 rng(1);
  std::uniform_real_distribution<double> u(-2.0, 2.0);
  const LegCommand a = swingCmd().leg[0], b = stanceCmd().leg[0];
  for (int i = 0; i < 200; ++i) {
    const double w = (i % 21) / 20.0;
    const Vec3 q(u(rng), u(rng), u(rng)), dq(u(rng), u(rng), u(rng));
    const Vec3 expect = (1.0 - w) * motorTorque(a, q, dq) + w * motorTorque(b, q, dq);
    EXPECT_LT((motorTorque(mixLegCommands(a, b, w), q, dq) - expect).norm(), 1e-9);
  }
}

TEST(TransitionBlender, TouchdownRampsIn) {
  TransitionBlender b;
  RobotCommand out;
  const int n = static_cast<int>(std::round(b.params().ramp_time / kDt));  // 20 cycles
  for (int i = 1; i <= n; ++i) {
    b.blend(sched(true, 0.05), all(true), swingCmd(), stanceCmd(), out);
    EXPECT_NEAR(b.weight(FR), std::min(1.0, i * kDt / b.params().ramp_time), 1e-9);
  }
  EXPECT_DOUBLE_EQ(b.weight(FR), 1.0);
  EXPECT_EQ(out.leg[FR].tau, stanceCmd().leg[FR].tau);
}

TEST(TransitionBlender, LiftoffFadesOutHeldStanceCommand) {
  TransitionBlender b;
  RobotCommand out;
  for (int i = 0; i < 30; ++i) b.blend(sched(true, 0.5), all(true), swingCmd(), stanceCmd(10), out);
  ASSERT_DOUBLE_EQ(b.weight(FR), 1.0);

  // Liftoff. The live stance output for a swing leg is garbage (here 99 Nm): it must not be used.
  b.blend(sched(false, 0.0), all(false), swingCmd(), stanceCmd(99), out);
  const double w1 = b.weight(FR);
  EXPECT_NEAR(w1, 1.0 - kDt / b.params().liftoff_ramp_time, 1e-9);
  const LegCommand expect = mixLegCommands(swingCmd().leg[FR], stanceCmd(10).leg[FR], w1);
  EXPECT_LT((out.leg[FR].tau - expect.tau).norm(), 1e-9) << "fades the HELD stance command";

  const int n = static_cast<int>(std::ceil(b.params().liftoff_ramp_time / kDt));
  for (int i = 0; i < n; ++i) b.blend(sched(false, 0.05), all(false), swingCmd(), stanceCmd(99), out);
  EXPECT_DOUBLE_EQ(b.weight(FR), 0.0);
  EXPECT_EQ(out.leg[FR].tau, swingCmd().leg[FR].tau);
}

TEST(TransitionBlender, LiftoffHardSwitchWhenRampZero) {
  TransitionParams p;
  p.liftoff_ramp_time = 0.0;
  TransitionBlender b(p);
  RobotCommand out;
  for (int i = 0; i < 30; ++i) b.blend(sched(true, 0.5), all(true), swingCmd(), stanceCmd(), out);
  b.blend(sched(false, 0.0), all(false), swingCmd(), stanceCmd(), out);
  EXPECT_DOUBLE_EQ(b.weight(FR), 0.0);
}

TEST(TransitionBlender, NoWeightJumpsAnywhere) {
  // Random schedules and contacts: the weight never changes faster than its ramps allow.
  TransitionBlender b;
  RobotCommand out;
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  const double up = kDt / b.params().ramp_time + 1e-9;
  const double down = kDt / b.params().liftoff_ramp_time + 1e-9;
  double prev = 0.0;
  for (int i = 0; i < 5000; ++i) {
    const bool sc = u(rng) < 0.6;
    b.blend(sched(sc, u(rng)), all(u(rng) < 0.5), swingCmd(), stanceCmd(), out);
    const double w = b.weight(FR);
    ASSERT_GE(w, 0.0);
    ASSERT_LE(w, 1.0);
    ASSERT_LE(w - prev, up);
    ASSERT_LE(prev - w, down);
    prev = w;
  }
}

TEST(TransitionBlender, LateTouchdownKeepsSwingUntilLateTime) {
  TransitionBlender b;  // late_window 0.25, late_time 0.08 s
  RobotCommand out;
  const int wait = static_cast<int>(std::round(b.params().late_time / kDt));  // 40 cycles
  for (int i = 0; i < wait - 1; ++i) {
    b.blend(sched(true, 0.1), all(false), swingCmd(), stanceCmd(), out);
    ASSERT_DOUBLE_EQ(b.weight(FR), 0.0) << "cycle " << i << ": still reaching down";
  }
  b.blend(sched(true, 0.1), all(false), swingCmd(), stanceCmd(), out);
  EXPECT_GT(b.weight(FR), 0.0) << "after late_time the stance command ramps in";
}

TEST(TransitionBlender, LateTouchdownEndsAtContact) {
  TransitionBlender b;
  RobotCommand out;
  for (int i = 0; i < 10; ++i) b.blend(sched(true, 0.1), all(false), swingCmd(), stanceCmd(), out);
  ASSERT_DOUBLE_EQ(b.weight(FR), 0.0);
  b.blend(sched(true, 0.12), all(true), swingCmd(), stanceCmd(), out);
  EXPECT_GT(b.weight(FR), 0.0);
}

TEST(TransitionBlender, PastLateWindowUsesStance) {
  TransitionBlender b;
  RobotCommand out;
  b.blend(sched(true, b.params().late_window + 0.01), all(false), swingCmd(), stanceCmd(), out);
  EXPECT_GT(b.weight(FR), 0.0) << "an unloaded foot in mid-stance keeps the stance command";
}

TEST(TransitionBlender, EarlyTouchdown) {
  TransitionBlender b;
  RobotCommand out;
  b.blend(sched(false, 0.5), all(true), swingCmd(), stanceCmd(), out);
  EXPECT_DOUBLE_EQ(b.weight(FR), 0.0) << "contact mid-swing (scuff): stay on the swing command";
  b.blend(sched(false, 0.8), all(true), swingCmd(), stanceCmd(), out);
  EXPECT_GT(b.weight(FR), 0.0) << "contact late in the swing: early touchdown, stance ramps in";
}

TEST(TransitionBlender, ResetClearsState) {
  TransitionBlender b;
  RobotCommand out;
  for (int i = 0; i < 30; ++i) b.blend(sched(true, 0.5), all(true), swingCmd(), stanceCmd(), out);
  b.reset();
  for (int leg = 0; leg < kNumLegs; ++leg) EXPECT_DOUBLE_EQ(b.weight(leg), 0.0);
  b.blend(sched(false, 0.1), all(false), swingCmd(), stanceCmd(), out);
  EXPECT_EQ(out.leg[FR].tau, swingCmd().leg[FR].tau) << "no held stance command after reset";
}

TEST(TransitionParams, ValidateRejectsBadValues) {
  EXPECT_EQ(TransitionParams().validate(), "");
  TransitionParams p;
  p.late_window = 1.5;
  EXPECT_NE(p.validate(), "");
  p = TransitionParams();
  p.liftoff_ramp_time = -0.01;
  EXPECT_NE(p.validate(), "");
  p = TransitionParams();
  p.liftoff_ramp_time = 0.5;
  EXPECT_NE(p.validate(), "");
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
