// Owner: Member 6. Unit tests for GaitStopper (synthetic schedules, no ROS master needed).
//   catkin_make run_tests_go1_ctrl_gtest_test_gait_stopper
#include <gtest/gtest.h>

#include <cmath>

#include "go1_ctrl/gait_stopper.h"

using namespace go1;

namespace {

constexpr double kDt = 0.002;

// Trot-like schedule at time t: FR+RL and FL+RR alternate, period 0.45 s, duty 0.7.
GaitState trot(double t) {
  GaitState g;
  const double T = 0.45, duty = 0.7;
  const double offset[kNumLegs] = {0.0, 0.5, 0.5, 0.0};
  for (int leg = 0; leg < kNumLegs; ++leg) {
    double ph = t / T - offset[leg];
    ph -= std::floor(ph);
    LegGait& l = g.leg[leg];
    l.phase = ph;
    l.contact = ph < duty;
    l.stance_progress = l.contact ? ph / duty : 0.0;
    l.swing_progress = l.contact ? 0.0 : (ph - duty) / (1.0 - duty);
  }
  return g;
}

// Ideal contact: in contact exactly when scheduled.
std::array<bool, kNumLegs> contactOf(const GaitState& g) {
  std::array<bool, kNumLegs> c;
  for (int leg = 0; leg < kNumLegs; ++leg) c[leg] = g.leg[leg].contact;
  return c;
}

}  // namespace

TEST(GaitStopper, InactivePassesScheduleThrough) {
  GaitStopper st;
  const GaitState g = trot(0.3);
  const GaitState out = st.apply(g, contactOf(g), 0.3);
  for (int leg = 0; leg < kNumLegs; ++leg) EXPECT_EQ(out.leg[leg].contact, g.leg[leg].contact);
}

TEST(GaitStopper, PlantsStanceLegsAtOnceAndSwingLegsWhenTheyLand) {
  GaitStopper st;
  double t = 0.1;  // FR, RL in stance (phase 0.22); FL, RR just started their swing (phase 0.72)
  GaitState g = trot(t);
  ASSERT_TRUE(g.leg[FR].contact);
  ASSERT_FALSE(g.leg[FL].contact);
  st.start(t);
  GaitState out = st.apply(g, contactOf(g), t);
  EXPECT_TRUE(st.planted(FR));
  EXPECT_TRUE(st.planted(RL));
  EXPECT_FALSE(st.planted(FL));
  EXPECT_FALSE(out.leg[FL].contact) << "a swinging leg finishes its swing";

  // Run on: the swinging legs land and are planted; planted legs are never lifted again.
  bool fr_lifted = false;
  for (int i = 0; i < 300 && st.plantedCount() < 4; ++i) {
    t += kDt;
    g = trot(t);
    out = st.apply(g, contactOf(g), t);
    fr_lifted = fr_lifted || !out.leg[FR].contact;
  }
  EXPECT_EQ(st.plantedCount(), 4);
  EXPECT_FALSE(fr_lifted);
  for (int leg = 0; leg < kNumLegs; ++leg) {
    EXPECT_TRUE(out.leg[leg].contact);
    EXPECT_DOUBLE_EQ(out.leg[leg].stance_progress, st.params().planted_progress);
  }
}

TEST(GaitStopper, LateTouchdownIsNotPlantedUntilContact) {
  GaitStopper st;
  GaitState g = trot(0.1);
  std::array<bool, kNumLegs> c = contactOf(g);
  c[FR] = false;  // scheduled in stance, but the foot has not landed yet
  st.start(0.1);
  const GaitState out = st.apply(g, c, 0.1);
  EXPECT_FALSE(st.planted(FR));
  EXPECT_EQ(out.leg[FR].stance_progress, g.leg[FR].stance_progress) << "keeps the scheduler's state";
}

TEST(GaitStopper, DoneAfterSettleTime) {
  GaitStopper st;
  GaitState g;  // all legs scheduled in stance
  std::array<bool, kNumLegs> c;
  c.fill(true);
  st.start(0.0);
  double t = 0.0;
  const int n = static_cast<int>(st.params().settle_time / kDt);
  for (int i = 0; i < n; ++i) {
    st.apply(g, c, t);
    EXPECT_FALSE(st.done());
    t += kDt;
  }
  st.apply(g, c, t + kDt);
  EXPECT_TRUE(st.done());
}

TEST(GaitStopper, ContactLossRestartsSettling) {
  GaitStopper st;
  GaitState g;
  std::array<bool, kNumLegs> c;
  c.fill(true);
  st.start(0.0);
  double t = 0.0;
  for (int i = 0; i < 100; ++i, t += kDt) st.apply(g, c, t);  // 0.2 s settled
  c[RR] = false;
  st.apply(g, c, t);
  t += kDt;
  c[RR] = true;
  for (int i = 0; i < 100; ++i, t += kDt) {
    st.apply(g, c, t);
    EXPECT_FALSE(st.done()) << "settle time restarted after the contact loss";
  }
  EXPECT_TRUE(st.planted(RR)) << "a planted leg stays planted when its contact flickers";
}

TEST(GaitStopper, TimesOut) {
  GaitStopper st;
  st.start(1.0);
  EXPECT_FALSE(st.timedOut(1.0 + st.params().timeout - 0.01));
  EXPECT_TRUE(st.timedOut(1.0 + st.params().timeout));
}

TEST(GaitStopper, WalkComShiftRampsToZero) {
  GaitStopper st;
  GaitState g;
  g.com_shift = Vec3(0.05, -0.04, 0.0);
  std::array<bool, kNumLegs> c;
  c.fill(true);
  st.start(0.0);
  EXPECT_NEAR(st.apply(g, c, 0.0).com_shift.x(), 0.05, 1e-12);
  const double half = st.apply(g, c, st.params().com_ramp_time / 2).com_shift.x();
  EXPECT_GT(half, 0.0);
  EXPECT_LT(half, 0.05);
  EXPECT_NEAR(st.apply(g, c, st.params().com_ramp_time).com_shift.norm(), 0.0, 1e-12);
}

TEST(GaitStopper, CancelAndRestart) {
  GaitStopper st;
  GaitState g;
  std::array<bool, kNumLegs> c;
  c.fill(true);
  st.start(0.0);
  st.apply(g, c, 0.0);
  ASSERT_EQ(st.plantedCount(), 4);
  st.cancel();
  EXPECT_FALSE(st.active());
  st.start(5.0);
  EXPECT_EQ(st.plantedCount(), 0) << "a new stop starts with nothing planted";
  EXPECT_FALSE(st.done());
}

TEST(StopParams, ValidateRejectsBadValues) {
  EXPECT_EQ(StopParams().validate(), "");
  StopParams p;
  p.timeout = 0.2;  // below settle_time
  EXPECT_NE(p.validate(), "");
  p = StopParams();
  p.planted_progress = 1.0;
  EXPECT_NE(p.validate(), "");
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
