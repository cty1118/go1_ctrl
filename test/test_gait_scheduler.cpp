// Owner: Member 6 (tests for Member 3's GaitScheduler, Walk fix). No ROS master needed.
//   catkin_make run_tests_go1_ctrl_gtest_test_gait_scheduler
#include <gtest/gtest.h>

#include <cmath>

#include "go1_ctrl/gait_scheduler.h"

using namespace go1;

namespace {

constexpr double kDt = 0.002;

// Feet at the corners of a 0.38 x 0.26 m rectangle, body 0.3 m above the centre.
WalkFeedback flatFeedback(double t, const Vec3& com) {
  WalkFeedback f;
  f.feet[FR] = Vec3(0.19, -0.13, 0.0);
  f.feet[FL] = Vec3(0.19, 0.13, 0.0);
  f.feet[RR] = Vec3(-0.19, -0.13, 0.0);
  f.feet[RL] = Vec3(-0.19, 0.13, 0.0);
  f.com = com;
  f.contact = {{true, true, true, true}};
  f.stamp = t;
  return f;
}

// Signed distance of p inside the triangle of the feet other than `leg` (negative = outside).
double insideBy(const WalkFeedback& f, int leg, const Vec3& p) {
  Vec3 v[3];
  int n = 0;
  for (int i = 0; i < kNumLegs; ++i)
    if (i != leg) v[n++] = f.feet[i];
  const auto cross = [](const Vec3& a, const Vec3& b) { return a.x() * b.y() - a.y() * b.x(); };
  const double area = cross(v[1] - v[0], v[2] - v[0]);
  double d = 1e9;
  for (int j = 0; j < 3; ++j) {
    const Vec3 e = v[(j + 1) % 3] - v[j];
    d = std::min(d, (area > 0 ? 1 : -1) * cross(e, p - v[j]) / std::hypot(e.x(), e.y()));
  }
  return d;
}

int swingLeg(const GaitState& g) {
  for (int i = 0; i < kNumLegs; ++i)
    if (!g.leg[i].contact) return i;
  return -1;
}

}  // namespace

TEST(GaitSchedulerWalk, WithoutSupportWaitRunsOnItsTiming) {
  GaitScheduler s;
  s.setGroundWalk(false);
  s.start(GaitType::WALK, 0.0);
  const double T = s.parameters().period;
  int liftoffs[kNumLegs] = {0, 0, 0, 0};
  GaitState prev = s.update(0.0);
  for (double t = kDt; t <= T + 1e-9; t += kDt) {
    const GaitState g = s.update(t);
    EXPECT_FALSE(s.walkBlocked());
    EXPECT_EQ(g.com_shift.norm(), 0.0);
    for (int i = 0; i < kNumLegs; ++i) liftoffs[i] += prev.leg[i].contact && !g.leg[i].contact;
    EXPECT_LE(4 - (g.leg[0].contact + g.leg[1].contact + g.leg[2].contact + g.leg[3].contact), 1)
        << "a walk never has two legs in the air";
    prev = g;
  }
  for (int i = 0; i < kNumLegs; ++i) EXPECT_EQ(liftoffs[i], 1) << "leg " << i;
}

TEST(GaitSchedulerWalk, SwayIsSidewaysAndKeepsTheCoMInside) {
  GaitScheduler s;  // ground_walk on by default
  s.start(GaitType::WALK, 0.0);
  Vec3 com(0.0, 0.0, 0.3);
  int checked = 0;
  for (double t = 0.0; t < 3.2; t += kDt) {
    s.setWalkFeedback(flatFeedback(t, com));
    const GaitState g = s.update(t);
    EXPECT_NEAR(g.com_shift.x(), 0.0, 1e-12) << "no forward / backward pull";
    com += g.com_shift;  // perfect tracking of the CoM target
    const int leg = swingLeg(g);
    if (leg >= 0) {
      EXPECT_GE(insideBy(flatFeedback(t, com), leg, com), 0.02 - 1e-9) << "t " << t;
      ++checked;
    }
  }
  EXPECT_GT(checked, 100) << "the legs did swing";
}

TEST(GaitSchedulerWalk, LiftoffWaitsForTheOtherFeet) {
  GaitScheduler s;
  s.start(GaitType::WALK, 0.0);
  Vec3 com(0.0, 0.0, 0.3);
  for (double t = 0.0; t < 1.0; t += kDt) {
    WalkFeedback f = flatFeedback(t, com);
    f.contact[FR] = false;  // FR has not landed: nobody else may lift
    s.setWalkFeedback(f);
    const GaitState g = s.update(t);
    com += g.com_shift;
    for (int i = 0; i < kNumLegs; ++i)
      if (i != FR) ASSERT_TRUE(g.leg[i].contact) << "leg " << i << " lifted at t " << t;
  }
  EXPECT_TRUE(s.walkBlocked());
}

TEST(GaitSchedulerWalk, ContactLossMidSwingDoesNotFreezeTheSwing) {
  // Before the fix, a support foot losing contact for a moment froze the whole cycle, even
  // in the middle of a swing (the swing foot stayed pressed into the ground; fall in the sim).
  GaitScheduler s;
  s.start(GaitType::WALK, 0.0);
  Vec3 com(0.0, 0.0, 0.3);
  double t = 0.0;
  GaitState g;
  int leg = -1;
  for (; t < 2.0 && leg < 0; t += kDt) {  // run until a leg is in the air
    s.setWalkFeedback(flatFeedback(t, com));
    g = s.update(t);
    com += g.com_shift;
    leg = swingLeg(g);
  }
  ASSERT_GE(leg, 0);
  const int other = (leg + 1) % kNumLegs;
  bool landed = false;
  for (int i = 0; i < 500 && !landed; ++i, t += kDt) {
    WalkFeedback f = flatFeedback(t, com);
    f.contact[other] = false;  // a support foot unloads during the swing
    s.setWalkFeedback(f);
    g = s.update(t);
    com += g.com_shift;
    landed = g.leg[leg].contact;
  }
  EXPECT_TRUE(landed) << "the swing finished although another foot lost contact";
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
