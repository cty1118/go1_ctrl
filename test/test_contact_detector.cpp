// Owner: Member 6. Unit tests for ContactDetector (synthetic signals, no ROS master needed).
//   catkin_make run_tests_go1_ctrl_gtest_test_contact_detector
#include <gtest/gtest.h>

#include <cmath>

#include "go1_ctrl/contact_detector.h"
#include "go1_ctrl/estimator.h"  // defaultGo1Geometry()

using namespace go1;

namespace {

constexpr double kDt = 0.002;
const Vec3 kStandQ(0.0, 0.67, -1.3);

struct Sim {
  ContactDetector det;
  RobotState s;
  double t = 0.0;

  explicit Sim(const ContactParams& p = ContactParams()) : det(p) {
    for (int leg = 0; leg < kNumLegs; ++leg) s.q.segment<3>(3 * leg) = kStandQ;
  }

  // Same force on every leg; returns FR's contact flag.
  bool step(double force) {
    s.foot_force.setConstant(force);
    t += kDt;
    s.t = t;
    return det.update(s)[FR];
  }
  bool steps(double force, int n) {
    bool c = false;
    for (int i = 0; i < n; ++i) c = step(force);
    return c;
  }
  // Every leg scheduled in stance (contact) or swing at the given progress, for the next update.
  void schedule(bool contact, double progress) {
    GaitState g;
    for (LegGait& l : g.leg) {
      l.contact = contact;
      l.stance_progress = contact ? progress : 0.0;
      l.swing_progress = contact ? 0.0 : progress;
    }
    det.setSchedule(g, t + kDt);  // as main.cpp does: same cycle as the next update's time
  }
  // Joint torques that correspond to a vertical ground reaction force fz on every foot
  // (body level): tau = J^T F with F = -(0, 0, fz), the force of the foot on the ground.
  void torquesFor(double fz) {
    const Kinematics kin(defaultGo1Geometry());
    for (int leg = 0; leg < kNumLegs; ++leg)
      s.tau.segment<3>(3 * leg) = kin.jacobian(leg, kStandQ).transpose() * Vec3(0.0, 0.0, -fz);
  }
};

}  // namespace

TEST(ContactDetector, CleanStepWithDebounce) {
  Sim sim;
  EXPECT_FALSE(sim.steps(0.0, 10));
  EXPECT_FALSE(sim.step(30.0));  // first cycle above on_force: pending (debounce 4 ms)
  EXPECT_TRUE(sim.step(30.0));   // second cycle: reported
}

TEST(ContactDetector, NoDebounceSwitchesAtOnce) {
  ContactParams p;
  p.debounce_time = 0.0;
  Sim sim(p);
  sim.steps(0.0, 5);
  EXPECT_TRUE(sim.step(30.0));
}

TEST(ContactDetector, Hysteresis) {
  Sim sim;
  sim.steps(0.0, 5);
  ASSERT_TRUE(sim.steps(30.0, 3));
  EXPECT_TRUE(sim.steps(10.0, 20));  // between off (5) and on (15): stays in contact
  EXPECT_FALSE(sim.steps(2.0, 3));   // below off_force: released after the debounce
  EXPECT_FALSE(sim.steps(10.0, 20)); // between the thresholds again: stays released
}

TEST(ContactDetector, SingleCycleSpikeIgnored) {
  Sim sim;
  sim.steps(0.0, 5);
  EXPECT_FALSE(sim.step(200.0));
  EXPECT_FALSE(sim.steps(0.0, 5));
}

TEST(ContactDetector, MidSwingNeedsMoreForce) {
  Sim sim;
  sim.steps(0.0, 5);
  for (int i = 0; i < 10; ++i) {
    sim.schedule(false, 0.4);  // middle of the swing
    EXPECT_FALSE(sim.step(25.0)) << "25 N is below on_force_swing (40 N) mid-swing";
  }
  bool c = false;
  for (int i = 0; i < 3; ++i) {
    sim.schedule(false, 0.4);
    c = sim.step(45.0);
  }
  EXPECT_TRUE(c) << "a real stumble (45 N) is still detected mid-swing";
}

TEST(ContactDetector, NearTouchdownNormalThreshold) {
  Sim sim;
  sim.steps(0.0, 5);
  bool c = false;
  for (int i = 0; i < 3; ++i) {
    sim.schedule(false, 0.9);  // end of the swing: early touchdown is plausible
    c = sim.step(25.0);
  }
  EXPECT_TRUE(c);
}

TEST(ContactDetector, UnloadedStanceFootReportsNoContact) {
  // The schedule never forces contact: the estimator and the Walk support check need the truth.
  Sim sim;
  sim.steps(30.0, 5);
  bool c = true;
  for (int i = 0; i < 5; ++i) {
    sim.schedule(true, 0.5);
    c = sim.step(0.0);
  }
  EXPECT_FALSE(c);
}

TEST(ContactDetector, StaleScheduleIgnored) {
  Sim sim;
  sim.steps(0.0, 5);
  sim.schedule(false, 0.4);
  sim.steps(0.0, 50);                // 0.1 s later the schedule is stale
  EXPECT_TRUE(sim.steps(25.0, 3));  // so no mid-swing gating any more
}

TEST(ContactDetector, ProbabilityCombinesForceAndSchedule) {
  Sim stance, swing;
  stance.schedule(true, 0.5);
  stance.step(10.0);  // exactly between the thresholds: force evidence 0.5
  swing.schedule(false, 0.4);
  swing.step(10.0);
  EXPECT_GT(stance.det.probability(FR), 0.8);
  EXPECT_LT(swing.det.probability(FR), 0.2);

  Sim loaded;
  loaded.schedule(false, 0.4);
  loaded.step(60.0);  // strong force wins over the swing prior
  EXPECT_GT(loaded.det.probability(FR), 0.95);
  for (int leg = 0; leg < kNumLegs; ++leg) {
    EXPECT_GE(loaded.det.probability(leg), 0.0);
    EXPECT_LE(loaded.det.probability(leg), 1.0);
  }
}

TEST(ContactDetector, FilterRemovesChatter) {
  ContactParams p;
  p.filter_hz = 20.0;
  p.off_force = 15.0;
  p.on_force = 25.0;
  Sim sim(p);
  sim.steps(40.0, 100);  // settle in contact
  int flips = 0;
  bool prev = sim.step(40.0);
  for (int i = 0; i < 500; ++i) {
    const bool c = sim.step(i % 2 ? 60.0 : 20.0);  // 40 N mean, +-20 N alternating noise
    flips += c != prev;
    prev = c;
  }
  EXPECT_EQ(flips, 0);
  EXPECT_TRUE(prev);
}

TEST(ContactDetector, NoTestNoiseByDefault) {
  Sim sim;
  sim.step(33.3);
  EXPECT_DOUBLE_EQ(sim.det.force(FR), 33.3);
}

TEST(ContactDetector, TestNoiseChangesForce) {
  ContactParams p;
  p.noise_bias = 10.0;
  p.noise_scale = 2.0;
  Sim sim(p);
  sim.step(20.0);
  EXPECT_DOUBLE_EQ(sim.det.force(FR), 50.0);
}

TEST(ContactDetector, DeadSensorDetectedAndTorqueFallback) {
  Sim sim;
  sim.det.setKinematics(Kinematics(defaultGo1Geometry()));
  ASSERT_FALSE(sim.det.sensorFault(FR));

  // Stance (0.25 s) with the robot's weight on the feet according to the joint torques, but
  // a dead sensor (0 N); then a swing (0.2 s) with no load.
  auto cycle = [&sim](double sensor_in_stance) {
    bool contact_mid_stance = false;
    for (int i = 0; i < 125; ++i) {
      sim.torquesFor(80.0);
      sim.schedule(true, i / 125.0);
      const bool c = sim.step(sensor_in_stance);
      if (i == 90) contact_mid_stance = c;
    }
    for (int i = 0; i < 100; ++i) {
      sim.torquesFor(0.0);
      sim.schedule(false, i / 100.0);
      sim.step(0.0);
    }
    return contact_mid_stance;
  };

  EXPECT_FALSE(cycle(0.0));
  EXPECT_FALSE(cycle(0.0));
  EXPECT_FALSE(sim.det.sensorFault(FR)) << "two bad stances: not yet (fault_stances = 3)";
  cycle(0.0);
  EXPECT_TRUE(sim.det.sensorFault(FR));
  EXPECT_TRUE(cycle(0.0)) << "with the fallback the torque estimate gives contact";

  // Sensor works again: recovers after 3 good stances.
  cycle(80.0);
  cycle(80.0);
  cycle(80.0);
  EXPECT_FALSE(sim.det.sensorFault(FR));
}

TEST(ContactDetector, NoFaultWithoutKinematics) {
  Sim sim;  // no setKinematics: no torque estimate, no health check
  for (int k = 0; k < 5; ++k) {
    for (int i = 0; i < 125; ++i) {
      sim.schedule(true, i / 125.0);
      sim.step(0.0);
    }
    for (int i = 0; i < 100; ++i) {
      sim.schedule(false, i / 100.0);
      sim.step(0.0);
    }
  }
  EXPECT_FALSE(sim.det.sensorFault(FR));
}

TEST(ContactParams, ValidateRejectsBadValues) {
  EXPECT_EQ(ContactParams().validate(), "");
  ContactParams p;
  p.off_force = 20.0;  // above on_force
  EXPECT_NE(p.validate(), "");
  p = ContactParams();
  p.on_force_swing = 10.0;  // below on_force
  EXPECT_NE(p.validate(), "");
  p = ContactParams();
  p.prior_stance = 1.0;
  EXPECT_NE(p.validate(), "");
  p = ContactParams();
  p.debounce_time = 0.2;
  EXPECT_NE(p.validate(), "");
  p = ContactParams();
  p.dropout_prob = 1.0;
  EXPECT_NE(p.validate(), "");
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
