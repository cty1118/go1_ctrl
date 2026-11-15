// Owner: Member 3. Gait scheduler.
// PLACEHOLDER (by Godfred): every gait runs as a slow trot. Replace with the real scheduler.
#include "go1_ctrl/gait_scheduler.h"

#include <cmath>
#include <cstdlib>  // LOCAL TEST HACK (Member 5): getenv

namespace go1 {
void GaitScheduler::start(GaitType g, double t) {
  gait_ = g;
  t0_ = t;
}

GaitState GaitScheduler::update(double t) {
  // LOCAL TEST HACK (Member 5), DO NOT COMMIT: GO1_STANCE_ONLY=1 keeps all 4 feet in
  // stance, so the gait keys run the stance controller alone (impedance stand / push test).
  static const bool stance_only = std::getenv("GO1_STANCE_ONLY") != nullptr;
  if (stance_only) {
    GaitState g;
    g.period = 0.5;
    for (LegGait& l : g.leg) {
      l.contact = true;
      l.phase = 0.0;
      l.stance_progress = 0.0;
      l.swing_progress = 0.0;
    }
    return g;
  }

  const double T = 0.5, duty = 0.5;
  const double offset[kNumLegs] = {0.0, 0.5, 0.5, 0.0};  // FR+RL, then FL+RR
  GaitState g;
  g.period = T;
  for (int leg = 0; leg < kNumLegs; ++leg) {
    double ph = std::fmod((t - t0_) / T + offset[leg], 1.0);
    if (ph < 0) ph += 1.0;
    LegGait& l = g.leg[leg];
    l.phase = ph;
    l.contact = ph < duty;
    l.stance_progress = l.contact ? ph / duty : 0.0;
    l.swing_progress = l.contact ? 0.0 : (ph - duty) / (1.0 - duty);
  }
  return g;
}
}  // namespace go1
