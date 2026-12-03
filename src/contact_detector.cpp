// Owner: Member 6. Contact detection (see contact_detector.h).
#include "go1_ctrl/contact_detector.h"

#include <algorithm>
#include <cmath>

#include <ros/ros.h>

namespace go1 {

namespace {

const char* const kLeg[kNumLegs] = {"FR", "FL", "RR", "RL"};

// Edge of a phase: first or last 15 % of a stance or swing.
constexpr double kEdge = 0.15;
// Mid-stance window used by the sensor health check.
constexpr double kMidStart = 0.3, kMidEnd = 0.7;

bool finite(double x) { return std::isfinite(x); }

double lowPassAlpha(double cutoff_hz, double dt) {
  if (cutoff_hz <= 0.0) return 1.0;  // off
  return 1.0 - std::exp(-2.0 * M_PI * cutoff_hz * dt);
}

}  // namespace

std::string ContactParams::validate() const {
  const double all[] = {on_force, off_force, on_force_swing, swing_gate_start, swing_gate_end,
                        filter_hz, debounce_time, prob_force_width, prior_stance, prior_swing,
                        prior_edge, torque_filter_hz, fault_force, torque_on_force,
                        torque_off_force, noise_std, noise_bias, noise_scale, dropout_prob};
  for (double x : all)
    if (!finite(x)) return "all values must be finite";
  if (off_force < 0.0) return "off_force must be >= 0";
  if (on_force <= off_force) return "on_force must be greater than off_force";
  if (on_force_swing < on_force) return "on_force_swing must be >= on_force";
  if (swing_gate_start < 0.0 || swing_gate_end > 1.0 || swing_gate_start > swing_gate_end)
    return "need 0 <= swing_gate_start <= swing_gate_end <= 1";
  if (filter_hz < 0.0 || torque_filter_hz < 0.0) return "filter cutoffs must be >= 0";
  if (debounce_time < 0.0 || debounce_time > 0.05) return "debounce_time must be in [0, 0.05] s";
  if (prob_force_width <= 0.0) return "prob_force_width must be > 0";
  for (double pr : {prior_stance, prior_swing, prior_edge})
    if (pr <= 0.0 || pr >= 1.0) return "priors must be in (0, 1)";
  if (fault_force <= 0.0) return "fault_force must be > 0";
  if (fault_stances < 1) return "fault_stances must be >= 1";
  if (torque_on_force <= torque_off_force) return "torque_on_force must be > torque_off_force";
  if (noise_std < 0.0 || noise_scale <= 0.0 || dropout_prob < 0.0 || dropout_prob >= 1.0)
    return "need noise_std >= 0, noise_scale > 0, 0 <= dropout_prob < 1";
  return "";
}

ContactDetector::ContactDetector(const ContactParams& p) : p_(p) { reset(); }

void ContactDetector::loadParams(ros::NodeHandle& nh) {
  ContactParams p = p_;
  nh.param("contact/on_force", p.on_force, p.on_force);
  nh.param("contact/off_force", p.off_force, p.off_force);
  nh.param("contact/on_force_swing", p.on_force_swing, p.on_force_swing);
  nh.param("contact/swing_gate_start", p.swing_gate_start, p.swing_gate_start);
  nh.param("contact/swing_gate_end", p.swing_gate_end, p.swing_gate_end);
  nh.param("contact/filter_hz", p.filter_hz, p.filter_hz);
  nh.param("contact/debounce_time", p.debounce_time, p.debounce_time);
  nh.param("contact/prob_force_width", p.prob_force_width, p.prob_force_width);
  nh.param("contact/prior_stance", p.prior_stance, p.prior_stance);
  nh.param("contact/prior_swing", p.prior_swing, p.prior_swing);
  nh.param("contact/prior_edge", p.prior_edge, p.prior_edge);
  nh.param("contact/torque_filter_hz", p.torque_filter_hz, p.torque_filter_hz);
  nh.param("contact/fault_force", p.fault_force, p.fault_force);
  nh.param("contact/fault_stances", p.fault_stances, p.fault_stances);
  nh.param("contact/torque_fallback", p.torque_fallback, p.torque_fallback);
  nh.param("contact/torque_on_force", p.torque_on_force, p.torque_on_force);
  nh.param("contact/torque_off_force", p.torque_off_force, p.torque_off_force);
  nh.param("contact/test_noise/std", p.noise_std, p.noise_std);
  nh.param("contact/test_noise/bias", p.noise_bias, p.noise_bias);
  nh.param("contact/test_noise/scale", p.noise_scale, p.noise_scale);
  nh.param("contact/test_noise/dropout_prob", p.dropout_prob, p.dropout_prob);
  const std::string err = p.validate();
  if (!err.empty()) {
    ROS_ERROR("[contact] rejected contact/ parameters (%s), keeping the defaults", err.c_str());
  } else {
    p_ = p;
  }
  const std::string filter =
      p_.filter_hz > 0.0 ? std::to_string(static_cast<int>(p_.filter_hz)) + " Hz" : "off";
  ROS_INFO("[contact] on %.1f N (mid-swing %.1f N), off %.1f N | filter %s | debounce %.0f ms"
           " | health check %s, torque fallback %s",
           p_.on_force, p_.on_force_swing, p_.off_force, filter.c_str(), p_.debounce_time * 1e3,
           kin_ ? "on" : "off (no kinematics)", p_.torque_fallback ? "on" : "off");
  if (p_.testNoiseOn())
    ROS_WARN("[contact] TEST NOISE ON: std %.1f N, bias %.1f N, scale %.2f, dropout %.3f"
             " (simulation testing only)",
             p_.noise_std, p_.noise_bias, p_.noise_scale, p_.dropout_prob);
}

void ContactDetector::reset() {
  contact_.fill(false);
  pending_t_.fill(0.0);
  filt_.fill(0.0);
  force_.fill(0.0);
  torque_f_.fill(0.0);
  prob_.fill(0.5);
  mid_n_.fill(0);
  mid_bad_.fill(0);
  bad_stances_.fill(0);
  good_stances_.fill(0);
  was_stance_.fill(false);
  fault_.fill(false);
  t_prev_ = -1.0;
  sched_valid_ = false;
  sched_t_ = -1.0;
}

void ContactDetector::setSchedule(const GaitState& g, double t) {
  sched_ = g;
  sched_t_ = t;
}

double ContactDetector::readForce(int /*leg*/, double raw) {
  if (!p_.testNoiseOn()) return raw;
  std::uniform_real_distribution<double> u(0.0, 1.0);
  if (p_.dropout_prob > 0.0 && u(rng_) < p_.dropout_prob) return 0.0;
  double f = p_.noise_scale * raw + p_.noise_bias;
  if (p_.noise_std > 0.0) f += std::normal_distribution<double>(0.0, p_.noise_std)(rng_);
  return f;
}

// Sensor health check over the mid-stance samples of each scheduled stance. Returns the
// schedule prior P(contact) for this leg.
double ContactDetector::scheduleUpdate(int leg, double f_sensor) {
  if (!sched_valid_) return 0.5;
  const LegGait& lg = sched_.leg[leg];

  if (kin_) {
    if (lg.contact) {
      if (lg.stance_progress >= kMidStart && lg.stance_progress <= kMidEnd) {
        ++mid_n_[leg];
        // Bad sample: the sensor says unloaded, the joint torques say it carries weight.
        if (f_sensor < p_.off_force && torque_f_[leg] > p_.fault_force) ++mid_bad_[leg];
      }
    } else if (was_stance_[leg]) {
      // A stance just ended: judge it if enough mid-stance samples were seen.
      if (mid_n_[leg] >= 10) {
        const bool bad = mid_bad_[leg] * 2 > mid_n_[leg];
        if (bad) {
          ++bad_stances_[leg];
          good_stances_[leg] = 0;
        } else {
          ++good_stances_[leg];
          bad_stances_[leg] = 0;
        }
        if (!fault_[leg] && bad_stances_[leg] >= p_.fault_stances) {
          fault_[leg] = true;
          ROS_WARN("[contact] %s foot sensor looks FAULTY: ~0 N for %d stances while the joint"
                   " torques show %.0f N%s",
                   kLeg[leg], bad_stances_[leg], torque_f_[leg],
                   p_.torque_fallback && kin_ ? ". Using the torque estimate for this leg." : "");
        } else if (fault_[leg] && good_stances_[leg] >= p_.fault_stances) {
          fault_[leg] = false;
          ROS_WARN("[contact] %s foot sensor agrees with the joint torques again: using it",
                   kLeg[leg]);
        }
      }
      mid_n_[leg] = 0;
      mid_bad_[leg] = 0;
    }
  }
  was_stance_[leg] = lg.contact;

  const double prog = lg.contact ? lg.stance_progress : lg.swing_progress;
  const bool edge = prog < kEdge || prog > 1.0 - kEdge;
  if (edge) return p_.prior_edge;
  return lg.contact ? p_.prior_stance : p_.prior_swing;
}

std::array<bool, kNumLegs> ContactDetector::update(const RobotState& s) {
  // Control period from the controller time. After a gap (GAIT re-entered, first call) the
  // filters restart from the current values.
  bool restart = false;
  if (t_prev_ < 0.0 || !(s.t > t_prev_) || s.t - t_prev_ > 0.1) {
    restart = true;
    dt_ = 0.002;
  } else {
    dt_ = s.t - t_prev_;
  }
  t_prev_ = s.t;
  sched_valid_ = sched_t_ >= 0.0 && s.t - sched_t_ >= -1e-9 && s.t - sched_t_ <= 0.05;

  const double a_f = lowPassAlpha(p_.filter_hz, dt_);
  const double a_t = lowPassAlpha(p_.torque_filter_hz, dt_);
  const Mat3 R = (s.quat.coeffs().allFinite() && s.quat.norm() > 0.5)
                     ? s.quat.normalized().toRotationMatrix()
                     : Mat3::Identity();
  const double f_mid = 0.5 * (p_.on_force + p_.off_force);

  for (int leg = 0; leg < kNumLegs; ++leg) {
    // 1. sensor force (with optional test noise), 2. low-pass
    const double raw = readForce(leg, s.foot_force[leg]);
    filt_[leg] = (restart || !finite(filt_[leg])) ? raw : filt_[leg] + a_f * (raw - filt_[leg]);

    // Torque-based vertical force: F = (J^T)^-1 tau is the force of the foot on the ground,
    // in the body frame; minus that, in world axes, is the ground reaction force (z up).
    if (kin_) {
      const Vec3 q = s.legQ(leg);
      const Vec3 tau = s.tau.segment<3>(kJointsPerLeg * leg);
      double fz = 0.0;
      if (q.allFinite() && tau.allFinite()) {
        const Mat3 J = kin_->jacobian(leg, q);
        fz = -(R * J.transpose().colPivHouseholderQr().solve(tau)).z();
      }
      if (!finite(fz)) fz = 0.0;
      torque_f_[leg] = restart ? fz : torque_f_[leg] + a_t * (fz - torque_f_[leg]);
    }

    const double prior = scheduleUpdate(leg, filt_[leg]);

    // 3. thresholds: torque estimate for a faulty sensor, gated start threshold mid-swing
    const bool use_torque = kin_ && p_.torque_fallback && fault_[leg];
    double f, on, off;
    if (use_torque) {
      f = torque_f_[leg];
      on = p_.torque_on_force;
      off = p_.torque_off_force;
    } else {
      f = filt_[leg];
      off = p_.off_force;
      const LegGait& lg = sched_.leg[leg];
      const bool mid_swing = sched_valid_ && !lg.contact &&
                             lg.swing_progress >= p_.swing_gate_start &&
                             lg.swing_progress <= p_.swing_gate_end;
      on = mid_swing ? p_.on_force_swing : p_.on_force;
    }
    force_[leg] = f;
    const bool raw_state = contact_[leg] ? (f >= off) : (f > on);

    // 4. debounce
    if (raw_state != contact_[leg]) {
      pending_t_[leg] += dt_;
      if (pending_t_[leg] >= p_.debounce_time - 1e-9) {
        contact_[leg] = raw_state;
        pending_t_[leg] = 0.0;
      }
    } else {
      pending_t_[leg] = 0.0;
    }

    // 5. probability: logistic force evidence combined with the schedule prior
    const double mid = use_torque ? 0.5 * (on + off) : f_mid;
    const double z = std::max(-30.0, std::min(30.0, (f - mid) / p_.prob_force_width));
    const double pf = 1.0 / (1.0 + std::exp(-z));
    const double num = pf * prior;
    prob_[leg] = num / (num + (1.0 - pf) * (1.0 - prior));
  }
  return contact_;
}

}  // namespace go1
