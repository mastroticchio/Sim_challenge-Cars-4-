// ########################### Header Includes ###########################
#include "control/racing_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace control {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kGeomSpan = 1.0;         // [m] half baseline for heading / curvature
constexpr double kBrakeDeadband = 300.0;  // [N] ~0.4 m/s^2 between pedal and brakes

// v4.4: closed-form wrap (the old while-loops never terminated on +-Inf).
double WrapAngle(double a) {
  if (!std::isfinite(a)) return 0.0;
  return std::remainder(a, 2.0 * kPi);
}

// Engine map T_e(pedal, rpm) [Nm] identified on Yas Marina car (19/11/2026)
constexpr int kNp = 7, kNn = 23;
constexpr double kPedal[kNp] = {0.0, 0.30, 0.40, 0.50, 0.60, 0.75, 1.00};
constexpr double kRpm0 = 2500.0, kRpmStep = 250.0;  // 2500 .. 8000 rpm
constexpr double kTorque[kNn][kNp] = {
    {-22.4, 89.2, 94.0, 119.2, 132.2, 146.1, 153.8},  // 2500
    {-27.4, 80.3, 94.0, 120.2, 132.2, 146.1, 167.4},  // 2750
    {-32.5, 67.7, 91.2, 123.1, 142.9, 160.7, 198.6},  // 3000
    {-33.7, 60.7, 89.2, 127.0, 157.2, 186.2, 245.8},  // 3250
    {-34.5, 54.4, 89.0, 135.1, 175.5, 216.6, 308.6},  // 3500
    {-34.0, 49.8, 89.9, 144.7, 193.4, 245.8, 376.9},  // 3750
    {-33.2, 44.6, 88.4, 150.6, 206.2, 268.5, 421.9},  // 4000
    {-32.1, 41.9, 89.8, 155.1, 216.1, 284.6, 448.1},  // 4250
    {-31.1, 39.7, 94.1, 165.7, 231.9, 302.1, 468.3},  // 4500
    {-30.4, 35.7, 95.9, 180.6, 251.9, 323.9, 485.5},  // 4750
    {-31.2, 35.7, 95.1, 191.3, 267.3, 343.9, 502.7},  // 5000
    {-31.1, 35.7, 97.5, 198.7, 278.3, 359.2, 520.0},  // 5250
    {-30.6, 35.7, 102.8, 206.9, 288.2, 372.4, 537.2},  // 5500
    {-30.3, 35.7, 107.5, 216.6, 297.8, 385.2, 532.0},  // 5750
    {-30.1, 35.7, 112.2, 224.0, 304.1, 395.2, 525.9},  // 6000
    {-30.1, 35.7, 117.3, 230.6, 310.0, 403.0, 522.6},  // 6250
    {-30.1, 35.7, 118.2, 236.4, 315.2, 409.1, 520.6},  // 6500
    {-30.1, 35.7, 122.7, 240.4, 319.0, 413.3, 518.7},  // 6750
    {-30.1, 35.7, 122.7, 243.8, 322.2, 416.2, 516.8},  // 7000
    {-30.1, 35.7, 122.7, 247.9, 326.6, 420.5, 517.1},  // 7250
    {-30.1, 35.7, 122.7, 252.4, 331.3, 426.0, 518.0},  // 7500
    {-30.1, 35.7, 122.7, 256.9, 336.0, 431.1, 518.8},  // 7750
    {-30.1, 35.7, 122.7, 260.3, 338.6, 431.1, 518.8},  // 8000
};

void TorqueRow(double rpm, double out[kNp]) {
  if (!std::isfinite(rpm)) rpm = kRpm0;
  const double r = std::clamp((rpm - kRpm0) / kRpmStep, 0.0, double(kNn - 1));
  const int i0 = std::min(int(r), kNn - 2);
  const double w = r - i0;
  for (int j = 0; j < kNp; ++j) out[j] = (1.0 - w) * kTorque[i0][j] + w * kTorque[i0 + 1][j];
}

}  // namespace

// =============================================================================================
//                                       ENGINE MAP
// =============================================================================================
double RacingController::EngineTorque(double pedal, double rpm) {
  double row[kNp];
  TorqueRow(rpm, row);
  pedal = std::clamp(pedal, 0.0, 1.0);
  for (int j = 0; j < kNp - 1; ++j) {
    if (pedal <= kPedal[j + 1]) {
      const double w = (pedal - kPedal[j]) / (kPedal[j + 1] - kPedal[j]);
      return (1.0 - w) * row[j] + w * row[j + 1];
    }
  }
  return row[kNp - 1];
}

double RacingController::PedalForTorque(double T, double rpm) {
  // v4.4: a non-finite torque request used to fall through every comparison and return full throttle.
  if (!std::isfinite(T)) return 0.0;
  double row[kNp];
  TorqueRow(rpm, row);
  if (T <= row[0]) return 0.0;
  for (int j = 0; j < kNp - 1; ++j) {
    if (T <= row[j + 1]) {
      const double w = (T - row[j]) / std::max(row[j + 1] - row[j], 1e-6);
      return kPedal[j] + w * (kPedal[j + 1] - kPedal[j]);
    }
  }
  return 1.0;
}

// =============================================================================================
//                        COUPLED TWO-AXLE PACEJKA VEHICLE LIMITS
// =============================================================================================
double RacingController::AyMax(const ControllerParams& p, const VehicleModel& vm, double v) {
  const double Fz0f = vm.m * vm.g * vm.b / vm.L;
  const double Fz0r = vm.m * vm.g * vm.a / vm.L;
  const double Fzf = Fz0f + 0.5 * vm.rho * vm.ClfA * v * v;
  const double Fzr = Fz0r + 0.5 * vm.rho * vm.ClrA * v * v;
  // True telemetry-identified axle-level peak mu (includes roll load transfer sensitivity)
  const double muf = std::max(vm.df0 + vm.df1 * (Fzf - Fz0f) / Fz0f, 0.70);
  const double mur = std::max(vm.dr0 + vm.dr1 * (Fzr - Fz0r) / Fzr, 0.70);
  (void)mur;
  const double mur_exact = std::max(vm.dr0 + vm.dr1 * (Fzr - Fz0r) / Fz0r, 0.70);
  const double ay_f = muf * Fzf * vm.L / (vm.b * vm.m);
  const double ay_r = mur_exact * Fzr * vm.L / (vm.a * vm.m);
  return p.grip_scale * std::min(ay_f, ay_r);
}

double RacingController::AxBrakeMax(const ControllerParams& p, const VehicleModel& vm, double v) {
  const double Fz0f = vm.m * vm.g * vm.b / vm.L;
  const double Fz0r = vm.m * vm.g * vm.a / vm.L;
  // Straight-line warm carbon-ceramic disc cap (1.18x cold nominal: proven 0% track limits in v4.1)
  const double brake_f_cap = 2.0 * (1.18 * vm.K_brake_f) * 1e5 * p.brake_front_max / vm.Rw_f;
  const double brake_r_cap = 2.0 * (1.18 * vm.K_brake_r) * 1e5 * p.brake_rear_max / vm.Rw;
  double ax_dec = 14.0;
  for (int it = 0; it < 3; ++it) {
    const double Fzf = Fz0f + 0.5 * vm.rho * vm.ClfA * v * v + vm.m * ax_dec * vm.h / vm.L;
    const double Fzr = std::max(Fz0r + 0.5 * vm.rho * vm.ClrA * v * v - vm.m * ax_dec * vm.h / vm.L, 500.0);
    const double muf = std::max(vm.mu0_f * (1.0 + vm.mu1_f * (Fzf - Fz0f) / Fz0f), 0.5);
    const double mur = std::max(vm.mu0_r * (1.0 + vm.mu1_r * (Fzr - Fz0r) / Fz0r), 0.5);
    const double Ff = std::min(p.brake_grip_scale * muf * Fzf, brake_f_cap);
    const double Fr = std::min(p.brake_grip_scale * mur * Fzr, brake_r_cap);
    ax_dec = (Ff + Fr + vm.c2 * v * v) / vm.m;
  }
  return ax_dec;
}

double RacingController::AxBrakeTrailMax(const ControllerParams& p, const VehicleModel& vm, double v,
                                         double kappa_abs) {
  const double ax_straight = AxBrakeMax(p, vm, v);
  // v4.4: the hard switch at kappa = 1e-4 (straight model with 1.18x warm cap vs trail model with 1.00x caps
  // and 0.85 rear factor) made the backward pass jump by ~10% along nominal straights on resampling noise.
  // Now the two models are blended on the lateral demand: w = 0 on a straight (pure AxBrakeMax), w = 1 for
  // ay_req >= 4 m/s^2 (original trail-braking model, unchanged in every real corner).
  const double ay_req = v * v * kappa_abs;
  const double w_lat = std::clamp(ay_req / 4.0, 0.0, 1.0);
  if (w_lat <= 1e-6) return ax_straight;

  const double Fz0f = vm.m * vm.g * vm.b / vm.L;
  const double Fz0r = vm.m * vm.g * vm.a / vm.L;
  const double brake_f_cap = 2.0 * vm.K_brake_f * 1e5 * p.brake_front_max / vm.Rw_f;
  const double brake_r_cap = 2.0 * vm.K_brake_r * 1e5 * p.brake_rear_max / vm.Rw;
  const double Fyf_req = vm.m * ay_req * vm.b / vm.L;
  const double Fyr_req = vm.m * ay_req * vm.a / vm.L;

  // Bisection for maximum deceleration a_dec that keeps the unloaded rear axle & front axle inside their friction ellipses
  double lo = 0.0, hi = ax_straight;
  for (int it = 0; it < 7; ++it) {
    const double mid = 0.5 * (lo + hi);
    const double dFz = vm.m * mid * vm.h / vm.L;
    const double Fzf = Fz0f + 0.5 * vm.rho * vm.ClfA * v * v + dFz;
    const double Fzr = std::max(Fz0r + 0.5 * vm.rho * vm.ClrA * v * v - dFz, 500.0);
    const double muf_lat = p.grip_scale * std::max(vm.df0 + vm.df1 * (Fzf - Fz0f) / Fz0f, 0.70);
    const double mur_lat = p.grip_scale * std::max(vm.dr0 + vm.dr1 * (Fzr - Fz0r) / Fz0r, 0.70);

    const double rf = Fyf_req / std::max(muf_lat * Fzf, 1.0);
    const double rr = Fyr_req / std::max(mur_lat * Fzr, 1.0);
    if (rf >= 0.96 || rr >= 0.94) {
      hi = mid;
      continue;
    }
    const double muf_lon = std::max(vm.mu0_f * (1.0 + vm.mu1_f * (Fzf - Fz0f) / Fz0f), 0.5);
    const double mur_lon = std::max(vm.mu0_r * (1.0 + vm.mu1_r * (Fzr - Fz0r) / Fz0r), 0.5);
    const double Fxf = std::min(p.brake_grip_scale * muf_lon * Fzf * std::sqrt(1.0 - rf * rf), brake_f_cap);
    const double Fxr = std::min(p.brake_grip_scale * mur_lon * Fzr * std::sqrt(1.0 - rr * rr) * 0.85, brake_r_cap);
    const double a_avail = (Fxf + Fxr + vm.c2 * v * v) / vm.m;
    if (a_avail >= mid) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  const double ax_trail = std::max(lo, 0.5);
  return (1.0 - w_lat) * ax_straight + w_lat * ax_trail;
}

double RacingController::AxDriveMax(const ControllerParams& p, const VehicleModel& vm, double v) {
  const double Fz0r = vm.m * vm.g * vm.a / vm.L;
  double engine = 0.0;
  for (double G : vm.G) {
    const double rpm = v * G / vm.Rw * 30.0 / kPi;
    if (rpm > 7950.0) continue;
    engine = std::max(engine, EngineTorque(1.0, std::max(rpm, 2500.0)) * G / vm.Rw);
  }
  double ax_est = 0.0;
  for (int it = 0; it < 3; ++it) {
    const double Fzr = Fz0r + 0.5 * vm.rho * vm.ClrA * v * v + vm.m * ax_est * vm.h / vm.L;
    const double mur = std::max(vm.dr0 + vm.dr1 * (Fzr - Fz0r) / Fz0r, 0.70);
    const double traction = p.traction_scale * mur * Fzr;
    ax_est = std::max((std::min(traction, engine) - vm.c2 * v * v) / vm.m, 0.0);
  }
  return ax_est;
}

// =============================================================================================
//                             TRACK, BORDERS, AND SPEED PROFILE
// =============================================================================================
std::size_t RacingController::Wrap(long i) const {
  const long n = static_cast<long>(x_.size());
  if (n == 0) return 0;
  return static_cast<std::size_t>(((i % n) + n) % n);
}

double RacingController::Interp(const std::vector<double>& f, double s) const {
  if (f.empty()) return 0.0;
  // v4.4: NaN/Inf abscissa or missing track would make the size_t cast below UB
  if (!std::isfinite(s) || !(length_ > 0.0) || f.size() != x_.size()) return f[0];
  s = std::fmod(s, length_);
  if (s < 0) s += length_;
  const double r = s / ds_;
  const std::size_t i0 = static_cast<std::size_t>(r) % f.size();
  const double w = r - std::floor(r);
  return (1.0 - w) * f[i0] + w * f[Wrap(static_cast<long>(i0) + 1)];
}

void RacingController::ResetIlcLapStats() {
  const std::size_t nb = ilc_scale_.size();
  ilc_max_ar_.assign(nb, 0.0);
  ilc_max_af_.assign(nb, 0.0);
  ilc_max_ey_.assign(nb, 0.0);
  ilc_max_sbf_.assign(nb, 0.0);
  ilc_offtrack_.assign(nb, 0);
  ilc_visited_.assign(nb, 0);
}

void RacingController::UpdateIlcOnLapComplete() {
  const std::size_t nb = ilc_scale_.size();
  if (nb < 5) return;
  std::size_t visited = 0;
  for (uint8_t v : ilc_visited_) visited += (v != 0);
  if (visited < static_cast<std::size_t>(0.80 * static_cast<double>(nb))) {
    ResetIlcLapStats();
    return;
  }
  ++ilc_lap_count_;
  if (params.ilc_enable) {
    // v4.4: preallocated buffer (no heap allocation in the control thread at the lap boundary)
    if (ilc_next_buf_.size() != nb) ilc_next_buf_.resize(nb);
    std::vector<double>& next_scale = ilc_next_buf_;
    std::copy(ilc_scale_.begin(), ilc_scale_.end(), next_scale.begin());
    for (std::size_t b = 0; b < nb; ++b) {
      // Evaluate max over [b, b+1] (20 m downstream) so braking/entry adapts ahead of corner apex
      const std::size_t b1 = (b + 1) % nb;
      const double ar  = std::max(ilc_max_ar_[b],  ilc_max_ar_[b1]);
      const double af  = std::max(ilc_max_af_[b],  ilc_max_af_[b1]);
      const double ey  = std::max(ilc_max_ey_[b],  ilc_max_ey_[b1]);
      const double sbf = std::max(ilc_max_sbf_[b], ilc_max_sbf_[b1]);
      const bool off   = (ilc_offtrack_[b] != 0) || (ilc_offtrack_[b1] != 0);

      const bool both_visited = (ilc_visited_[b] != 0) && (ilc_visited_[b1] != 0);
      double delta = 0.0;
      if (off || ar > 0.105 || ey > 1.15) {
        delta = -1.5 * params.ilc_step_down;
      } else if (ar > 0.090 || ey > 0.90) {
        delta = -params.ilc_step_down;
      } else if (both_visited && ar < 0.078 && af < 0.135 && ey < 0.72 && sbf < 0.18) {
        const double m_ar = std::clamp((0.078 - ar) / 0.042, 0.25, 1.0);
        delta = +params.ilc_step_up * m_ar;
      }
      next_scale[b] = std::clamp(ilc_scale_[b] + delta, 0.85, params.ilc_max_scale);
    }
    // Conservative circular [0.25, 0.50, 0.25] spatial smoothing: never pull a near-limit corner bin upward
    for (std::size_t b = 0; b < nb; ++b) {
      const std::size_t bm = (b + nb - 1) % nb;
      const std::size_t bp = (b + 1) % nb;
      const double sm = 0.25 * next_scale[bm] + 0.50 * next_scale[b] + 0.25 * next_scale[bp];
      ilc_scale_[b] = std::clamp(std::min(sm, next_scale[b] + 0.004), 0.85, params.ilc_max_scale);
    }
    LaunchAsyncProfileRebuild();
  }
  ResetIlcLapStats();
}

RacingController::~RacingController() {
  if (profile_worker_.joinable()) {
    profile_worker_.join();
  }
}

void RacingController::ResetStates() {
  mpc_.Reset();
  int_lat_ = 0.0;
  int_lon_ = 0.0;
  tc_int_ = 0.0;
  abs_int_.fill(0.0);
  prev_slip_b_.fill(0.0);
  bias_adapt_ = 0.0;
  prev_beta_ = 0.0;
  beta_dot_filt_ = 0.0;
  ay_filt_ = 0.0;
  prev_rpm_ = 0.0;
  rpm_dot_filt_ = 0.0;
  brake_eff_ = 1.0;
  rw_f_est_ = veh.Rw_f;
  rw_f_init_ = false;
  rw_r_est_ = 0.3095;
  rw_r_init_ = false;
  last_pedal_cmd_ = 0.0;
  last_valid_steer_ = 0.0;
  last_valid_vx_ = 0.0;
  last_valid_rpm_ = 0.0;
  last_valid_gear_ = 1;
  since_shift_ = 1e3;
  gear_cmd_ = 0;
  have_prev_ = false;
  prev_t_sim_ = 0.0;
  prev_s_ = -1.0;
  localised_ = false;
  ilc_lap_count_ = 0;
  if (!ilc_scale_.empty()) {
    // v4.4: the active profile was built with the learned scale; resetting ilc_scale_ alone left v_prof_
    // up to 12% faster than the new ILC baseline. Rebuild (asynchronously) when the scale was non-trivial.
    // v4.4.2: reset to the start-up baseline (ilc_init_, e.g. the best lap of a previous run), not to 1.0.
    const bool use_init = (ilc_init_.size() == ilc_scale_.size());
    bool changed = false;
    for (std::size_t b = 0; b < ilc_scale_.size(); ++b) {
      const double base = use_init ? ilc_init_[b] : 1.0;
      changed = changed || std::abs(ilc_scale_[b] - base) > 1e-9;
      ilc_scale_[b] = base;
    }
    const bool learned = changed;
    ResetIlcLapStats();
    if (learned) RequestProfileRebuild();
  }
}

void RacingController::LoadTrack(const std::vector<double>& x, const std::vector<double>& y,
                                 const std::vector<double>& v) {
  if (x.size() < 10 || x.size() != y.size() || x.size() != v.size())
    throw std::runtime_error("RacingController: bad racing line (need >= 10 points and equal X/Y/V row sizes, got " +
                             std::to_string(x.size()) + "/" + std::to_string(y.size()) + "/" +
                             std::to_string(v.size()) + ")");
  for (std::size_t i = 0; i < x.size(); ++i) {
    if (!std::isfinite(x[i]) || !std::isfinite(y[i]) || !std::isfinite(v[i]))
      throw std::runtime_error("RacingController: non-finite racing line value at column " + std::to_string(i));
  }
  // The worker reads the track arrays: never rewrite them while it runs.
  if (profile_worker_.joinable()) profile_worker_.join();
  profile_busy_.store(false, std::memory_order_release);
  profile_ready_.store(false, std::memory_order_release);

  const std::size_t n_raw = x.size();
  std::vector<double> s_raw(n_raw + 1, 0.0);
  for (std::size_t i = 1; i <= n_raw; ++i) {
    const std::size_t j = i % n_raw;
    s_raw[i] = s_raw[i - 1] + std::hypot(x[j] - x[i - 1], y[j] - y[i - 1]);
  }
  const double len = s_raw.back();
  constexpr double kNominalDs = 0.5;
  if (!(len > 10.0 * kNominalDs)) throw std::runtime_error("RacingController: racing line too short / degenerate");

  length_ = len;
  const std::size_t n = static_cast<std::size_t>(std::floor(length_ / kNominalDs));
  ds_ = length_ / static_cast<double>(n);
  x_.assign(n, 0); y_.assign(n, 0); v_csv_.assign(n, 0); s_.assign(n, 0);
  std::size_t k = 0;
  for (std::size_t i = 0; i < n; ++i) {
    const double si = i * ds_;
    while (k + 1 < s_raw.size() - 1 && s_raw[k + 1] < si) ++k;
    const double w = (si - s_raw[k]) / std::max(s_raw[k + 1] - s_raw[k], 1e-9);
    const std::size_t k1 = (k + 1) % n_raw;
    x_[i] = (1.0 - w) * x[k] + w * x[k1];
    y_[i] = (1.0 - w) * y[k] + w * y[k1];
    v_csv_[i] = (1.0 - w) * v[k] + w * v[k1];
    s_[i] = si;
  }

  const long span = std::max(1L, std::lround(kGeomSpan / ds_));
  psi_.assign(n, 0); kappa_.assign(n, 0); kappa_tight_.assign(n, 0);
  for (std::size_t i = 0; i < n; ++i) {
    const std::size_t ip = Wrap(long(i) + span), im = Wrap(long(i) - span);
    psi_[i] = std::atan2(y_[ip] - y_[im], x_[ip] - x_[im]);
  }
  std::vector<double> kraw(n);
  for (std::size_t i = 0; i < n; ++i) {
    const std::size_t ip = Wrap(long(i) + span), im = Wrap(long(i) - span);
    kraw[i] = WrapAngle(psi_[ip] - psi_[im]) / (2.0 * span * ds_);
  }

  // Tight local curvature (3 m window) so sharp hairpins are never underestimated in BuildSpeedProfile
  const int half_tight = std::max(1, static_cast<int>(std::round(1.5 / ds_)));
  for (std::size_t i = 0; i < n; ++i) {
    double acc = 0.0;
    for (int j = -half_tight; j <= half_tight; ++j) acc += kraw[Wrap(long(i) + j)];
    kappa_tight_[i] = acc / (2 * half_tight + 1);
  }

  // Smooth triangular curvature (2 x 5 m) for noise-free MPC feedforward & Turn 3 stability
  const int half_sm = std::max(1, static_cast<int>(std::round(2.5 / ds_)));
  std::vector<double> ktmp(n, 0.0);
  for (std::size_t i = 0; i < n; ++i) {
    double acc = 0.0;
    for (int j = -half_sm; j <= half_sm; ++j) acc += kraw[Wrap(long(i) + j)];
    ktmp[i] = acc / (2 * half_sm + 1);
  }
  for (std::size_t i = 0; i < n; ++i) {
    double acc = 0.0;
    for (int j = -half_sm; j <= half_sm; ++j) acc += ktmp[Wrap(long(i) + j)];
    kappa_[i] = acc / (2 * half_sm + 1);
  }

  // Default generous +-5 m track-limit bounds if LoadTrackBorders is not called
  border_left_.assign(n, +5.0);
  border_right_.assign(n, -5.0);

  // Initialize ILC per-sector speed multipliers (20 m bins)
  const std::size_t n_ilc = std::max<std::size_t>(10, static_cast<std::size_t>(std::lround(length_ / kIlcBinLen)));
  ilc_scale_.assign(n_ilc, 1.0);
  ilc_init_.clear();
  ilc_snap_buf_.assign(n_ilc, 1.0);
  ilc_next_buf_.assign(n_ilc, 1.0);
  ResetIlcLapStats();

  // Sync MPC vehicle geometry & Pacejka model
  mpc_.geom = MpcVehicleGeom{veh.m, veh.a, veh.b, veh.L, veh.h, veh.rho, veh.ClfA, veh.ClrA, veh.g};
  mpc_.cfg.Iz = veh.Iz;
  mpc_.cfg.Bf = veh.Bf; mpc_.cfg.Cf = veh.Cf; mpc_.cfg.df0 = veh.df0; mpc_.cfg.df1 = veh.df1;
  mpc_.cfg.Br = veh.Br; mpc_.cfg.Cr = veh.Cr; mpc_.cfg.dr0 = veh.dr0; mpc_.cfg.dr1 = veh.dr1;

  rw_f_est_ = veh.Rw_f;
  rw_f_init_ = false;
  idx_ = 0;
  ResetStates();
  BuildSpeedProfile();
}

bool RacingController::LoadTrackBorders(const std::vector<double>& in_x, const std::vector<double>& in_y,
                                        const std::vector<double>& out_x, const std::vector<double>& out_y) {
  const std::size_t n = x_.size();
  if (n == 0 || in_x.size() < 10 || in_x.size() != in_y.size() || out_x.size() < 10 || out_x.size() != out_y.size()) {
    return false;
  }
  auto all_finite = [](const std::vector<double>& v) {
    return std::all_of(v.begin(), v.end(), [](double a) { return std::isfinite(a); });
  };
  if (!all_finite(in_x) || !all_finite(in_y) || !all_finite(out_x) || !all_finite(out_y)) return false;

  auto signed_offset = [&](const std::vector<double>& bx, const std::vector<double>& by,
                           std::size_t& hint, bool first, std::size_t idx_pt, bool& ok_out) {
    const long nb = static_cast<long>(bx.size());
    const double px = x_[idx_pt], py = y_[idx_pt];
    long best = static_cast<long>(hint);
    double best_d = std::numeric_limits<double>::max();
    const long win = first ? nb : 240;
    const long st_i = first ? 0 : static_cast<long>(hint) - win / 2;
    for (long k = 0; k < win; ++k) {
      const std::size_t j = static_cast<std::size_t>(((st_i + k) % nb + nb) % nb);
      const double d = (bx[j] - px) * (bx[j] - px) + (by[j] - py) * (by[j] - py);
      if (d < best_d) { best_d = d; best = static_cast<long>(j); }
    }
    if (!first && (!std::isfinite(best_d) || best_d > 30.0 * 30.0)) {
      for (long j = 0; j < nb; ++j) {
        const double d = (bx[static_cast<std::size_t>(j)] - px) * (bx[static_cast<std::size_t>(j)] - px) +
                         (by[static_cast<std::size_t>(j)] - py) * (by[static_cast<std::size_t>(j)] - py);
        if (d < best_d) { best_d = d; best = j; }
      }
    }
    ok_out = std::isfinite(best_d) && (best_d <= 50.0 * 50.0);
    hint = static_cast<std::size_t>(best);
    const double ux = std::cos(psi_[idx_pt]), uy = std::sin(psi_[idx_pt]);
    return -(bx[hint] - px) * uy + (by[hint] - py) * ux;
  };

  std::vector<double> bl(n, 0.0), br(n, 0.0);
  std::size_t hi = 0, ho = 0;
  for (std::size_t i = 0; i < n; ++i) {
    bool ok_a = false, ok_b = false;
    const double ey_a = signed_offset(in_x, in_y, hi, i == 0, i, ok_a);
    const double ey_b = signed_offset(out_x, out_y, ho, i == 0, i, ok_b);
    if (!ok_a || !ok_b || !std::isfinite(ey_a) || !std::isfinite(ey_b)) return false;
    bl[i] = std::max(ey_a, ey_b);
    br[i] = std::min(ey_a, ey_b);
    if (bl[i] - br[i] < 2.0) return false;
  }
  border_left_ = std::move(bl);
  border_right_ = std::move(br);
  return true;
}

void RacingController::ComputeProfileBuffers(const ControllerParams& p, const VehicleModel& vm,
                                             const std::vector<double>& ilc_snap,
                                             std::vector<double>& vp_out,
                                             std::vector<double>& ap_out) const {
  const std::size_t n = x_.size();
  if (n == 0) return;
  vp_out.assign(n, 0.0);
  ap_out.assign(n, 0.0);

  // Physics-exact effective curvature for speed profile:
  //   1) Envelope of smooth kappa_ and local 3m kappa_tight_ across ALL corners (captures fast S-bend peaks like T2-T3!)
  //   2) Yaw-acceleration transient load: Iz * v^2 * |dkappa/ds| / L adds directly to rear axle lateral demand!
  std::vector<double> k_prof(n, 0.0);
  const long span_dk = std::max(1L, std::lround(2.5 / ds_));
  for (std::size_t i = 0; i < n; ++i) {
    const double dkap = std::abs(kappa_[Wrap(long(i) + span_dk)] - kappa_[Wrap(long(i) - span_dk)]) /
                        (2.0 * span_dk * ds_);
    const double k_yaw_trans = (vm.Iz / (vm.m * vm.a)) * dkap;
    const double k_peak = std::max(std::abs(kappa_[i]), 0.90 * std::abs(kappa_tight_[i]));
    k_prof[i] = std::max(k_peak + 0.65 * k_yaw_trans, 1e-5);
  }

  const std::size_t n_ilc = ilc_snap.size();
  for (std::size_t i = 0; i < n; ++i) {
    const double k = k_prof[i];
    double v = 30.0;
    for (int it = 0; it < 30; ++it) v = std::min(std::sqrt(AyMax(p, vm, v) / k), p.v_max);
    // Apply per-sector lap-to-lap learned multiplier (smoothly interpolated across bins)
    if (p.ilc_enable && n_ilc > 0) {
      const double bf = (s_[i] / length_) * static_cast<double>(n_ilc);
      const std::size_t b0 = static_cast<std::size_t>(bf) % n_ilc;
      const std::size_t b1 = (b0 + 1) % n_ilc;
      const double wb = bf - std::floor(bf);
      // v4.4: honour a lowered ilc_max_scale immediately (live change), not only after the next lap
      const double sc = std::min((1.0 - wb) * ilc_snap[b0] + wb * ilc_snap[b1], p.ilc_max_scale);
      v = std::min(v * sc, p.v_max);
    }
    vp_out[i] = p.use_csv_speed ? std::min({v, p.v_max, std::max(v_csv_[i], 5.0)})
                                     : std::min(v, p.v_max);
  }

  // Backward pass: separate straight-line braking (0.97) from early trail-braking transition (2 -> 8 m/s^2 -> 0.82)
  for (int lap = 0; lap < 2; ++lap)
    for (long i = long(n) - 1; i >= 0; --i) {
      const std::size_t j = Wrap(i + 1);
      const double vj = vp_out[j];
      const double ay_j = vj * vj * k_prof[j];
      const double w_trail = std::clamp((ay_j - 2.0) / 6.0, 0.0, 1.0);
      const double brk_margin = 0.97 - 0.15 * w_trail;  // 0.97 straight -> 0.82 full trail-braking
      const double a = brk_margin * AxBrakeTrailMax(p, vm, vj, k_prof[j]);
      vp_out[i] = std::min(vp_out[i], std::sqrt(vj * vj + 2.0 * a * ds_));
    }

  // Forward pass: rear-axle traction ellipse with longitudinal load transfer (2 laps)
  for (int lap = 0; lap < 2; ++lap)
    for (std::size_t i = 0; i < n; ++i) {
      const std::size_t j = Wrap(long(i) + 1);
      const double vi = vp_out[i];
      const double ay = vi * vi * k_prof[i];
      const double r = std::min(ay / std::max(AyMax(p, vm, vi), 1e-3), 1.0);
      const double drv_share = std::sqrt(std::max(1.0 - r * r, 0.04));
      const double a = std::max(AxDriveMax(p, vm, vi), 0.0) * drv_share;
      vp_out[j] = std::min(vp_out[j], std::sqrt(vi * vi + 2.0 * a * ds_));
    }

  // Precompute reference longitudinal acceleration along the profile (for O(1) MPC horizon queries)
  const long span_a = std::max(1L, std::lround(3.0 / ds_));
  for (std::size_t i = 0; i < n; ++i) {
    const double va = vp_out[Wrap(long(i) - span_a)];
    const double vb = vp_out[Wrap(long(i) + span_a)];
    ap_out[i] = (vb * vb - va * va) / (4.0 * span_a * ds_);
  }
}

bool RacingController::SetIlcInit(const std::vector<double>& scale) {
  if (scale.empty() || scale.size() != ilc_scale_.size()) return false;
  for (double v : scale) if (!std::isfinite(v)) return false;
  ilc_init_.resize(scale.size());
  for (std::size_t b = 0; b < scale.size(); ++b) ilc_init_[b] = std::clamp(scale[b], 0.85, params.ilc_max_scale);
  ilc_scale_ = ilc_init_;
  ResetIlcLapStats();
  BuildSpeedProfile();
  return true;
}

void RacingController::BuildSpeedProfile() {
  if (profile_worker_.joinable()) {
    profile_worker_.join();
  }
  profile_busy_.store(false, std::memory_order_release);
  profile_ready_.store(false, std::memory_order_release);
  rebuild_pending_ = false;
  ComputeProfileBuffers(params, veh, ilc_scale_, v_prof_, a_prof_);
  ++profile_version_;
}

void RacingController::LaunchAsyncProfileRebuild() {
  if (x_.empty()) return;
  if (profile_busy_.load(std::memory_order_acquire)) {
    // v4.4: a request while the worker runs is queued (was silently dropped until the next lap)
    rebuild_pending_ = true;
    return;
  }
  if (profile_worker_.joinable()) {
    profile_worker_.join();
  }
  rebuild_pending_ = false;
  // v4.4: the worker runs on snapshots of params/veh/ILC (the control thread may change params live),
  // written here while the worker is idle and never touched again until it has finished.
  params_snap_ = params;
  veh_snap_ = veh;
  if (ilc_snap_buf_.size() != ilc_scale_.size()) ilc_snap_buf_.resize(ilc_scale_.size());
  std::copy(ilc_scale_.begin(), ilc_scale_.end(), ilc_snap_buf_.begin());
  profile_ready_.store(false, std::memory_order_release);
  profile_busy_.store(true, std::memory_order_release);
  try {
    profile_worker_ = std::thread([this]() {
      try {
        ComputeProfileBuffers(params_snap_, veh_snap_, ilc_snap_buf_, v_prof_next_, a_prof_next_);
        profile_ready_.store(true, std::memory_order_release);
      } catch (...) {
        // keep the active profile (no std::terminate on bad_alloc)
      }
      profile_busy_.store(false, std::memory_order_release);
    });
  } catch (...) {
    // std::thread creation failed: do not leave busy stuck at true, retry on a later cycle
    profile_busy_.store(false, std::memory_order_release);
    rebuild_pending_ = true;
  }
}

void RacingController::Project(double x, double y, double& s, double& e_y, double& psi_ref) {
  const long n = static_cast<long>(x_.size());
  long best = static_cast<long>(idx_);
  double best_d = std::numeric_limits<double>::max();
  const long window = localised_ ? 200 : n;
  const long start = localised_ ? static_cast<long>(idx_) - window / 4 : 0;
  for (long k = 0; k < window; ++k) {
    const std::size_t i = Wrap(start + k);
    const double d = (x_[i] - x) * (x_[i] - x) + (y_[i] - y) * (y_[i] - y);
    if (d < best_d) { best_d = d; best = static_cast<long>(i); }
  }
  // v4.4: a jump beyond the local window (node stall / teleport) latched to the window edge; if the windowed
  // best point is > 15 m away, fall back to a global search.
  if (localised_ && best_d > 15.0 * 15.0) {
    for (long i = 0; i < n; ++i) {
      const double d = (x_[i] - x) * (x_[i] - x) + (y_[i] - y) * (y_[i] - y);
      if (d < best_d) { best_d = d; best = i; }
    }
  }
  idx_ = static_cast<std::size_t>(best);
  localised_ = true;

  const std::size_t i0 = idx_, i1 = Wrap(best + 1);
  const double tx = x_[i1] - x_[i0], ty = y_[i1] - y_[i0];
  const double seg = std::max(std::hypot(tx, ty), 1e-9);
  const double ux = tx / seg, uy = ty / seg;
  const double dx = x - x_[i0], dy = y - y_[i0];
  const double along = dx * ux + dy * uy;
  s = std::fmod(s_[i0] + along, length_);
  if (s < 0.0) s += length_;
  if (s >= length_) s = 0.0;
  e_y = -dx * uy + dy * ux;
  psi_ref = std::atan2(uy, ux);
}

// =============================================================================================
//                                      SMART GEARSHIFT
// =============================================================================================
int RacingController::SelectGear(const VehicleState& st, double dt, bool braking, double ay_abs, double vx) {
  since_shift_ += dt;
  const int fb = std::clamp(st.gear, 1, 6);
  if (gear_cmd_ < 1) gear_cmd_ = fb;
  if (fb != gear_cmd_) {
    if (since_shift_ > 0.6) gear_cmd_ = fb;
    return gear_cmd_;
  }
  if (since_shift_ < params.shift_cooldown) return gear_cmd_;

  // v4.4.2: predict over the real shift latency (sim keeps full torque in the old gear for ~208 ms, then
  // engages): command the upshift so the change completes at upshift_rpm, just below the 8000 rpm limiter.
  // The engine map is flat above 5500 rpm, so the lower gear always gives more wheel force up to the limiter:
  // shifting earlier loses thrust, shifting later hits the limiter (measured ax drop ~1 m/s^2 in 1st-3rd).
  // Was a fixed 0.06 s look-ahead with 7850 rpm: 1st-3rd hit the limiter for 40-130 ms per shift.
  const double rpm_pred = st.engine_rpm + std::max(rpm_dot_filt_, 0.0) * params.shift_lookahead;
  if (rpm_pred > params.upshift_rpm && st.engine_rpm > 7350.0 && gear_cmd_ < 6) {
    since_shift_ = 0.0;
    return ++gear_cmd_;
  }
  if (gear_cmd_ > 1) {
    const double v_pos = std::max(vx, 0.0);
    const double rpm_ground_cur = v_pos * veh.G[gear_cmd_ - 1] / veh.Rw * (30.0 / kPi);
    const double rpm_eff = std::max(st.engine_rpm, rpm_ground_cur);
    // Block mid-corner / trail-braking downshifts at moderate-high lateral g to avoid rear engine-brake upsets
    if (ay_abs > 8.5 && rpm_eff > 4000.0) {
      return gear_cmd_;
    }
    double margin = params.downshift_margin;
    if (ay_abs > 8.0) {
      margin = params.downshift_margin_corner;
    } else if (!braking) {
      margin = 0.5 * (params.downshift_margin + params.downshift_margin_corner);
    }
    const double ratio_down = veh.G[gear_cmd_ - 2] / veh.G[gear_cmd_ - 1];
    const double rpm_low_eng = st.engine_rpm * ratio_down;
    const double rpm_low_gnd = rpm_ground_cur * ratio_down;
    if (std::max(rpm_low_eng, rpm_low_gnd) < 8000.0 - margin) {
      since_shift_ = 0.0;
      return --gear_cmd_;
    }
  }
  return gear_cmd_;
}

// =============================================================================================
//                                  FAULT HANDLING (v4.4)
// =============================================================================================
Command RacingController::SafeCommand() const {
  Command c;
  const double sl = std::isfinite(params.steer_limit) ? std::max(params.steer_limit, 0.0) : 0.0;
  c.steer = std::isfinite(last_valid_steer_) ? std::clamp(last_valid_steer_, -sl, sl) : 0.0;
  c.pedal = 0.0;
  const double frac = (last_valid_vx_ > 5.0) ? 0.25 : 0.10;
  const double bf = std::isfinite(params.brake_front_max) ? std::max(params.brake_front_max, 0.0) : 0.0;
  const double br = std::isfinite(params.brake_rear_max) ? std::max(params.brake_rear_max, 0.0) : 0.0;
  c.brake_fl = c.brake_fr = frac * bf;
  c.brake_rl = c.brake_rr = frac * br;
  c.gear = (gear_cmd_ >= 1 && gear_cmd_ <= 6) ? gear_cmd_ : std::clamp(last_valid_gear_, 1, 6);
  return c;
}

bool RacingController::SanitizeInput(const VehicleState& raw, VehicleState& out,
                                     bool* raw_ax_bad, bool* raw_bp_bad) {
  out = raw;
  // Critical fields: without them there is no localisation / dynamics -> safe command.
  const bool crit_ok = std::isfinite(raw.x) && std::isfinite(raw.y) && std::isfinite(raw.heading) &&
                       std::isfinite(raw.vx) && std::isfinite(raw.vy) && std::isfinite(raw.yaw_rate) &&
                       std::abs(raw.x) < 1e9 && std::abs(raw.y) < 1e9 &&
                       std::abs(raw.vx) < 150.0 && std::abs(raw.vy) < 150.0 && std::abs(raw.yaw_rate) < 20.0;
  if (!crit_ok) return false;

  // Non-critical fields: substitute a safe value instead of letting NaN latch into filters/integrators.
  if (!std::isfinite(out.t_sim)) out.t_sim = 0.0;  // -> geometric dt fallback
  const bool ax_bad = !std::isfinite(raw.ax);
  if (raw_ax_bad) *raw_ax_bad = ax_bad;
  if (ax_bad) out.ax = 0.0;
  if (!std::isfinite(out.ay)) out.ay = out.vx * out.yaw_rate;
  if (out.has_steer_angle && std::isfinite(out.steer_angle)) {
    last_valid_steer_ = out.steer_angle;
  } else {
    out.has_steer_angle = false;  // MPC dead-reckons the road-wheel angle from its command history
    out.steer_angle = last_valid_steer_;
  }
  if (std::isfinite(out.engine_rpm) && out.engine_rpm >= 0.0) {
    last_valid_rpm_ = out.engine_rpm;
  } else {
    out.engine_rpm = last_valid_rpm_;
  }
  out.has_front_wheels = std::isfinite(raw.wheel_fl) || std::isfinite(raw.wheel_fr);
  out.has_rear_wheels  = std::isfinite(raw.wheel_rl) || std::isfinite(raw.wheel_rr);
  auto fix_pair = [](double& a, double& b) {
    const bool fa = std::isfinite(a), fb = std::isfinite(b);
    if (fa && fb) return;
    if (fa) {
      b = a;
    } else if (fb) {
      a = b;
    } else {
      a = b = 0.0;  // axle sensor missing -> ABS/TC bypass on that axle
    }
  };
  fix_pair(out.wheel_fl, out.wheel_fr);
  fix_pair(out.wheel_rl, out.wheel_rr);
  bool bp_bad = false;
  auto fix_bp_pair = [&bp_bad](double& a, double& b) {
    const bool fa = std::isfinite(a) && a >= -1e3;
    const bool fb = std::isfinite(b) && b >= -1e3;
    if (!fa || !fb) bp_bad = true;
    if (fa && fb) {
      a = std::max(a, 0.0);
      b = std::max(b, 0.0);
    } else if (fa) {
      a = std::max(a, 0.0);
      b = a;
    } else if (fb) {
      b = std::max(b, 0.0);
      a = b;
    } else {
      a = b = 0.0;
    }
  };
  fix_bp_pair(out.brake_p_fl, out.brake_p_fr);
  fix_bp_pair(out.brake_p_rl, out.brake_p_rr);
  if (raw_bp_bad) *raw_bp_bad = bp_bad;
  // Transient gear values (0 / out of range during a shift) keep the last valid gear
  if (out.gear >= 1 && out.gear <= 6) {
    last_valid_gear_ = out.gear;
  } else {
    out.gear = last_valid_gear_;
  }
  return true;
}

bool RacingController::ScrubInternalStates() {
  bool bad = false;
  auto fix = [&bad](double& v, double def) {
    if (!std::isfinite(v)) {
      v = def;
      bad = true;
    }
  };
  fix(int_lat_, 0.0);
  fix(int_lon_, 0.0);
  fix(tc_int_, 0.0);
  for (double& a : abs_int_) fix(a, 0.0);
  for (double& a : prev_slip_b_) fix(a, 0.0);
  fix(bias_adapt_, 0.0);
  fix(prev_beta_, 0.0);
  fix(beta_dot_filt_, 0.0);
  fix(ay_filt_, 0.0);
  fix(prev_rpm_, 0.0);
  fix(rpm_dot_filt_, 0.0);
  fix(rw_f_est_, veh.Rw_f);
  fix(rw_r_est_, 0.3095);
  fix(brake_eff_, 1.0);
  fix(last_pedal_cmd_, 0.0);
  fix(since_shift_, 1e3);
  return bad;
}

void RacingController::RecoverFromFault() {
  // Reset the dynamic states (not the ILC / calibrations) around the last valid steering angle.
  mpc_.ResetToSteer(last_valid_steer_);
  int_lat_ = 0.0;
  int_lon_ = 0.0;
  tc_int_ = 0.0;
  abs_int_.fill(0.0);
  prev_slip_b_.fill(0.0);
  beta_dot_filt_ = 0.0;
  rpm_dot_filt_ = 0.0;
  ScrubInternalStates();
}

Command RacingController::FinalizeCommand(Command cmd, double vx) {
  const bool state_bad = ScrubInternalStates();
  const bool out_ok = std::isfinite(cmd.steer) && std::isfinite(cmd.pedal) && std::isfinite(cmd.brake_fl) &&
                      std::isfinite(cmd.brake_fr) && std::isfinite(cmd.brake_rl) && std::isfinite(cmd.brake_rr);
  if (!out_ok) {
    ++fault_count_;
    RecoverFromFault();
    diag_.fault_count = fault_count_;
    return SafeCommand();
  }
  if (state_bad) ++fault_count_;
  const double sl = std::max(params.steer_limit, 0.0);
  cmd.steer = std::clamp(cmd.steer, -sl, sl);
  cmd.pedal = std::clamp(cmd.pedal, 0.0, 1.0);
  const double bf = std::max(params.brake_front_max, 0.0), br = std::max(params.brake_rear_max, 0.0);
  cmd.brake_fl = std::clamp(cmd.brake_fl, 0.0, bf);
  cmd.brake_fr = std::clamp(cmd.brake_fr, 0.0, bf);
  cmd.brake_rl = std::clamp(cmd.brake_rl, 0.0, br);
  cmd.brake_rr = std::clamp(cmd.brake_rr, 0.0, br);
  cmd.gear = std::clamp(cmd.gear, 1, 6);
  // Contract (datatypes.hpp): throttle and brakes are never both non zero.
  if (cmd.pedal > 0.0 && (cmd.brake_fl > 0.0 || cmd.brake_fr > 0.0 || cmd.brake_rl > 0.0 || cmd.brake_rr > 0.0)) {
    cmd.pedal = 0.0;
  }
  last_pedal_cmd_ = cmd.pedal;
  last_valid_steer_ = cmd.steer;
  last_valid_vx_ = vx;
  diag_.fault_count = fault_count_;
  return cmd;
}

// =============================================================================================
//                                          MAIN STEP
// =============================================================================================
Command RacingController::Step(const VehicleState& st_raw, double dt_hint) {
  Command cmd;
  // v4.4: no track loaded -> safe command (Wrap/Interp would divide by zero)
  if (x_.empty() || v_prof_.size() != x_.size() || a_prof_.size() != x_.size()) {
    ++fault_count_;
    diag_.fault_count = fault_count_;
    return SafeCommand();
  }

  // O(1) atomic swap if async lap-to-lap speed profile rebuild completed in background
  if (profile_ready_.exchange(false, std::memory_order_acq_rel)) {
    v_prof_.swap(v_prof_next_);
    a_prof_.swap(a_prof_next_);
    ++profile_version_;
  }
  // Queued rebuild request (live parameter change / ILC reset while the worker was busy)
  if (rebuild_pending_ && !profile_busy_.load(std::memory_order_acquire)) {
    LaunchAsyncProfileRebuild();
  }

  // Detect simulation restart before SanitizeInput substitutes sticky run states
  if (std::isfinite(st_raw.t_sim) && st_raw.t_sim > 0.0 && prev_t_sim_ > 0.0 && st_raw.t_sim < prev_t_sim_ - 0.5) {
    ResetStates();
  }

  // v4.4: input guard on ALL fields. Critical fields invalid -> safe command (hold steer, moderate brake);
  // non-critical fields invalid -> substituted, so no NaN can latch into persistent states.
  VehicleState st_in;
  bool ax_bad = false, bp_bad = false;
  if (!SanitizeInput(st_raw, st_in, &ax_bad, &bp_bad)) {
    ++fault_count_;
    diag_.fault_count = fault_count_;
    return SafeCommand();
  }
  const VehicleState& st = st_in;
  if (!std::isfinite(dt_hint) || dt_hint <= 0.0) dt_hint = 0.01;

  const double vx = st.vx;
  const double vy = st.vy;

  // ---- 0) Simulated time step from SimOut::stamp (fallback: ds / v_g)
  double dt = dt_hint;
  if (st.t_sim > 0.0) {
    if (prev_t_sim_ > 0.0) {
      if (st.t_sim < prev_t_sim_ - 0.5) {
        ResetStates();
      } else {
        const double raw_dt = st.t_sim - prev_t_sim_;
        dt = (raw_dt > 1e-5) ? std::clamp(raw_dt, 1e-4, 0.1) : 0.0;
      }
    }
    prev_t_sim_ = st.t_sim;
  } else if (have_prev_ && vx > 3.0) {
    const double ds = std::hypot(st.x - prev_x_, st.y - prev_y_);
    const double v_g = std::hypot(vx, vy);
    dt = std::clamp(ds / v_g, 0.2 * dt_hint, 3.0 * dt_hint);
  }
  have_prev_ = true;
  prev_x_ = st.x;
  prev_y_ = st.y;

  // ---- 1) Localisation & body slip kinematics
  double s = 0.0, e_y = 0.0, psi_ref = 0.0;
  Project(st.x, st.y, s, e_y, psi_ref);
  const double e_psi = WrapAngle(st.heading - psi_ref);
  const double kappa_here = Interp(kappa_, s);

  const double beta = std::atan2(vy, std::max(vx, 3.0));
  const double alpha_f = st.steer_angle - std::atan2(vy + veh.a * st.yaw_rate, std::max(vx, 3.0));
  const double alpha_r = -std::atan2(vy - veh.b * st.yaw_rate, std::max(vx, 3.0));

  // Detect clean start/finish lap wrap for Iterative Learning Control (ILC)
  if (prev_s_ > 0.85 * length_ && s < 0.15 * length_) {
    UpdateIlcOnLapComplete();
  }
  prev_s_ = s;
  if (dt > 1e-4) {
    const double alpha_lp = dt / (0.06 + dt);
    const double beta_dot_raw = (beta - prev_beta_) / dt;
    beta_dot_filt_ += alpha_lp * (beta_dot_raw - beta_dot_filt_);
    beta_dot_filt_ = std::clamp(beta_dot_filt_, -5.0, 5.0);
    const double alpha_ay = dt / (0.08 + dt);
    ay_filt_ += alpha_ay * (vx * st.yaw_rate - ay_filt_);
    if (prev_rpm_ > 100.0) {
      const double rpm_dot_raw = std::clamp((st.engine_rpm - prev_rpm_) / dt, -15000.0, 15000.0);
      rpm_dot_filt_ += alpha_ay * (rpm_dot_raw - rpm_dot_filt_);
    }
  }
  prev_beta_ = beta;
  prev_rpm_ = st.engine_rpm;

  // ---- 2) LATERAL CONTROL: Nonlinear RTI-MPC with Rate-Independent Smith Predictor + Slip & Track-Limit Bounds
  double steer_ff = 0.0, steer_fb = 0.0, mpc_ms = 0.0, pred_ar_max = 0.0, override_w = 0.0;
  int admm_iters = 0;
  if (params.use_mpc) {
    mpc_.cfg.steer_max       = params.steer_limit;
    mpc_.cfg.steer_delay_s   = params.steer_delay_s;
    mpc_.cfg.w_ey            = params.mpc_w_ey;
    mpc_.cfg.w_course        = params.mpc_w_course;
    mpc_.cfg.w_yaw_rate      = params.mpc_w_yaw;
    mpc_.cfg.w_du            = params.mpc_w_du;
    mpc_.cfg.alpha_r_limit   = params.mpc_alpha_r_limit;
    mpc_.cfg.alpha_f_limit   = params.mpc_alpha_f_limit;
    mpc_.cfg.border_margin   = params.mpc_border_margin;

    MpcInputState mpc_in{};
    mpc_in.s              = s;
    mpc_in.e_y            = e_y;
    mpc_in.e_psi          = e_psi;
    mpc_in.vx             = vx;
    mpc_in.vy             = vy;
    mpc_in.yaw_rate       = st.yaw_rate;
    mpc_in.ax             = st.ax;
    mpc_in.delta_meas     = st.steer_angle;
    mpc_in.has_delta_meas = st.has_steer_angle;

    const MpcResult mres = mpc_.Step(mpc_in, dt, [&](double s_q, MpcHorizonPoint& hp) {
      hp.s      = s_q;
      hp.kappa  = Interp(kappa_, s_q);
      hp.vx_ref = Interp(v_prof_, s_q);
      hp.ax_ref = Interp(a_prof_, s_q);
      const double b_l = Interp(border_left_, s_q) - params.mpc_border_margin;
      const double b_r = Interp(border_right_, s_q) + params.mpc_border_margin;
      if (b_l >= b_r + 0.30) {
        hp.ey_max = b_l;
        hp.ey_min = b_r;
      } else {
        const double mid = 0.5 * (b_l + b_r);
        hp.ey_min = mid - 0.15;
        hp.ey_max = mid + 0.15;
      }
    });

    if (mres.fault) ++fault_count_;
    cmd.steer   = std::clamp(mres.steer_cmd, -params.steer_limit, params.steer_limit);
    steer_ff    = mres.steer_ff0;
    steer_fb    = cmd.steer - steer_ff;
    mpc_ms      = mres.solve_time_ms;
    pred_ar_max = mres.pred_alpha_r_max;
    admm_iters  = mres.admm_iters_used;
    override_w  = mres.override_weight;
  } else {
    // Fallback PID path
    const double tau = params.preview_time;
    const double e_y_dot = vx * std::sin(e_psi) + vy * std::cos(e_psi);
    const double e_y_p = e_y + e_y_dot * tau;
    const double e_psi_p = e_psi + (st.yaw_rate - kappa_here * vx) * tau;
    const double e_y_dot_p = vx * std::sin(e_psi_p) + vy * std::cos(e_psi_p);
    const double s_p = s + vx * tau;
    const double kappa_ff = Interp(kappa_, s_p + vx * params.ff_lead_time);
    steer_ff = veh.L * kappa_ff + veh.k_us * vx * vx * kappa_ff;

    const double v_blend = std::clamp((vx - 20.0) / 45.0, 0.0, 1.0);
    const double w = params.lat_omega + v_blend * (params.lat_omega_high - params.lat_omega);
    const double v_eff = std::max(vx, 6.0);
    const double gain = veh.L / (v_eff * v_eff);
    if (vx > 5.0 && dt > 0.0) int_lat_ += gain * params.lat_ki * e_y_p * dt;
    int_lat_ = std::clamp(int_lat_, -params.lat_int_limit, params.lat_int_limit);
    steer_fb = -gain * (w * w * e_y_p + 2.0 * params.lat_zeta * w * e_y_dot_p) - int_lat_;
    cmd.steer = std::clamp(steer_ff + steer_fb, -params.steer_limit, params.steer_limit);
  }

  // ---- 3) ESP BACKUP: outer-front differential brake if extreme disturbance exceeds threshold
  double esp_bar = 0.0;
  int esp_wheel = -1;
  if (params.esp_enable && vx > 10.0) {
    const double r_ref = vx * kappa_here;
    const double e_r = st.yaw_rate - r_ref;
    const double turn_sign = (st.yaw_rate >= 0.0) ? 1.0 : -1.0;
    const double os_beta = -turn_sign * beta;
    const double os_r = turn_sign * e_r;
    const double beta_over = std::max(0.0, os_beta - params.esp_beta_thresh);
    const double yaw_over = std::max(0.0, os_r - params.esp_yaw_thresh);
    if (beta_over > 0.0 || (os_beta > 0.6 * params.esp_beta_thresh && yaw_over > 0.0)) {
      esp_bar = std::min(params.esp_gain_beta * beta_over + params.esp_gain_yaw * yaw_over, params.esp_max_bar);
      esp_wheel = (st.yaw_rate >= 0.0) ? 1 : 0;
    }
  }

  // ---- 4) LONGITUDINAL: bias-free speed tracking + online rear-slip safety governor
  const bool reverse_hold = (vx < -0.5);
  bool brake_saturated = false;  // v4.4.5 (LON-3): brake-side anti-windup only, see PATCH_LOG

  const double v_ref = Interp(v_prof_, s);
  const double s_ff = s + std::max(vx, 1.0) * params.lon_preview_time;
  const double a_ff = Interp(a_prof_, s_ff);
  const double e_v = v_ref - vx;

  const double a_cmd = a_ff + params.lon_kp * e_v + params.lon_ki * int_lon_;

  const int gi = std::clamp(st.gear, 1, 6) - 1;
  const double G = veh.G[gi];
  double F_des = veh.m * a_cmd + veh.c2 * vx * vx;
  const double F_coast = veh.T_eb * G / veh.Rw;

  if (esp_bar > 15.0) {
    F_des = std::min(F_des, F_coast);
  }

  const bool is_braking = reverse_hold || (F_des < F_coast - kBrakeDeadband);
  const double ay_meas = std::max(std::abs(vx * st.yaw_rate), std::abs(st.ay));
  cmd.gear = reverse_hold ? 1 : SelectGear(st, dt, is_braking, ay_meas, vx);

  // v4.4: front wheels roll along the steered wheel plane: v_x,wheel * cos(delta) + v_y,front * sin(delta)
  // (was the body vx, biasing front slip up by 2-5 points at delta = 0.2-0.32 rad in slow corners).
  const double cos_dm = std::cos(st.steer_angle), sin_dm = std::sin(st.steer_angle);
  const double vy_front = vy + veh.a * st.yaw_rate;
  const std::array<double, 4> v_wheel{
      (vx - 0.5 * veh.track_f * st.yaw_rate) * cos_dm + vy_front * sin_dm,
      (vx + 0.5 * veh.track_f * st.yaw_rate) * cos_dm + vy_front * sin_dm,
      vx - 0.5 * veh.track_r * st.yaw_rate,
      vx + 0.5 * veh.track_r * st.yaw_rate
  };

  // Online front & rear effective rolling radius calibration on free-rolling straights
  if (!is_braking && esp_bar < 0.5 && vx > 15.0 && std::abs(st.yaw_rate) < 0.05) {
    if (st.has_front_wheels && st.wheel_fl > 10.0 && st.wheel_fr > 10.0) {
      const double rw_meas = std::clamp(vx / (0.5 * (st.wheel_fl + st.wheel_fr)),
                                        0.92 * veh.Rw_f, 1.08 * veh.Rw_f);
      rw_f_init_ = true;
      if (dt > 0.0) {
        rw_f_est_ += (dt / (0.3 + dt)) * (rw_meas - rw_f_est_);
      }
    }
    if (st.has_rear_wheels && last_pedal_cmd_ < 0.01 && std::abs(st.ax) < 0.8 &&
        st.wheel_rl > 10.0 && st.wheel_rr > 10.0) {
      const double rwr_meas = std::clamp(vx / (0.5 * (st.wheel_rl + st.wheel_rr)), 0.28, 0.34);
      // v4.4: rw_r_est_ starts from the verified free-rolling 0.3095 m, so the first sample is filtered too
      // (was copied raw, error up to the clamp range).
      rw_r_init_ = true;
      if (dt > 0.0) {
        rw_r_est_ += (dt / (0.5 + dt)) * (rwr_meas - rw_r_est_);
      }
    }
  }

  // Online carbon-ceramic brake thermal efficiency observer (skip when ax or brake pressure was substituted)
  if (dt > 0.0 && !reverse_hold && !ax_bad && !bp_bad) {
    const double p_front_sum = st.brake_p_fl + st.brake_p_fr;
    const double p_rear_sum  = st.brake_p_rl + st.brake_p_rr;
    const double p_avg_total = 0.5 * (p_front_sum + p_rear_sum);
    if (p_avg_total > 20e5 && vx > 20.0 && std::abs(st.ay) < 6.0 && st.ax < -5.0) {
      const double F_nom = p_front_sum * veh.K_brake_f / rw_f_est_ + p_rear_sum * veh.K_brake_r / veh.Rw;
      const double F_meas = -veh.m * st.ax - veh.c2 * vx * vx + F_coast;
      if (F_nom > 1000.0 && F_meas > 1000.0) {
        const double eff_meas = std::clamp(F_meas / F_nom, 0.85, 2.00);
        brake_eff_ += (dt / (0.12 + dt)) * (eff_meas - brake_eff_);
      }
    } else if (p_avg_total < 5e5) {
      brake_eff_ += (dt / (6.0 + dt)) * (1.05 - brake_eff_);
    }
  }

  // ---- 5) TRACTION CONTROL + NEAR-TERM PREDICTIVE REAR SLIP-ANGLE GOVERNOR
  double slip_drv = 0.0;
  const double ar_abs = std::max(std::abs(alpha_r), 0.90 * pred_ar_max);
  if (!is_braking) {
    const double ay_tc = std::max(std::abs(ay_filt_), std::abs(st.ay));
    const double Fz0r = veh.m * veh.g * veh.a / veh.L;
    const double ax_drv_cap = std::max(AxDriveMax(params, veh, vx), 0.0);
    // Rear load transfer from the demanded a_cmd (v4.4.3 formula, kept): tc_grip_scale / tc_grip_corner were
    // calibrated with it; the self-consistent fixed-point variant (audit LON-7) cost 0.06 s/lap untuned.
    const double a_lt = std::clamp(a_cmd, 0.0, ax_drv_cap);
    const double Fzr = Fz0r + 0.5 * veh.rho * veh.ClrA * vx * vx + veh.m * a_lt * veh.h / veh.L;
    const double mur = std::max(veh.dr0 + veh.dr1 * (Fzr - Fz0r) / Fz0r, 0.70);
    const double corner_blend = std::clamp((ay_tc - 4.0) / 10.0, 0.0, 1.0);
    const double tc_env = params.tc_grip_scale + corner_blend * (params.tc_grip_corner - params.tc_grip_scale);
    const double F_tot = tc_env * mur * Fzr;
    const double Fy_r = veh.m * ay_tc * veh.a / veh.L;
    double F_x_max = std::sqrt(std::max(F_tot * F_tot - Fy_r * Fy_r, 0.0));

    // Proactive rear slip-angle governor: relaxed start at 4.5 deg (MPC already bounds alpha_r <= 5.0 deg)
    const double ar_scale = std::clamp(1.0 - (ar_abs - 0.078) / 0.030, 0.0, 1.0);
    F_x_max *= ar_scale;

    if (esp_bar > 0.0) {
      F_x_max *= std::clamp(1.0 - esp_bar / 15.0, 0.0, 1.0);
    }

    const double beta_growing = (beta >= 0.0) ? std::max(0.0, beta_dot_filt_) : std::max(0.0, -beta_dot_filt_);
    const double beta_eff = std::abs(beta) + 0.08 * beta_growing;
    const double beta_span = std::max(params.beta_cut_full - params.beta_cut, 0.02);
    F_x_max *= std::clamp(1.0 - (beta_eff - params.beta_cut) / beta_span, 0.0, 1.0);

    if (st.has_rear_wheels && (st.wheel_rl > 0.0 || st.wheel_rr > 0.0)) {
      const double v_rl = std::max(v_wheel[2], 3.0);
      const double v_rr = std::max(v_wheel[3], 3.0);
      const double s_rl = (st.wheel_rl * rw_r_est_ - v_rl) / v_rl;
      const double s_rr = (st.wheel_rr * rw_r_est_ - v_rr) / v_rr;
      slip_drv = std::max(s_rl, s_rr);
      const double tc_slip_eff = params.tc_slip * std::clamp(1.0 - 0.025 * std::max(ay_tc - 6.0, 0.0), 0.55, 1.0);
      const double err = slip_drv - tc_slip_eff;
      if (dt > 0.0) {
        if (err > 0.0) {
          tc_int_ = std::clamp(tc_int_ + params.tc_ki * err * dt, 0.0, 0.85);
        } else {
          tc_int_ = std::max(0.0, tc_int_ + params.tc_ki * 1.5 * err * dt);
        }
      }
      const double tc_red = std::clamp(params.tc_kp * std::max(err, 0.0) + tc_int_, 0.0, 0.95);
      F_x_max *= (1.0 - tc_red);
    } else if (dt > 0.0) {
      tc_int_ = std::max(0.0, tc_int_ - 4.0 * dt);
    }

    F_des = std::min(F_des, F_x_max);
    const double rpm = std::max(st.engine_rpm, 900.0);
    cmd.pedal = std::clamp(PedalForTorque(F_des * veh.Rw / G, rpm), 0.0, 1.0);
    // v4.4: ESP differential braking active -> no throttle (contract: never throttle and brake together;
    // was pedal * (1 - esp_bar / 15) with up to 15 bar of ESP brake on the outer front wheel).
    if (esp_wheel >= 0 && esp_bar > 0.0) cmd.pedal = 0.0;
  } else {
    if (dt > 0.0) tc_int_ = std::max(0.0, tc_int_ - 5.0 * dt);
    cmd.pedal = 0.0;
  }
  last_pedal_cmd_ = cmd.pedal;

  // ---- 6) BRAKING: slip-adaptive dynamic bias + rear slip protection + 4-wheel rate-damped ABS
  const std::array<double, 4> omega{std::max(st.wheel_fl, 0.0), std::max(st.wheel_fr, 0.0),
                                    std::max(st.wheel_rl, 0.0), std::max(st.wheel_rr, 0.0)};
  const std::array<double, 4> rw_arr{rw_f_est_, rw_f_est_, rw_r_est_, rw_r_est_};
  const bool have_front_wheels = st.has_front_wheels;
  const bool have_rear_wheels = st.has_rear_wheels;

  // Slip-based adaptive brake bias: shift braking rearward when front works hard and rear is underutilized
  double sf_live = 0.0, sr_live = 0.0;
  if (vx > 8.0) {
    if (have_front_wheels) {
      const double vf0 = std::max(v_wheel[0], 3.0), vf1 = std::max(v_wheel[1], 3.0);
      sf_live = std::max((vf0 - omega[0] * rw_arr[0]) / vf0, (vf1 - omega[1] * rw_arr[1]) / vf1);
    }
    if (have_rear_wheels) {
      const double vr0 = std::max(v_wheel[2], 3.0), vr1 = std::max(v_wheel[3], 3.0);
      sr_live = std::max((vr0 - omega[2] * rw_arr[2]) / vr0, (vr1 - omega[3] * rw_arr[3]) / vr1);
    }
  }
  if (dt > 0.0 && !reverse_hold) {
    if (is_braking && vx > 15.0 && have_front_wheels && have_rear_wheels) {
      if (ay_meas < 5.0 && std::abs(alpha_r) < 0.045) {
        const bool rear_near_cap =
            (std::max(st.brake_p_rl, st.brake_p_rr) > 0.90 * params.brake_rear_max * 1e5);
        if (sf_live > 0.065 && sr_live < 0.055 && !rear_near_cap) {
          bias_adapt_ -= 0.45 * (sf_live - sr_live) * dt;  // move bias rearward to share braking load
        } else if (sr_live > 0.075) {
          bias_adapt_ += 0.80 * (sr_live - 0.065) * dt;    // pull forward if rear starts locking
        }
      } else if (std::abs(alpha_r) > 0.055 || ay_meas > 8.0) {
        bias_adapt_ += (dt / 0.25) * (0.0 - bias_adapt_);  // return to nominal bias during trail-braking
      } else if (sr_live > 0.075) {
        bias_adapt_ += 0.80 * (sr_live - 0.065) * dt;      // rear lock protection in 5..8 m/s^2 band
      }
      bias_adapt_ = std::clamp(bias_adapt_, -0.14, +0.04);
    } else {
      bias_adapt_ += (dt / 6.0) * (0.0 - bias_adapt_);
    }
  }

  std::array<double, 4> brake_raw{0.0, 0.0, 0.0, 0.0};
  if (reverse_hold) {
    const double bf = 0.25 * params.brake_front_max;
    const double br = 0.25 * params.brake_rear_max;
    brake_raw = {bf, bf, br, br};
  } else if (is_braking) {
    double F_b = F_coast - F_des;

    // If rear slip angle |alpha_r| rises during trail-braking, gently ease forward load transfer
    if (std::abs(alpha_r) > 0.070) {
      const double ease = std::clamp(1.0 - (std::abs(alpha_r) - 0.070) / 0.045, 0.40, 1.0);
      F_b *= ease;
    }

    double ay_ahead = 0.0;
    const double look_m = std::max(vx, 1.0) * params.brake_ay_preview;
    for (double ds_a = 0.0; ds_a <= look_m; ds_a += 2.0) {
      const double vp = Interp(v_prof_, s + ds_a);
      ay_ahead = std::max(ay_ahead, vp * vp * std::abs(Interp(kappa_, s + ds_a)));
    }
    const double ay = std::max(ay_meas, ay_ahead);

    const double ax_est = std::max(std::min(a_cmd, 0.0), -AxBrakeMax(params, veh, vx));
    const double Fz0f = veh.m * veh.g * veh.b / veh.L;
    const double Fz0r = veh.m * veh.g * veh.a / veh.L;
    const double Fzf = Fz0f + 0.5 * veh.rho * veh.ClfA * vx * vx - veh.m * ax_est * veh.h / veh.L;
    const double Fzr = std::max(Fz0r + 0.5 * veh.rho * veh.ClrA * vx * vx + veh.m * ax_est * veh.h / veh.L, 500.0);
    const double muf = std::max(veh.mu0_f * (1.0 + veh.mu1_f * (Fzf - Fz0f) / Fz0f), 0.5);
    const double mur = std::max(veh.mu0_r * (1.0 + veh.mu1_r * (Fzr - Fz0r) / Fz0r), 0.5);

    const double Ff_tot = params.abs_scale * muf * Fzf;
    const double Fr_tot = params.abs_scale * mur * Fzr;
    const double Fyf = veh.m * ay * veh.b / veh.L;
    const double Fyr = veh.m * ay * veh.a / veh.L;

    const double bar_per_N_f = rw_f_est_ / (2.0 * veh.K_brake_f * brake_eff_) / 1e5;
    const double bar_per_N_r = veh.Rw / (2.0 * veh.K_brake_r * brake_eff_) / 1e5;
    const double Ff_hw_max = params.brake_front_max / std::max(bar_per_N_f, 1e-9);
    const double Fr_hw_max = params.brake_rear_max / std::max(bar_per_N_r, 1e-9);

    const double Ff_max = std::max(std::sqrt(std::max(Ff_tot * Ff_tot - Fyf * Fyf, 0.0)), 0.55 * Ff_tot);
    // Drop rear brake contribution if |alpha_r| grows past 3.2 deg so rear tyres keep lateral grip
    const double ar_rear_guard = std::clamp(1.0 - (std::abs(alpha_r) - 0.055) / 0.035, 0.0, 1.0);
    const double Fr_tyre = ar_rear_guard * std::max(
        params.brake_rear_margin * std::sqrt(std::max(Fr_tot * Fr_tot - Fyr * Fyr, 0.0)) + F_coast, 0.0);
    const double Fr_max = std::min(Fr_tyre, Fr_hw_max);

    const double overspeed = std::max(vx - v_ref, 0.0);
    const double min_k_steer = std::clamp(0.45 + 0.15 * overspeed, 0.45, 0.90);
    const double steer_use = std::abs(cmd.steer) / std::max(params.steer_limit, 0.05);
    const double k_steer = std::clamp((1.0 - steer_use) / 0.35, min_k_steer, 1.0);
    const double Ff_cap = std::min(k_steer * Ff_max, Ff_hw_max);

    double bias_f = params.brake_bias_front;
    if (params.dynamic_brake_bias) {
      const double denom = Ff_cap + Fr_max;
      bias_f = (denom > 100.0) ? std::clamp(Ff_cap / denom + bias_adapt_, 0.48, 0.92) : 0.80;
    }

    double Ff = std::min(bias_f * F_b, Ff_cap);
    double Fr = std::min(F_b - Ff, Fr_max);
    Ff = std::min(F_b - Fr, Ff_cap);
    if (Ff + Fr < F_b - 50.0) brake_saturated = true;

    const double bf = std::min(Ff * bar_per_N_f, params.brake_front_max);
    const double br = std::min(Fr * bar_per_N_r, params.brake_rear_max);
    brake_raw = {bf, bf, br, br};
  }

  if (esp_wheel == 0 || esp_wheel == 1) {
    brake_raw[static_cast<std::size_t>(esp_wheel)] = std::min(
        brake_raw[static_cast<std::size_t>(esp_wheel)] + esp_bar, params.brake_front_max);
  }

  const std::array<double, 4> b_max{params.brake_front_max, params.brake_front_max,
                                    params.brake_rear_max, params.brake_rear_max};
  std::array<double, 4> brake_out = brake_raw;
  double slip_brk_max = 0.0;

  for (std::size_t w_i = 0; w_i < 4; ++w_i) {
    const bool sensor_ok = (w_i < 2) ? have_front_wheels : have_rear_wheels;
    if (params.abs_enable && !reverse_hold && sensor_ok && vx > 5.0 && brake_raw[w_i] > 1.0) {
      const double v_ref_w = std::max(v_wheel[w_i], 3.0);
      const double slip_b = (v_ref_w - omega[w_i] * rw_arr[w_i]) / v_ref_w;
      const double slip_dot = (dt > 1e-4) ? std::clamp((slip_b - prev_slip_b_[w_i]) / dt, -20.0, 20.0) : 0.0;
      prev_slip_b_[w_i] = slip_b;
      slip_brk_max = std::max(slip_brk_max, slip_b);
      const double err = slip_b - params.abs_slip_target;
      if (dt > 0.0) {
        if (err > 0.0) {
          abs_int_[w_i] = std::clamp(abs_int_[w_i] + params.abs_ki * err * dt, 0.0, 0.92);
        } else {
          abs_int_[w_i] = std::max(0.0, abs_int_[w_i] + params.abs_ki * 1.8 * err * dt);
        }
      }
      const double kd_term = (slip_b > 0.08) ? std::min(params.abs_kd * std::max(slip_dot, 0.0), 0.30) : 0.0;
      const double red = std::clamp(params.abs_kp * std::max(err, 0.0) + kd_term + abs_int_[w_i], 0.0, 0.96);
      if (red > 0.10) brake_saturated = true;
      brake_out[w_i] = std::clamp(brake_raw[w_i] * (1.0 - red), 0.0, b_max[w_i]);
    } else {
      if (dt > 0.0) abs_int_[w_i] = std::max(0.0, abs_int_[w_i] - 6.0 * dt);
      prev_slip_b_[w_i] = 0.0;
      brake_out[w_i] = std::clamp(brake_raw[w_i], 0.0, b_max[w_i]);
    }
  }

  if (dt > 0.0 && !reverse_hold) {
    const double a_hi = AxDriveMax(params, veh, vx) + 2.0;
    const double a_lo = -AxBrakeMax(params, veh, vx) - 2.0;
    // Drive side keeps the v4.4.3 condition: inhibiting it on pedal/TC saturation cost 0.19 s/lap on the
    // identified testbed (the bounded +2 m/s^2 exit bias is validated on track: 18 laps, 0 spins).
    const bool allow_up = (a_cmd < a_hi);
    const bool allow_down = (!brake_saturated) && (a_cmd > a_lo);
    if ((e_v >= 0.0 && allow_up) || (e_v < 0.0 && allow_down)) {
      int_lon_ += e_v * dt;
    }
    const double int_max = params.lon_int_limit / std::max(params.lon_ki, 1e-4);
    int_lon_ = std::clamp(int_lon_, -int_max, int_max);
  }

  cmd.brake_fl = brake_out[0];
  cmd.brake_fr = brake_out[1];
  cmd.brake_rl = brake_out[2];
  cmd.brake_rr = brake_out[3];

  // Record per-bin telemetry for ILC lap-to-lap speed learning
  double ilc_mean = 1.0;
  if (!ilc_scale_.empty() && vx > 8.0 && std::isfinite(s) && length_ > 0.0) {
    const std::size_t nb = ilc_scale_.size();
    const double bin_f = std::clamp((s / length_) * static_cast<double>(nb), 0.0, static_cast<double>(nb) - 1e-9);
    const std::size_t bi = std::min(static_cast<std::size_t>(bin_f), nb - 1);
    ilc_visited_[bi] = 1;
    ilc_max_ar_[bi] = std::max(ilc_max_ar_[bi], std::abs(alpha_r));
    ilc_max_af_[bi] = std::max(ilc_max_af_[bi], std::abs(alpha_f));
    ilc_max_ey_[bi] = std::max(ilc_max_ey_[bi], std::abs(e_y));
    if (is_braking) ilc_max_sbf_[bi] = std::max(ilc_max_sbf_[bi], sf_live);
    if (st.track_limit_any) ilc_offtrack_[bi] = 1;
    double acc_sc = 0.0;
    for (double sc : ilc_scale_) acc_sc += sc;
    ilc_mean = acc_sc / static_cast<double>(nb);
  }

  diag_ = Diagnostics{s,           e_y,      e_psi,       kappa_here,  v_ref,    a_cmd,          dt,
                      steer_ff,    steer_fb, mpc_ms,      beta,        alpha_r,  pred_ar_max,    slip_drv,
                      slip_brk_max, esp_bar, rw_f_est_,   rw_r_est_,   brake_eff_, bias_adapt_,
                      ilc_lap_count_, ilc_mean, admm_iters, override_w, fault_count_};
  // v4.4: final output guard (NaN/Inf -> safe command + state recovery; ranges + throttle/brake exclusivity)
  return FinalizeCommand(cmd, vx);
}

}  // namespace control
