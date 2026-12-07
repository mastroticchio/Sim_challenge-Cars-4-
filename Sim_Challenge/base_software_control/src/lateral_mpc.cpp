#include "control/lateral_mpc.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <chrono>
#include <cmath>

namespace control {

namespace {

constexpr double kPi = 3.14159265358979323846;

// v4.4: closed-form wrap (the old while-loops never terminated on +-Inf -> RT thread hang).
double WrapAngle(double a) {
  if (!std::isfinite(a)) return 0.0;
  return std::remainder(a, 2.0 * kPi);
}

bool AllFinite(const double* v, int n) {
  for (int i = 0; i < n; ++i) {
    if (!std::isfinite(v[i])) return false;
  }
  return true;
}

}  // namespace

void LateralMpc::Reset() {
  u_hist_.fill(0.0);
  dt_hist_.fill(0.01);
  u_plan_.fill(0.0);
  z_admm_prev_.fill(0.0);
  y_admm_prev_.fill(0.0);
  admm_warm_valid_ = false;
  w_em_hold_ = 0.0;
  u_prev_ = 0.0;
  delta_int_est_ = 0.0;
  initialized_ = false;
  low_speed_mode_ = true;
}

void LateralMpc::ResetToSteer(double u) {
  Reset();
  const double u0 = std::isfinite(u) ? std::clamp(u, -cfg.steer_max, cfg.steer_max) : 0.0;
  u_hist_.fill(u0);
  u_plan_.fill(u0);
  u_prev_ = u0;
  delta_int_est_ = u0;
  initialized_ = true;
}

double LateralMpc::DelayedCommand(double td) const {
  double age = 0.0;
  for (int i = MpcConfig::kDelayHist - 1; i >= 0; --i) {
    age += std::clamp(dt_hist_[i], 1e-4, 0.15);
    if (age >= td) return u_hist_[i];
  }
  return u_hist_[0];
}

double LateralMpc::ComputeNonlinearSteerFF(double vx, double ax, double kappa) const {
  const double vx_e = std::max(vx, 6.0);
  const double ay = vx_e * vx_e * kappa;
  const double Fz0f = geom.m * geom.g * geom.lr / geom.L;
  const double Fz0r = geom.m * geom.g * geom.lf / geom.L;
  const double Fzf = std::max(Fz0f + 0.5 * geom.rho * geom.ClfA * vx_e * vx_e - geom.m * ax * geom.h / geom.L, 400.0);
  const double Fzr = std::max(Fz0r + 0.5 * geom.rho * geom.ClrA * vx_e * vx_e + geom.m * ax * geom.h / geom.L, 400.0);

  const double muf = std::max(cfg.df0 + cfg.df1 * (Fzf - Fz0f) / Fz0f, 0.70) * cfg.tyre_scale;
  const double mur = std::max(cfg.dr0 + cfg.dr1 * (Fzr - Fz0r) / Fz0r, 0.70) * cfg.tyre_scale;
  const double Df = muf * Fzf;
  const double Dr = mur * Fzr;

  const double Fyf_req = geom.m * ay * geom.lr / geom.L;
  const double Fyr_req = geom.m * ay * geom.lf / geom.L;

  // Invert D * sin(C * atan(B * alpha)): clamp argument within invertible monotonic branch
  const double rf = std::clamp(Fyf_req / std::max(Df, 1.0), -0.95, 0.95);
  const double rr = std::clamp(Fyr_req / std::max(Dr, 1.0), -0.95, 0.95);

  const double af = std::tan(std::asin(rf) / cfg.Cf) / cfg.Bf;
  const double ar = std::tan(std::asin(rr) / cfg.Cr) / cfg.Br;
  return std::clamp(geom.L * kappa + af - ar, -cfg.steer_max, cfg.steer_max);
}

LateralMpc::State5 LateralMpc::Dynamics(const State5& x, double u, double vx, double ax, double kappa) const {
  const double ey = x[0];
  const double epsi = x[1];
  const double vy = x[2];
  const double r = x[3];
  const double delta = x[4];

  const double vx_e = std::max(vx, 6.0);
  const double Fz0f = geom.m * geom.g * geom.lr / geom.L;
  const double Fz0r = geom.m * geom.g * geom.lf / geom.L;
  const double Fzf = std::max(Fz0f + 0.5 * geom.rho * geom.ClfA * vx_e * vx_e - geom.m * ax * geom.h / geom.L, 400.0);
  const double Fzr = std::max(Fz0r + 0.5 * geom.rho * geom.ClrA * vx_e * vx_e + geom.m * ax * geom.h / geom.L, 400.0);

  // Mild combined-slip lateral derating under heavy longitudinal acceleration/braking
  const double ax_norm = std::clamp(std::abs(ax) / 28.0, 0.0, 0.70);
  const double comb_scale = std::sqrt(std::max(1.0 - 0.55 * ax_norm * ax_norm, 0.65));

  const double Df = comb_scale * cfg.tyre_scale * Fzf * std::max(cfg.df0 + cfg.df1 * (Fzf - Fz0f) / Fz0f, 0.70);
  const double Dr = comb_scale * cfg.tyre_scale * Fzr * std::max(cfg.dr0 + cfg.dr1 * (Fzr - Fz0r) / Fz0r, 0.70);

  const double af = delta - std::atan2(vy + geom.lf * r, vx_e);
  const double ar = -std::atan2(vy - geom.lr * r, vx_e);

  // Monotonic-saturated Magic Formula (C_eff <= 1.35 with matched initial slope B*C) so open-loop
  // horizon rollouts remain well-posed past the peak, while matching exact Pacejka inside |alpha| <= 5.5 deg!
  constexpr double kCmono = 1.32;
  const double Bf_m = cfg.Bf * cfg.Cf / kCmono;
  const double Br_m = cfg.Br * cfg.Cr / kCmono;
  const double Fyf = Df * std::sin(kCmono * std::atan(Bf_m * af));
  const double Fyr = Dr * std::sin(kCmono * std::atan(Br_m * ar));

  const double metric = 1.0 / std::clamp(1.0 - kappa * ey, 0.50, 1.50);
  const double cos_d = std::cos(delta);
  const double sin_epsi = std::sin(epsi);
  const double cos_epsi = std::cos(epsi);

  State5 dx{};
  dx[0] = vx_e * sin_epsi + vy * cos_epsi;
  dx[1] = r - kappa * metric * (vx_e * cos_epsi - vy * sin_epsi);
  dx[2] = (Fyf * cos_d + Fyr) / geom.m - vx_e * r;
  dx[3] = (geom.lf * Fyf * cos_d - geom.lr * Fyr) / cfg.Iz;
  dx[4] = std::clamp((u - delta) / std::max(cfg.steer_tau, 0.005), -cfg.steer_rate_max, cfg.steer_rate_max);
  return dx;
}

LateralMpc::State5 LateralMpc::IntegrateRK2(const State5& x, double u, double dt, double vx, double ax,
                                            double kappa) const {
  const State5 k1 = Dynamics(x, u, vx, ax, kappa);
  State5 xm{};
  for (int i = 0; i < 5; ++i) xm[i] = x[i] + 0.5 * dt * k1[i];
  xm[4] = std::clamp(xm[4], -cfg.steer_max, cfg.steer_max);
  const State5 k2 = Dynamics(xm, u, vx, ax, kappa);
  State5 xn{};
  for (int i = 0; i < 5; ++i) xn[i] = x[i] + dt * k2[i];
  xn[1] = WrapAngle(xn[1]);
  xn[4] = std::clamp(xn[4], -cfg.steer_max, cfg.steer_max);
  return xn;
}

MpcResult LateralMpc::StepWithCallback(const MpcInputState& st, double dt_ctrl_in, const HorizonCallback& query) {
  const auto t_start = std::chrono::steady_clock::now();
  constexpr int N = MpcConfig::kN;
  const double dt_ctrl = std::isfinite(dt_ctrl_in) ? dt_ctrl_in : 0.0;

  // v4.4: fault output = hold the last valid command (never NaN, never a jump to 0).
  auto fault_result = [&](bool reset) {
    const double u_hold = std::isfinite(u_prev_) ? std::clamp(u_prev_, -cfg.steer_max, cfg.steer_max) : 0.0;
    if (reset) ResetToSteer(u_hold);
    MpcResult r{};
    r.steer_cmd = u_hold;
    r.steer_ff0 = u_hold;
    r.pred_ey_0 = std::isfinite(st.e_y) ? st.e_y : 0.0;
    r.qp_converged = false;
    r.fault = true;
    r.solve_time_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();
    return r;
  };

  // v4.4: input guard. Invalid inputs leave the internal state untouched (no NaN latching).
  const double in_vals[] = {st.s, st.e_y, st.e_psi, st.vx, st.vy, st.yaw_rate, st.ax,
                            st.has_delta_meas ? st.delta_meas : 0.0};
  if (!AllFinite(in_vals, 8)) {
    return fault_result(false);
  }
  // Internal state already corrupted (should never happen): full reset around the held command.
  if (!std::isfinite(u_prev_) || !std::isfinite(delta_int_est_) || !std::isfinite(w_em_hold_)) {
    u_prev_ = 0.0;
    return fault_result(true);
  }

  // Track internal road-wheel angle if the measurement is unavailable
  if (st.has_delta_meas) {
    delta_int_est_ = std::clamp(st.delta_meas, -2.0 * cfg.steer_max, 2.0 * cfg.steer_max);
  } else if (dt_ctrl > 1e-4) {
    // v4.4: drive the dead-reckoning with the command the actuator applies now (issued td ago),
    // not with the oldest history entry.
    const double u_act = DelayedCommand(std::clamp(cfg.steer_delay_s, 0.0, 0.12));
    const double rate = std::clamp((u_act - delta_int_est_) / std::max(cfg.steer_tau, 0.005),
                                   -cfg.steer_rate_max, cfg.steer_rate_max);
    delta_int_est_ = std::clamp(delta_int_est_ + rate * dt_ctrl, -cfg.steer_max, cfg.steer_max);
  }

  MpcHorizonPoint hp0{};
  query(st.s, hp0);
  const double ff_now = ComputeNonlinearSteerFF(st.vx, st.ax, hp0.kappa);
  if (!std::isfinite(ff_now)) {
    return fault_result(false);
  }

  if (!initialized_) {
    u_hist_.fill(ff_now);
    dt_hist_.fill(dt_ctrl > 1e-4 ? std::clamp(dt_ctrl, 1e-4, 0.15) : 0.01);
    u_plan_.fill(ff_now);
    z_admm_prev_.fill(0.0);
    y_admm_prev_.fill(0.0);
    admm_warm_valid_ = false;
    u_prev_ = ff_now;
    initialized_ = true;
  }

  // Zero-elapsed-time guard (MPC-6): hold previous steering command without perturbing delay history or rates.
  if (dt_ctrl <= 1e-4) {
    return MpcResult{u_prev_, ff_now, st.e_y, 0.0, 0.0, 0, w_em_hold_, true, false};
  }

  // v4.4: the newest history command (issued at the previous step) has been held for the interval that
  // just elapsed (dt_ctrl), not for the previous one: re-pair it before the Smith-predictor rollout.
  dt_hist_[MpcConfig::kDelayHist - 1] = std::clamp(dt_ctrl, 1e-4, 0.15);

  auto push_delay_hist = [&](double u_val, double dt_val) {
    if (dt_val <= 1e-4) return;
    for (int i = 0; i < MpcConfig::kDelayHist - 1; ++i) {
      u_hist_[i] = u_hist_[i + 1];
      dt_hist_[i] = dt_hist_[i + 1];
    }
    u_hist_[MpcConfig::kDelayHist - 1] = u_val;
    dt_hist_[MpcConfig::kDelayHist - 1] = std::clamp(dt_val, 1e-4, 0.15);
  };

  // Low-speed kinematic + preview law during standing start.
  // v4.4: hysteresis (enter < 7.0 m/s, exit > 8.0 m/s, was a hard switch at 7.5 m/s) and the kinematic
  // command is rate-limited at the actuator rate, so the two laws cannot chatter / jump.
  if (low_speed_mode_) {
    if (st.vx > 8.0) low_speed_mode_ = false;
  } else if (st.vx < 7.0) {
    low_speed_mode_ = true;
  }
  if (low_speed_mode_) {
    // Decay override hold even below 8 m/s so it never stays latched until the car speeds back up (MPC-4).
    w_em_hold_ = std::max(0.0, w_em_hold_ - dt_ctrl / 0.35);
    const double du_kin = cfg.steer_rate_max * dt_ctrl;
    double u_kin = std::clamp(
        geom.L * hp0.kappa - 0.18 * st.e_y - 0.55 * st.e_psi, -cfg.steer_max, cfg.steer_max);
    u_kin = std::clamp(u_kin, u_prev_ - du_kin, u_prev_ + du_kin);
    push_delay_hist(u_kin, dt_ctrl);
    u_plan_.fill(u_kin);
    admm_warm_valid_ = false;
    u_prev_ = u_kin;
    return MpcResult{u_kin, ff_now, st.e_y, 0.0, 0.0, 0, w_em_hold_, true, false};
  }

  // Compute real rear slip angle early so recovery damping/ey-clamping can prevent post-override full-lock reversals
  const double ar_now = -std::atan2(st.vy - geom.lr * st.yaw_rate, std::max(st.vx, 7.5));
  const double w_em_raw = (std::abs(ar_now) > 0.130)
                              ? std::clamp((std::abs(ar_now) - 0.130) / 0.080, 0.0, 1.0)
                              : 0.0;
  if (w_em_raw > w_em_hold_) {
    w_em_hold_ = w_em_raw;
  } else if (dt_ctrl > 1e-4) {
    // Smooth 0.35s decay after |alpha_r| drops below 7.45 deg (prevents abrupt MPC re-entry ping-pong)
    w_em_hold_ = std::max(0.0, w_em_hold_ - dt_ctrl / 0.35);
  }
  const bool in_recovery = (w_em_hold_ > 0.02) || (std::abs(ar_now) > 0.085);
  // During slip recovery, clamp lateral offset fed to MPC so a large off-line excursion re-joins smoothly
  // instead of commanding full opposite lock (-0.32 rad) back toward the line!
  const double ey_eff = in_recovery ? std::clamp(st.e_y, -1.5, 1.5) : st.e_y;

  // =========================================================================================
  // 1) RATE-INDEPENDENT SMITH-PREDICTOR ROLLOUT ACROSS THE ACTUATOR + ROS DELAY PIPELINE
  // =========================================================================================
  State5 x_hat{ey_eff, st.e_psi, st.vy, st.yaw_rate, delta_int_est_};
  double s_hat = st.s;
  double vx_hat = std::max(st.vx, 7.5);
  {
    const double td = std::clamp(cfg.steer_delay_s, 0.0, 0.12);
    if (td > 1e-5) {
      // Walk backward from newest history entry to collect segments totaling exactly td seconds
      double rem = td;
      int start_idx = MpcConfig::kDelayHist - 1;
      double first_dt = 0.0;
      for (int i = MpcConfig::kDelayHist - 1; i >= 0; --i) {
        const double seg = std::clamp(dt_hist_[i], 1e-4, 0.15);
        if (seg >= rem) {
          start_idx = i;
          first_dt = rem;
          rem = 0.0;
          break;
        }
        rem -= seg;
        start_idx = i;
        first_dt = seg;
      }
      auto integrate_delay_step = [&](double u_d, double dt_d) {
        if (dt_d < 1e-5) return;
        MpcHorizonPoint hpd{};
        query(s_hat, hpd);
        x_hat = IntegrateRK2(x_hat, u_d, 0.5 * dt_d, vx_hat, st.ax, hpd.kappa);
        x_hat = IntegrateRK2(x_hat, u_d, 0.5 * dt_d, vx_hat, st.ax, hpd.kappa);
        const double metric = 1.0 / std::clamp(1.0 - hpd.kappa * x_hat[0], 0.5, 1.5);
        s_hat += (vx_hat * std::cos(x_hat[1]) - x_hat[2] * std::sin(x_hat[1])) * metric * dt_d;
        vx_hat = std::max(vx_hat + st.ax * dt_d, 7.5);
      };
      // If td exceeds total buffered history (e.g. >1.2 kHz), cover uncovered tail using u_hist_[0] (MPC-5).
      if (rem > 1e-5) {
        integrate_delay_step(u_hist_[0], rem);
      }
      // Integrate forward in chronological order from start_idx .. kDelayHist-1
      for (int i = start_idx; i < MpcConfig::kDelayHist; ++i) {
        const double dt_d = (i == start_idx) ? first_dt : std::clamp(dt_hist_[i], 1e-4, 0.15);
        integrate_delay_step(u_hist_[i], dt_d);
      }
    }
  }

  // =========================================================================================
  // 2) PRECOMPUTE HORIZON REFERENCE POINTS (N + 1 nodes, dt_mpc = 0.04s -> 1.00s ahead)
  // =========================================================================================
  std::array<MpcHorizonPoint, N + 1> hpts{};
  std::array<double, N> u_ff{};
  {
    double s_cur = s_hat;
    double v_cur = vx_hat;
    for (int k = 0; k <= N; ++k) {
      query(s_cur, hpts[k]);
      // Smoothly blend predicted speed from current vx_hat toward v_prof along the horizon
      const double blend = std::min(1.0, k * 0.18);
      const double v_node = std::max((1.0 - blend) * v_cur + blend * hpts[k].vx_ref, 7.5);
      hpts[k].vx_ref = v_node;
      if (k < N) {
        u_ff[k] = ComputeNonlinearSteerFF(v_node, hpts[k].ax_ref, hpts[k].kappa);
      }
      s_cur += v_node * cfg.dt_mpc;
      v_cur = std::max(v_cur + hpts[k].ax_ref * cfg.dt_mpc, 7.5);
    }
  }

  // High-speed damping (1.0x below 28 m/s -> 2.4x at 73 m/s) suppresses the 3.8-4.0 Hz lateral oscillation!
  const double dt_eff = std::clamp(dt_ctrl, 0.001, 0.100);
  const double v_damp = 1.0 + 1.4 * std::clamp((vx_hat - 28.0) / 45.0, 0.0, 1.0);
  const double w_du_eff = cfg.w_du * v_damp;
  const double w_d2u_eff = cfg.w_d2u * v_damp;
  const double du_max_0 = cfg.steer_rate_max * std::clamp(dt_eff * 1.5, 0.005, 0.080);
  const double du_max_k = cfg.steer_rate_max * cfg.dt_mpc;

  // Construct a closed-loop stabilized warm-start u_bar along the horizon (prevents open-loop
  // divergence of an oversteering vehicle over a 1.0s horizon!), blended with previous MPC solution.
  std::array<double, N> u_bar{};
  {
    State5 xs = x_hat;
    double u_last = u_prev_;
    const double du_lim = cfg.steer_rate_max * cfg.dt_mpc;
    for (int k = 0; k < N; ++k) {
      const double vx_k = std::max(hpts[k].vx_ref, 7.5);
      const double e_gam = xs[1] + xs[2] / vx_k;
      const double ar_k = -std::atan2(xs[2] - geom.lr * xs[3], vx_k);
      // Mild stabilizing feedback around nonlinear feedforward + slip guard
      const double gain_k = geom.L / (vx_k * vx_k + 25.0);
      double u_stab = u_ff[k] - gain_k * (6.0 * xs[0] + 5.0 * vx_k * e_gam) - 0.35 * ar_k;
      u_stab = std::clamp(u_stab, -cfg.steer_max, cfg.steer_max);
      const int k_prev = std::min(k + (dt_ctrl > 1e-4 ? 1 : 0), N - 1);
      // Blend previous shifted MPC plan with stabilizing rollout if previous plan stayed close
      const double u_cand = 0.55 * u_plan_[k_prev] + 0.45 * u_stab;
      // v4.4: k = 0 limited to the same rate window as the hard k = 0 QP row (u_prev_ +- du_max_0), so the
      // trust region (u_bar0 +- 0.08) and the rate row can never be disjoint.
      const double lim_k = (k == 0) ? du_max_0 : du_lim;
      u_bar[k] = std::clamp(u_cand, u_last - lim_k, u_last + lim_k);
      u_bar[k] = std::clamp(u_bar[k], -cfg.steer_max, cfg.steer_max);
      u_last = u_bar[k];

      const double sub_dt = 0.25 * cfg.dt_mpc;
      for (int s_i = 0; s_i < 4; ++s_i) {
        xs = IntegrateRK2(xs, u_bar[k], sub_dt, vx_k, hpts[k].ax_ref, hpts[k].kappa);
      }
    }
  }

  // =========================================================================================
  // 3) SEQUENTIAL REAL-TIME ITERATIONS (NONLINEAR ROLLOUT + CRANK-NICOLSON LTV + ADMM QP)
  // =========================================================================================
  using Mat5 = Eigen::Matrix<double, 5, 5>;
  using Vec5 = Eigen::Matrix<double, 5, 1>;
  using MatN = Eigen::Matrix<double, N, N>;
  using VecN = Eigen::Matrix<double, N, 1>;
  using RowVecN = Eigen::Matrix<double, 1, N>;
  constexpr int M = 4 * N;  // [u bounds (N), du bounds (N), alpha_r bounds (N), track-limit bounds (N)]
  using MatMN = Eigen::Matrix<double, M, N>;
  using VecM = Eigen::Matrix<double, M, 1>;

  const double Fz0f = geom.m * geom.g * geom.lr / geom.L;
  const double Fz0r = geom.m * geom.g * geom.lf / geom.L;

  VecM z_admm = VecM::Zero();
  VecM y_admm = VecM::Zero();
  bool admm_warm = false;
  if (admm_warm_valid_) {
    // Inter-sample ADMM warm-start: Blocks 0, 2, 3 shift uniformly by sh=1; Block 1 row N+0 is absolute
    // steering u_0 (unlike rows N+k, k>=1 which are increments du_k), so initialize z(N+0) from u_0 (MPC-2).
    const int sh = 1;
    for (int blk : {0, 2, 3}) {
      const int base = blk * N;
      for (int k = 0; k < N; ++k) {
        const int src = std::min(k + sh, N - 1);
        z_admm(base + k) = z_admm_prev_[base + src];
        y_admm(base + k) = y_admm_prev_[base + src];
      }
    }
    z_admm(N + 0) = z_admm_prev_[sh];
    y_admm(N + 0) = 0.0;
    for (int k = 1; k < N; ++k) {
      const int src = std::min(k + sh, N - 1);
      z_admm(N + k) = z_admm_prev_[N + src];
      y_admm(N + k) = y_admm_prev_[N + src];
    }
    admm_warm = true;
  }
  double pred_alpha_r_peak = 0.0;
  int total_admm_iters = 0;
  bool qp_converged = false;
  bool num_fault = !AllFinite(x_hat.data(), 5) || !std::isfinite(s_hat) || !std::isfinite(vx_hat);

  const int n_rti = num_fault ? 0 : std::clamp(cfg.rti_iters, 1, 3);
  for (int rti = 0; rti < n_rti; ++rti) {
    qp_converged = false;
    // a) Exact nonlinear rollout along u_bar (4 RK2 substeps of 10 ms per 40 ms horizon step)
    std::array<State5, N + 1> x_bar{};
    x_bar[0] = x_hat;
    for (int k = 0; k < N; ++k) {
      State5 xc = x_bar[k];
      const double sub_dt = 0.25 * cfg.dt_mpc;
      for (int s_i = 0; s_i < 4; ++s_i) {
        xc = IntegrateRK2(xc, u_bar[k], sub_dt, hpts[k].vx_ref, hpts[k].ax_ref, hpts[k].kappa);
      }
      x_bar[k + 1] = xc;
    }

    // b) Analytical Jacobians & unconditionally stable 2-substep Crank-Nicolson discretization
    std::array<Mat5, N> Ak{};
    std::array<Vec5, N> Bk{};
    const Mat5 I5 = Mat5::Identity();
    const double h_sub = 0.5 * cfg.dt_mpc;

    for (int k = 0; k < N; ++k) {
      const State5& xb = x_bar[k];
      const double ey = xb[0], epsi = xb[1], vy = xb[2], r = xb[3], delta = xb[4];
      const double vx_k = std::max(hpts[k].vx_ref, 7.5);
      const double ax_k = hpts[k].ax_ref;
      const double kap = hpts[k].kappa;

      const double Fzf = std::max(Fz0f + 0.5 * geom.rho * geom.ClfA * vx_k * vx_k - geom.m * ax_k * geom.h / geom.L, 400.0);
      const double Fzr = std::max(Fz0r + 0.5 * geom.rho * geom.ClrA * vx_k * vx_k + geom.m * ax_k * geom.h / geom.L, 400.0);
      const double ax_norm = std::clamp(std::abs(ax_k) / 28.0, 0.0, 0.70);
      const double comb = std::sqrt(std::max(1.0 - 0.55 * ax_norm * ax_norm, 0.65));

      const double Df = comb * cfg.tyre_scale * Fzf * std::max(cfg.df0 + cfg.df1 * (Fzf - Fz0f) / Fz0f, 0.70);
      const double Dr = comb * cfg.tyre_scale * Fzr * std::max(cfg.dr0 + cfg.dr1 * (Fzr - Fz0r) / Fz0r, 0.70);

      const double af = delta - std::atan2(vy + geom.lf * r, vx_k);
      const double ar = -std::atan2(vy - geom.lr * r, vx_k);

      constexpr double kCmono = 1.32;
      const double Bf_m = cfg.Bf * cfg.Cf / kCmono;
      const double Br_m = cfg.Br * cfg.Cr / kCmono;
      const double Baf = Bf_m * af, Bar = Br_m * ar;
      const double Fyf = Df * std::sin(kCmono * std::atan(Baf));
      const double Cf_lin = Df * kCmono * Bf_m;
      const double Cr_lin = Dr * kCmono * Br_m;
      const double Cf_tan = std::max(Cf_lin * std::cos(kCmono * std::atan(Baf)) / (1.0 + Baf * Baf), 0.25 * Cf_lin);
      const double Cr_tan = std::max(Cr_lin * std::cos(kCmono * std::atan(Bar)) / (1.0 + Bar * Bar), 0.25 * Cr_lin);

      const double df_den = vx_k * vx_k + (vy + geom.lf * r) * (vy + geom.lf * r);
      const double dr_den = vx_k * vx_k + (vy - geom.lr * r) * (vy - geom.lr * r);
      const double daf_dvy = -vx_k / df_den;
      const double daf_dr  = -geom.lf * vx_k / df_den;
      const double dar_dvy = -vx_k / dr_den;
      const double dar_dr  = +geom.lr * vx_k / dr_den;

      const double metric = 1.0 / std::clamp(1.0 - kap * ey, 0.50, 1.50);
      const double cos_d = std::cos(delta), sin_d = std::sin(delta);
      const double cos_e = std::cos(epsi), sin_e = std::sin(epsi);
      const double vs_proj = vx_k * cos_e - vy * sin_e;

      Mat5 Ac = Mat5::Zero();
      Ac(0, 1) = vx_k * cos_e - vy * sin_e;
      Ac(0, 2) = cos_e;

      Ac(1, 0) = -kap * kap * metric * metric * vs_proj;
      Ac(1, 1) = kap * metric * (vx_k * sin_e + vy * cos_e);
      Ac(1, 2) = kap * metric * sin_e;
      Ac(1, 3) = 1.0;

      Ac(2, 2) = (Cf_tan * cos_d * daf_dvy + Cr_tan * dar_dvy) / geom.m;
      Ac(2, 3) = (Cf_tan * cos_d * daf_dr + Cr_tan * dar_dr) / geom.m - vx_k;
      Ac(2, 4) = (Cf_tan * cos_d - Fyf * sin_d) / geom.m;

      Ac(3, 2) = (geom.lf * Cf_tan * cos_d * daf_dvy - geom.lr * Cr_tan * dar_dvy) / cfg.Iz;
      Ac(3, 3) = (geom.lf * Cf_tan * cos_d * daf_dr - geom.lr * Cr_tan * dar_dr) / cfg.Iz;
      Ac(3, 4) = geom.lf * (Cf_tan * cos_d - Fyf * sin_d) / cfg.Iz;

      // v4.4: secant (describing-function) linearization of the steering-rate saturation used by the
      // nonlinear rollout: gain 1 while |u - delta| / tau <= steer_rate_max (nominal, unchanged), smoothly
      // reduced to rate_max * tau / |u - delta| when the plan slews into the rate limit.
      const double tau_s = std::max(cfg.steer_tau, 0.005);
      const double inv_tau = 1.0 / tau_s;
      const double du_act = std::abs(u_bar[k] - delta);
      const double sat_lim = cfg.steer_rate_max * tau_s;
      const double sigma = (du_act > sat_lim) ? std::max(sat_lim / du_act, 0.2) : 1.0;
      Ac(4, 4) = -sigma * inv_tau;

      Vec5 Bc = Vec5::Zero();
      Bc(4) = sigma * inv_tau;

      const Mat5 ML = I5 - (0.5 * h_sub) * Ac;
      const Mat5 MR = I5 + (0.5 * h_sub) * Ac;
      const Eigen::PartialPivLU<Mat5> lu(ML);
      const Mat5 M1 = lu.solve(MR);
      const Vec5 N1 = lu.solve(h_sub * Bc);

      Ak[k] = M1 * M1;
      Bk[k] = M1 * N1 + N1;
    }

    // c) Condense sensitivity matrices: x_{k+1} = x_bar_{k+1} + sum_{j <= k} G_{k,j} (u_j - u_bar_j)
    // Store G_k as 5 x N matrix for each step k = 1 .. N
    std::array<Eigen::Matrix<double, 5, N>, N + 1> G{};
    G[0].setZero();
    for (int k = 0; k < N; ++k) {
      G[k + 1] = Ak[k] * G[k];
      G[k + 1].col(k) += Bk[k];
    }

    VecN u_bar_vec;
    for (int k = 0; k < N; ++k) u_bar_vec(k) = u_bar[k];

    // d) Assemble Condensed Hessian H (N x N), gradient g (N x 1), and ADMM constraint matrix C_admm (M x N)
    MatN H = MatN::Identity() * 1e-5;
    VecN g_q = VecN::Zero();
    MatMN C_admm = MatMN::Zero();
    VecM lb = VecM::Zero();
    VecM ub = VecM::Zero();

    pred_alpha_r_peak = 0.0;

    for (int k = 1; k <= N; ++k) {
      const double term_scale = (k == N) ? 3.0 : 1.0;
      const State5& xb = x_bar[k];
      const double vx_k = std::max(hpts[k].vx_ref, 7.5);
      const double kap_k = hpts[k].kappa;
      const Eigen::Matrix<double, 5, N>& Gk = G[k];

      // 1. Lateral error: ey_k = ey0 + row_ey * u (attenuated during slip recovery to prevent opposite-lock snap)
      const RowVecN row_ey = Gk.row(0);
      const double ey0 = xb[0] - row_ey.dot(u_bar_vec);
      const double w_y = (cfg.w_ey / (1.0 + 4.0 * w_em_hold_)) * term_scale;
      H.noalias() += w_y * (row_ey.transpose() * row_ey);
      g_q.noalias() += (w_y * ey0) * row_ey.transpose();

      // 2. Course-angle error: e_gamma = (epsi + vy / vx)
      const RowVecN row_gam = Gk.row(1) + (1.0 / vx_k) * Gk.row(2);
      const double gam_bar = xb[1] + xb[2] / vx_k;
      const double gam0 = gam_bar - row_gam.dot(u_bar_vec);
      const double w_g = cfg.w_course * term_scale;
      H.noalias() += w_g * (row_gam.transpose() * row_gam);
      g_q.noalias() += (w_g * gam0) * row_gam.transpose();

      // 3. Yaw-rate tracking error: r - kap * vx
      const RowVecN row_r = Gk.row(3);
      const double er_bar = xb[3] - kap_k * vx_k;
      const double er0 = er_bar - row_r.dot(u_bar_vec);
      const double w_r = cfg.w_yaw_rate * term_scale;
      H.noalias() += w_r * (row_r.transpose() * row_r);
      g_q.noalias() += (w_r * er0) * row_r.transpose();

      // 4. Rear slip angle: alpha_r = -atan2(vy - lr*r, vx)
      const double vr_lat = xb[2] - geom.lr * xb[3];
      const double ar_bar = -std::atan2(vr_lat, vx_k);
      // Track near-term (next 0.32s = 8 steps) predicted rear slip peak for proactive longitudinal governor
      if (k <= 8) {
        pred_alpha_r_peak = std::max(pred_alpha_r_peak, std::abs(ar_bar));
      }
      const double dr_den = vx_k * vx_k + vr_lat * vr_lat;
      const RowVecN row_ar =
          (-vx_k / dr_den) * Gk.row(2) + (geom.lr * vx_k / dr_den) * Gk.row(3);
      const double ar0 = ar_bar - row_ar.dot(u_bar_vec);
      const double w_ar = cfg.w_alpha_r * term_scale;
      H.noalias() += w_ar * (row_ar.transpose() * row_ar);
      g_q.noalias() += (w_ar * ar0) * row_ar.transpose();

      // Constraint block 3 (rows 2N .. 3N-1): |alpha_r,k| <= alpha_r_limit
      const int idx_ar = 2 * N + (k - 1);
      C_admm.row(idx_ar) = row_ar;
      lb(idx_ar) = -cfg.alpha_r_limit - ar0;
      ub(idx_ar) = +cfg.alpha_r_limit - ar0;

      // Constraint block 4 (rows 3N .. 4N-1): ey_min <= ey_k <= ey_max (relaxed during active slip recovery)
      const int idx_ey = 3 * N + (k - 1);
      C_admm.row(idx_ey) = row_ey;
      if (in_recovery && std::abs(st.e_y) > 1.5) {
        lb(idx_ey) = -10.0 - ey0;
        ub(idx_ey) = +10.0 - ey0;
      } else {
        lb(idx_ey) = hpts[k].ey_min - ey0;
        ub(idx_ey) = hpts[k].ey_max - ey0;
      }
    }

    // Input deviation from nonlinear feedforward, speed-scheduled steering rate & jerk penalties + hard bounds
    // (dt_eff, v_damp, w_du_eff, w_d2u_eff, du_max_0, du_max_k computed before the RTI loop)
    for (int k = 0; k < N; ++k) {
      // Feedforward regularization: w_u_ff * (u_k - u_ff_k)^2
      H(k, k) += cfg.w_u_ff;
      g_q(k) -= cfg.w_u_ff * u_ff[k];

      // Rate penalty & hard constraint (rows N .. 2N-1)
      if (k == 0) {
        // Scale k=0 rate weight consistently with actual dt_eff relative to dt_mpc
        const double w0 = std::clamp(cfg.dt_mpc / dt_eff, 1.5, 5.0) * w_du_eff;
        H(0, 0) += w0;
        g_q(0) -= w0 * u_prev_;

        C_admm(N + 0, 0) = 1.0;
        lb(N + 0) = u_prev_ - du_max_0;
        ub(N + 0) = u_prev_ + du_max_0;
      } else {
        H(k, k) += w_du_eff;
        H(k - 1, k - 1) += w_du_eff;
        H(k, k - 1) -= w_du_eff;
        H(k - 1, k) -= w_du_eff;

        C_admm(N + k, k) = 1.0;
        C_admm(N + k, k - 1) = -1.0;
        lb(N + k) = -du_max_k;
        ub(N + k) = +du_max_k;
      }

      // Second-difference (jerk) smoothness penalty: (u_k - 2 u_{k-1} + u_{k-2})^2
      if (k >= 2 && w_d2u_eff > 0.0) {
        RowVecN rj = RowVecN::Zero();
        rj(k) = 1.0; rj(k - 1) = -2.0; rj(k - 2) = 1.0;
        H.noalias() += w_d2u_eff * (rj.transpose() * rj);
      }

      // Hard steering angle saturation + RTI trust-region + rate-consistent front slip anti-understeer bound (MPC-1).
      // Keeping [lo_k, hi_k] strictly inside the forward/neighbor rate-reachable tube prevents QP infeasibility
      // and avoids silently dropping the anti-understeer unwind under deep front slip.
      const double vx_k = std::max(hpts[k].vx_ref, 7.5);
      const double theta_f_k = std::atan2(x_bar[k][2] + geom.lf * x_bar[k][3], vx_k);
      const double ar_k_abs = std::abs(std::atan2(x_bar[k][2] - geom.lr * x_bar[k][3], vx_k));
      const double af_lim = cfg.alpha_f_limit + std::max(ar_k_abs - 0.055, 0.0) * 2.5;
      const double u_lo_af = theta_f_k - af_lim;
      const double u_hi_af = theta_f_k + af_lim;
      double lo_k = std::max(-cfg.steer_max, u_bar[k] - 0.08);
      double hi_k = std::min(+cfg.steer_max, u_bar[k] + 0.08);
      const double r_lo = (k == 0) ? (u_prev_ - du_max_0) : (lb(k - 1) - du_max_k);
      const double r_hi = (k == 0) ? (u_prev_ + du_max_0) : (ub(k - 1) + du_max_k);
      const double feas_lo = std::clamp(std::max(lo_k, r_lo), -cfg.steer_max, cfg.steer_max);
      const double feas_hi = std::clamp(std::min(hi_k, r_hi), -cfg.steer_max, cfg.steer_max);
      if (feas_lo <= feas_hi) {
        lo_k = std::max(lo_k, std::min(u_lo_af, feas_hi));
        hi_k = std::min(hi_k, std::max(u_hi_af, feas_lo));
        if (lo_k > hi_k) {
          lo_k = feas_lo;
          hi_k = feas_hi;
        }
      }
      C_admm(k, k) = 1.0;
      lb(k) = lo_k;
      ub(k) = hi_k;
    }

    // e) Solve Condensed QP with Over-Relaxed OSQP-ADMM + Soft-Penalty Proximal Operator
    constexpr double rho = 30.0;
    constexpr double alpha_rel = 1.6;
    const MatN K_mat = H + rho * (C_admm.transpose() * C_admm);
    const Eigen::LLT<MatN> llt(K_mat);
    if (llt.info() != Eigen::Success) {  // v4.4: never solve with a failed factorization
      num_fault = true;
      break;
    }

    VecN u_sol = u_bar_vec;
    if (!admm_warm) {
      z_admm = C_admm * u_sol;
      y_admm.setZero();
      admm_warm = true;
    }

    const int n_admm = std::clamp(cfg.admm_iters, 10, 80);
    VecM z_old_vec = z_admm;
    for (int it = 0; it < n_admm; ++it) {
      const VecN rhs = -g_q + C_admm.transpose() * (rho * z_admm - y_admm);
      u_sol = llt.solve(rhs);

      const VecM Cu = C_admm * u_sol;
      double r_prim = 0.0;
      const bool chk = ((it + 1) % 5 == 0) && (it >= 9);
      if (chk) z_old_vec = z_admm;
      for (int i = 0; i < M; ++i) {
        const double z_old = z_admm(i);
        const double w_i = alpha_rel * Cu(i) + (1.0 - alpha_rel) * z_old;
        const double v_i = w_i + y_admm(i) / rho;
        const double cl = std::clamp(v_i, lb(i), ub(i));
        double z_new = cl;
        if (i >= 2 * N && i < 3 * N) {
          // Quadratic soft-penalty proximal operator for rear slip-angle bound
          z_new = (rho * v_i + cfg.p_alpha_slack * cl) / (rho + cfg.p_alpha_slack);
        } else if (i >= 3 * N) {
          // Quadratic soft-penalty proximal operator for the track-limit bounds
          z_new = (rho * v_i + cfg.p_border_slack * cl) / (rho + cfg.p_border_slack);
        }
        z_admm(i) = z_new;
        y_admm(i) += rho * (w_i - z_new);
        if (chk) {
          r_prim = std::max(r_prim, std::abs(Cu(i) - z_new));
        }
      }
      ++total_admm_iters;
      if (chk) {
        // KKT dual residual in decision-variable space: ||rho * C^T (z^{k+1} - z^k)||_inf (MPC-3).
        const double r_dual_kkt = (rho * (C_admm.transpose() * (z_admm - z_old_vec))).lpNorm<Eigen::Infinity>();
        if (r_prim < 2e-4 && r_dual_kkt < 5e-3) {
          qp_converged = true;
          break;
        }
      }
    }
    if (!AllFinite(u_sol.data(), N)) {
      num_fault = true;
      break;
    }

    // Project RTI iterate back onto hard steering & rate constraints before the next rollout (MPC-1).
    double u_rt_prev = u_prev_;
    for (int k = 0; k < N; ++k) {
      const double lim = (k == 0) ? du_max_0 : du_max_k;
      double uk = std::clamp(u_sol(k), -cfg.steer_max, cfg.steer_max);
      uk = std::clamp(uk, u_rt_prev - lim, u_rt_prev + lim);
      u_bar[k] = std::clamp(uk, -cfg.steer_max, cfg.steer_max);
      u_rt_prev = u_bar[k];
    }
  }

  // v4.4: numerical fault anywhere in the pipeline -> hold last valid steer and reset the MPC around it.
  if (num_fault || !AllFinite(u_bar.data(), N) || !AllFinite(u_ff.data(), N)) {
    return fault_result(true);
  }

  double u_cmd = std::clamp(u_bar[0], -cfg.steer_max, cfg.steer_max);
  // v4.4: project onto the hard k = 0 rate row (a non-converged ADMM iterate may violate it).
  u_cmd = std::clamp(u_cmd, u_prev_ - du_max_0, u_prev_ + du_max_0);
  const double w_em = w_em_hold_;
  // Emergency countersteer guard with smooth 0.35s decay: blends toward -1.8 * ar_now while w_em_hold_ > 0.
  // v4.4: the target re-acquires the cornering feedforward continuously as |alpha_r| falls from 7.45 deg
  // (c_em = 1, original law) to 4.9 deg (c_em = 0, target = u_ff - 1.8 * ar), so the decay phase no longer
  // pulls the steering toward 0 mid-corner; the plan decays toward the same target (not toward 0) and the
  // blended command is rate-limited at 2x the actuator rate (the plant saturates at 1x anyway).
  if (w_em > 1e-3) {
    const double c_em = std::clamp((std::abs(ar_now) - 0.085) / (0.130 - 0.085), 0.0, 1.0);
    const double u_em = std::clamp(-1.8 * ar_now + (1.0 - c_em) * u_ff[0], -cfg.steer_max, cfg.steer_max);
    u_cmd = std::clamp((1.0 - w_em) * u_cmd + w_em * u_em, -cfg.steer_max, cfg.steer_max);
    const double du_em = 2.0 * cfg.steer_rate_max * dt_eff;
    u_cmd = std::clamp(u_cmd, u_prev_ - du_em, u_prev_ + du_em);
    for (int k = 0; k < N; ++k) {
      const double decay = std::exp(-0.22 * static_cast<double>(k));
      const double tgt_k = (1.0 - c_em) * u_ff[k];
      u_bar[k] = std::clamp((1.0 - w_em) * u_bar[k] + w_em * (tgt_k + (u_cmd - tgt_k) * decay),
                            -cfg.steer_max, cfg.steer_max);
    }
  }

  // Warm start sanity: non-finite -> fault; diverging dual (infeasible/ill-scaled QP) -> cold start next time
  double y_inf = 0.0;
  bool zy_finite = true;
  for (int i = 0; i < M; ++i) {
    if (!std::isfinite(z_admm(i)) || !std::isfinite(y_admm(i))) {
      zy_finite = false;
      break;
    }
    y_inf = std::max(y_inf, std::abs(y_admm(i)));
  }
  if (!std::isfinite(u_cmd) || !zy_finite || !std::isfinite(pred_alpha_r_peak)) {
    return fault_result(true);
  }

  if (dt_ctrl > 1e-4) {
    push_delay_hist(u_cmd, dt_ctrl);
    u_plan_ = u_bar;
    u_prev_ = u_cmd;
    if (w_em > 0.05 || y_inf > 1e6) {
      admm_warm_valid_ = false;
    } else {
      for (int i = 0; i < M; ++i) {
        z_admm_prev_[i] = z_admm(i);
        y_admm_prev_[i] = y_admm(i);
      }
      admm_warm_valid_ = true;
    }
  }

  const auto t_end = std::chrono::steady_clock::now();
  const double ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();
  MpcResult res{u_cmd, u_ff[0], x_hat[0], pred_alpha_r_peak, ms, total_admm_iters, w_em};
  res.qp_converged = qp_converged;
  return res;
}

}  // namespace control
