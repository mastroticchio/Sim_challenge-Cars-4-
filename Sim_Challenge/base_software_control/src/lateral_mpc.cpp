#include "control/lateral_mpc.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <chrono>
#include <cmath>

namespace control {

namespace {

constexpr double kPi = 3.14159265358979323846;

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
  Fyf_est_ = 0.0;
  Fyr_est_ = 0.0;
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
  Fyf_est_ = 0.0;
  Fyr_est_ = 0.0;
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

void LateralMpc::TyreCapacity(double vx, double ax, double& Df, double& Dr) const {
  const double vx_e = std::max(vx, 6.0);
  const double Fz0f = geom.m * geom.g * geom.lr / geom.L;
  const double Fz0r = geom.m * geom.g * geom.lf / geom.L;
  const double Fzf = std::max(Fz0f + 0.5 * geom.rho * geom.ClfA * vx_e * vx_e - geom.m * ax * geom.h / geom.L, 200.0);
  const double Fzr = std::max(Fz0r + 0.5 * geom.rho * geom.ClrA * vx_e * vx_e + geom.m * ax * geom.h / geom.L, 200.0);

  Df = cfg.tyre_scale * Fzf * std::max(cfg.df0 + cfg.df1 * (Fzf - Fz0f) / Fz0f, 0.20);
  Dr = cfg.tyre_scale * Fzr * std::max(cfg.dr0 + cfg.dr1 * (Fzr - Fz0r) / Fz0r, 0.20);

}

double LateralMpc::ComputeNonlinearSteerFF(double vx, double ax, double kappa) const {
  const double vx_e = std::max(vx, 6.0);
  const double ay = vx_e * vx_e * kappa;
  double Df, Dr;
  TyreCapacity(vx, ax, Df, Dr);

  const double Fyf_req = geom.m * ay * geom.lr / geom.L;
  const double Fyr_req = geom.m * ay * geom.lf / geom.L;

  // Invert D * sin(C * atan(B * alpha)): clamp argument within invertible monotonic branch
  const double rf = std::clamp(Fyf_req / std::max(Df, 1.0), -0.95, 0.95);
  const double rr = std::clamp(Fyr_req / std::max(Dr, 1.0), -0.95, 0.95);

  const double af = std::tan(std::asin(rf) / cfg.Cf) / cfg.Bf;
  const double ar = std::tan(std::asin(rr) / cfg.Cr) / cfg.Br;
  return std::clamp(geom.L * kappa + af - ar, -cfg.steer_max, cfg.steer_max);
}

void LateralMpc::ComputeSteadyForces(double af, double ar, double vx, double ax, double& Fyf_ss, double& Fyr_ss,
                                     double& Cf_tan, double& Cr_tan) const {
  double Df, Dr;
  TyreCapacity(vx, ax, Df, Dr);

  // Pacejka Magic Formula (clamped far past peak to avoid sign flip)
  const double af_c = std::clamp(af, -0.35, 0.35);
  const double ar_c = std::clamp(ar, -0.35, 0.35);
  const double Baf = cfg.Bf * af_c;
  const double Bar = cfg.Br * ar_c;
  const double atan_f = std::atan(Baf);
  const double atan_r = std::atan(Bar);

  Fyf_ss = Df * std::sin(cfg.Cf * atan_f);
  Fyr_ss = Dr * std::sin(cfg.Cr * atan_r);

  // Non-negative tangent of the clamped tyre force curve (flat post-peak avoids unstable LTV blow-up).
  const double Cf_lin = Df * cfg.Cf * cfg.Bf;
  const double Cr_lin = Dr * cfg.Cr * cfg.Br;
  Cf_tan = (std::abs(af) < 0.35) ? std::max(Cf_lin * std::cos(cfg.Cf * atan_f) / (1.0 + Baf * Baf), 0.0) : 0.0;
  Cr_tan = (std::abs(ar) < 0.35) ? std::max(Cr_lin * std::cos(cfg.Cr * atan_r) / (1.0 + Bar * Bar), 0.0) : 0.0;
}

LateralMpc::State7 LateralMpc::IntegrateStep(const State7& x, double u, double dt, double vx, double ax,
                                             double kappa) const {
  const double vx_e = std::max(vx, 6.0);

  // Exponential relaxation update for tyre forces
  const double alpha_f_0 = x[4] - std::atan2(x[2] + geom.lf * x[3], vx_e);
  const double alpha_r_0 = -std::atan2(x[2] - geom.lr * x[3], vx_e);
  double Fyf_ss0 = 0.0, Fyr_ss0 = 0.0, dummy_cf = 0.0, dummy_cr = 0.0;
  ComputeSteadyForces(alpha_f_0, alpha_r_0, vx_e, ax, Fyf_ss0, Fyr_ss0, dummy_cf, dummy_cr);

  const double gf_half = (cfg.sigma_f > 1e-4) ? (1.0 - std::exp(-0.5 * dt * vx_e / cfg.sigma_f)) : 1.0;
  const double gr_half = (cfg.sigma_r > 1e-4) ? (1.0 - std::exp(-0.5 * dt * vx_e / cfg.sigma_r)) : 1.0;
  const double Fyf_mid = x[5] + gf_half * (Fyf_ss0 - x[5]);
  const double Fyr_mid = x[6] + gr_half * (Fyr_ss0 - x[6]);

  auto body_deriv = [&](const State7& s, double Fyf, double Fyr) {
    const double metric = 1.0 / std::clamp(1.0 - kappa * s[0], 0.50, 1.50);
    const double cos_d = std::cos(s[4]);
    const double sin_e = std::sin(s[1]);
    const double cos_e = std::cos(s[1]);
    std::array<double, 5> d{};
    d[0] = vx_e * sin_e + s[2] * cos_e;
    d[1] = s[3] - kappa * metric * (vx_e * cos_e - s[2] * sin_e);
    d[2] = (Fyf * cos_d + Fyr) / geom.m - vx_e * s[3];
    d[3] = (geom.lf * Fyf * cos_d - geom.lr * Fyr) / cfg.Iz;
    d[4] = std::clamp((u - s[4]) / std::max(cfg.steer_tau, 0.005), -cfg.steer_rate_max, cfg.steer_rate_max);
    return d;
  };

  // RK2 midpoint for kinematic + rigid-body + steering states
  const auto k1 = body_deriv(x, x[5], x[6]);
  State7 xm = x;
  for (int i = 0; i < 5; ++i) xm[i] = x[i] + 0.5 * dt * k1[i];
  xm[4] = std::clamp(xm[4], -cfg.steer_max, cfg.steer_max);
  xm[5] = Fyf_mid;
  xm[6] = Fyr_mid;

  const auto k2 = body_deriv(xm, Fyf_mid, Fyr_mid);
  State7 xn{};
  for (int i = 0; i < 5; ++i) xn[i] = x[i] + dt * k2[i];
  xn[1] = WrapAngle(xn[1]);
  xn[4] = std::clamp(xn[4], -cfg.steer_max, cfg.steer_max);

  // Second half-step exact exponential relaxation at midpoint slip angles
  const double alpha_f_m = xm[4] - std::atan2(xm[2] + geom.lf * xm[3], vx_e);
  const double alpha_r_m = -std::atan2(xm[2] - geom.lr * xm[3], vx_e);
  double Fyf_ssm = 0.0, Fyr_ssm = 0.0;
  ComputeSteadyForces(alpha_f_m, alpha_r_m, vx_e, ax, Fyf_ssm, Fyr_ssm, dummy_cf, dummy_cr);
  xn[5] = Fyf_mid + gf_half * (Fyf_ssm - Fyf_mid);
  xn[6] = Fyr_mid + gr_half * (Fyr_ssm - Fyr_mid);
  return xn;
}

MpcResult LateralMpc::StepWithCallback(const MpcInputState& st, double dt_ctrl_in, const HorizonCallback& query) {
  const auto t_start = std::chrono::steady_clock::now();
  constexpr int N = MpcConfig::kN;
  const double dt_ctrl = std::isfinite(dt_ctrl_in) ? dt_ctrl_in : 0.0;

  // On fault, hold last valid command and optionally reset internal state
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

  // Check inputs for NaN/Inf
  const double in_vals[] = {st.s, st.e_y, st.e_psi, st.vx, st.vy, st.yaw_rate, st.ax,
                            st.has_delta_meas ? st.delta_meas : 0.0};
  if (!AllFinite(in_vals, 8)) {
    return fault_result(false);
  }
  if (!std::isfinite(u_prev_) || !std::isfinite(delta_int_est_) || !std::isfinite(w_em_hold_) ||
      !std::isfinite(Fyf_est_) || !std::isfinite(Fyr_est_)) {
    u_prev_ = 0.0;
    return fault_result(true);
  }

  // Update steering angle estimate if sensor is missing
  if (st.has_delta_meas) {
    delta_int_est_ = std::clamp(st.delta_meas, -2.0 * cfg.steer_max, 2.0 * cfg.steer_max);
  } else if (dt_ctrl > 1e-4) {
    const double u_act = DelayedCommand(std::clamp(cfg.steer_delay_s, 0.0, 0.12));
    const double rate = std::clamp((u_act - delta_int_est_) / std::max(cfg.steer_tau, 0.005),
                                   -cfg.steer_rate_max, cfg.steer_rate_max);
    delta_int_est_ = std::clamp(delta_int_est_ + rate * dt_ctrl, -cfg.steer_max, cfg.steer_max);
  }

  // Update tyre force relaxation observers from measured slip angles
  {
    const double vx_obs = std::max(st.vx, 6.0);
    const double af_obs = delta_int_est_ - std::atan2(st.vy + geom.lf * st.yaw_rate, vx_obs);
    const double ar_obs = -std::atan2(st.vy - geom.lr * st.yaw_rate, vx_obs);
    double Fyf_ss = 0.0, Fyr_ss = 0.0, d_cf = 0.0, d_cr = 0.0;
    ComputeSteadyForces(af_obs, ar_obs, vx_obs, st.ax, Fyf_ss, Fyr_ss, d_cf, d_cr);
    if (!initialized_ || dt_ctrl <= 1e-4 || st.vx < 6.0) {
      Fyf_est_ = Fyf_ss;
      Fyr_est_ = Fyr_ss;
    } else {
      const double gf = (cfg.sigma_f > 1e-4) ? (1.0 - std::exp(-dt_ctrl * vx_obs / cfg.sigma_f)) : 1.0;
      const double gr = (cfg.sigma_r > 1e-4) ? (1.0 - std::exp(-dt_ctrl * vx_obs / cfg.sigma_r)) : 1.0;
      Fyf_est_ += gf * (Fyf_ss - Fyf_est_);
      Fyr_est_ += gr * (Fyr_ss - Fyr_est_);
    }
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

  if (dt_ctrl <= 1e-4) {
    return MpcResult{u_prev_, ff_now, st.e_y, 0.0, 0.0, 0, w_em_hold_, true, false};
  }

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

  // Low-speed kinematic law (standing start, hysteresis 7..8 m/s)
  if (low_speed_mode_) {
    if (st.vx > 8.0) low_speed_mode_ = false;
  } else if (st.vx < 7.0) {
    low_speed_mode_ = true;
  }
  if (low_speed_mode_) {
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

  // 1) Delay compensation (Smith predictor over steer_delay_s)
  State7 x_hat{ey_eff, st.e_psi, st.vy, st.yaw_rate, delta_int_est_, Fyf_est_, Fyr_est_};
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
        x_hat = IntegrateStep(x_hat, u_d, 0.5 * dt_d, vx_hat, st.ax, hpd.kappa);
        x_hat = IntegrateStep(x_hat, u_d, 0.5 * dt_d, vx_hat, st.ax, hpd.kappa);
        const double metric = 1.0 / std::clamp(1.0 - hpd.kappa * x_hat[0], 0.5, 1.5);
        s_hat += (vx_hat * std::cos(x_hat[1]) - x_hat[2] * std::sin(x_hat[1])) * metric * dt_d;
        vx_hat = std::max(vx_hat + st.ax * dt_d, 7.5);
      };
      if (rem > 1e-5) {
        integrate_delay_step(u_hist_[0], rem);
      }
      for (int i = start_idx; i < MpcConfig::kDelayHist; ++i) {
        const double dt_d = (i == start_idx) ? first_dt : std::clamp(dt_hist_[i], 1e-4, 0.15);
        integrate_delay_step(u_hist_[i], dt_d);
      }
    }
  }

  // 2) Horizon reference points (N + 1 nodes)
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

  const double dt_eff = std::clamp(dt_ctrl, 0.001, 0.100);
  const double w_du_eff = cfg.w_du;
  const double w_d2u_eff = cfg.w_d2u;
  const double du_max_0 = cfg.steer_rate_max * std::clamp(dt_eff * 1.5, 0.005, 0.080);
  const double du_max_k = cfg.steer_rate_max * cfg.dt_mpc;

  // Build stabilized initial steering trajectory u_bar along the horizon
  std::array<double, N> u_bar{};
  std::array<State7, N + 1> warm_states{};
  warm_states[0] = x_hat;
  const double shift = std::clamp(dt_ctrl / cfg.dt_mpc, 0.0, double(N - 1));
  {
    State7 xs = x_hat;
    double u_last = u_prev_;
    const double du_lim = cfg.steer_rate_max * cfg.dt_mpc;
    for (int k = 0; k < N; ++k) {
      const double vx_k = std::max(hpts[k].vx_ref, 7.5);
      const double e_gam = xs[1] + xs[2] / vx_k;
      const double ar_k = -std::atan2(xs[2] - geom.lr * xs[3], vx_k);
      const double gain_k = geom.L / (vx_k * vx_k + 25.0);
      double u_stab = u_ff[k] - gain_k * (6.0 * xs[0] + 5.0 * vx_k * e_gam) - 0.35 * ar_k;
      u_stab = std::clamp(u_stab, -cfg.steer_max, cfg.steer_max);
      const double pos = std::min(k + shift, double(N - 1));
      const int j = static_cast<int>(pos);
      const double warm = std::lerp(u_plan_[j], u_plan_[std::min(j + 1, N - 1)], pos - j);
      const double u_cand = 0.55 * warm + 0.45 * u_stab;
      const double lim_k = (k == 0) ? du_max_0 : du_lim;
      u_bar[k] = std::clamp(u_cand, u_last - lim_k, u_last + lim_k);
      u_bar[k] = std::clamp(u_bar[k], -cfg.steer_max, cfg.steer_max);
      u_last = u_bar[k];

      const double sub_dt = 0.25 * cfg.dt_mpc;
      for (int s_i = 0; s_i < 4; ++s_i) {
        xs = IntegrateStep(xs, u_bar[k], sub_dt, vx_k, hpts[k].ax_ref, hpts[k].kappa);
      }
      warm_states[k + 1] = xs;
    }
  }

  // 3) RTI loop: nonlinear rollout, 7x7 linearization, condensed QP via ADMM
  using Mat7 = Eigen::Matrix<double, 7, 7>;
  using Vec7 = Eigen::Matrix<double, 7, 1>;
  using MatN = Eigen::Matrix<double, N, N>;
  using VecN = Eigen::Matrix<double, N, 1>;
  using RowVecN = Eigen::Matrix<double, 1, N>;
  constexpr int M = 4 * N;  // [u bounds (N), du bounds (N), alpha_r bounds (N), track-limit bounds (N)]
  using MatMN = Eigen::Matrix<double, M, N>;
  using VecM = Eigen::Matrix<double, M, 1>;

  VecM z_admm = VecM::Zero();
  VecM y_admm = VecM::Zero();
  bool admm_warm = false;
  if (admm_warm_valid_) {
    for (int blk = 0; blk < 4; ++blk) {
      for (int k = 0; k < N; ++k) {
        if (blk == 1 && k == 0) continue;
        const int first = blk == 1 ? 1 : 0;
        const double pos = std::clamp(k + shift, double(first), double(N - 1));
        const int j = static_cast<int>(pos);
        const int a = blk * N + j;
        const int b = blk * N + std::min(j + 1, N - 1);
        z_admm(blk * N + k) = std::lerp(z_admm_prev_[a], z_admm_prev_[b], pos - j);
        y_admm(blk * N + k) = std::lerp(y_admm_prev_[a], y_admm_prev_[b], pos - j);
      }
    }
    z_admm(N) = u_bar[0];
    admm_warm = true;
  }
  double pred_alpha_r_peak = 0.0;
  int total_admm_iters = 0;
  bool qp_converged = false;
  bool num_fault = !AllFinite(x_hat.data(), 7) || !std::isfinite(s_hat) || !std::isfinite(vx_hat);

  const int n_rti = num_fault ? 0 : std::clamp(cfg.rti_iters, 1, 3);
  for (int rti = 0; rti < n_rti; ++rti) {
    qp_converged = false;
    // a) Nonlinear rollout along u_bar (4 substeps of 10 ms per 40 ms horizon step)
    std::array<State7, N + 1> x_bar = warm_states;
    if (rti > 0) for (int k = 0; k < N; ++k) {
      State7 xc = x_bar[k];
      const double sub_dt = 0.25 * cfg.dt_mpc;
      for (int s_i = 0; s_i < 4; ++s_i) {
        xc = IntegrateStep(xc, u_bar[k], sub_dt, hpts[k].vx_ref, hpts[k].ax_ref, hpts[k].kappa);
      }
      x_bar[k + 1] = xc;
    }

    // b) Analytical 7x7 Jacobians & 4-substep Crank-Nicolson discretization
    std::array<Mat7, N> Ak{};
    std::array<Vec7, N> Bk{};
    const Mat7 I7 = Mat7::Identity();
    const double h_sub = 0.25 * cfg.dt_mpc;  // 10 ms substep keeps stiff relaxation eigenvalues well-damped

    for (int k = 0; k < N; ++k) {
      const State7& xb = x_bar[k];
      const double ey = xb[0], epsi = xb[1], vy = xb[2], r = xb[3], delta = xb[4], Fyf = xb[5];
      const double vx_k = std::max(hpts[k].vx_ref, 7.5);
      const double ax_k = hpts[k].ax_ref;
      const double kap = hpts[k].kappa;

      const double af = delta - std::atan2(vy + geom.lf * r, vx_k);
      const double ar = -std::atan2(vy - geom.lr * r, vx_k);
      double Fyf_ss = 0.0, Fyr_ss = 0.0, Cf_tan = 0.0, Cr_tan = 0.0;
      ComputeSteadyForces(af, ar, vx_k, ax_k, Fyf_ss, Fyr_ss, Cf_tan, Cr_tan);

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

      // Relaxation inverse time constants (if sigma ~ 0, use fast 2.5 ms lag so 7x7 stays smooth/nonsingular)
      const double inv_tau_f = (cfg.sigma_f > 1e-4) ? (vx_k / cfg.sigma_f) : (1.0 / (0.25 * h_sub));
      const double inv_tau_r = (cfg.sigma_r > 1e-4) ? (vx_k / cfg.sigma_r) : (1.0 / (0.25 * h_sub));

      Mat7 Ac = Mat7::Zero();
      // State 0: ey_dot
      Ac(0, 1) = vx_k * cos_e - vy * sin_e;
      Ac(0, 2) = cos_e;
      // State 1: epsi_dot
      Ac(1, 0) = (1.0 - kap * ey > 0.50 && 1.0 - kap * ey < 1.50)
                     ? -kap * kap * metric * metric * vs_proj : 0.0;
      Ac(1, 1) = kap * metric * (vx_k * sin_e + vy * cos_e);
      Ac(1, 2) = kap * metric * sin_e;
      Ac(1, 3) = 1.0;
      // vy_dot, r_dot
      Ac(2, 3) = -vx_k;
      Ac(2, 4) = (-Fyf * sin_d) / geom.m;
      Ac(2, 5) = cos_d / geom.m;
      Ac(2, 6) = 1.0 / geom.m;
      Ac(3, 4) = (-geom.lf * Fyf * sin_d) / cfg.Iz;
      Ac(3, 5) = (geom.lf * cos_d) / cfg.Iz;
      Ac(3, 6) = -geom.lr / cfg.Iz;
      // State 4: delta_dot (secant linearization of rate limit)
      const double tau_s = std::max(cfg.steer_tau, 0.005);
      const double inv_tau_s = 1.0 / tau_s;
      const double du_act = std::abs(u_bar[k] - delta);
      const double sat_lim = cfg.steer_rate_max * tau_s;
      const double sigma_s = (du_act > sat_lim) ? std::max(sat_lim / du_act, 0.2) : 1.0;
      Ac(4, 4) = -sigma_s * inv_tau_s;
      // State 5: Fyf_dot = (vx/sigma_f) * (Fyf_ss(af) - Fyf)
      Ac(5, 2) = inv_tau_f * Cf_tan * daf_dvy;
      Ac(5, 3) = inv_tau_f * Cf_tan * daf_dr;
      Ac(5, 4) = inv_tau_f * Cf_tan;
      Ac(5, 5) = -inv_tau_f;
      // State 6: Fyr_dot = (vx/sigma_r) * (Fyr_ss(ar) - Fyr)
      Ac(6, 2) = inv_tau_r * Cr_tan * dar_dvy;
      Ac(6, 3) = inv_tau_r * Cr_tan * dar_dr;
      Ac(6, 6) = -inv_tau_r;

      Vec7 Bc = Vec7::Zero();
      Bc(4) = sigma_s * inv_tau_s;

      const Mat7 ML = I7 - (0.5 * h_sub) * Ac;
      const Mat7 MR = I7 + (0.5 * h_sub) * Ac;
      const Eigen::PartialPivLU<Mat7> lu(ML);
      const Mat7 M1 = lu.solve(MR);
      const Vec7 N1 = lu.solve(h_sub * Bc);

      // 4 substeps: M4 = (M1^2)^2, N4 = (M2 + I) * (M1 + I) * N1
      const Mat7 M2 = M1 * M1;
      const Vec7 N2 = M1 * N1 + N1;
      Ak[k] = M2 * M2;
      Bk[k] = M2 * N2 + N2;
    }

    // c) Condense sensitivity matrices: x_{k+1} = x_bar_{k+1} + sum_{j <= k} G_{k,j} (u_j - u_bar_j)
    std::array<Eigen::Matrix<double, 7, N>, N + 1> G{};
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


    for (int k = 1; k <= N; ++k) {
      const double term_scale = (k == N) ? 3.0 : 1.0;
      const State7& xb = x_bar[k];
      const double vx_k = std::max(hpts[k].vx_ref, 7.5);
      const double kap_k = hpts[k].kappa;
      const Eigen::Matrix<double, 7, N>& Gk = G[k];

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

      // Hard steering bounds + trust region + front slip anti-understeer clamp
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

    // Solve condensed QP with ADMM
    constexpr double rho = 30.0;
    constexpr double alpha_rel = 1.6;
    const MatN K_mat = H + rho * (C_admm.transpose() * C_admm);
    const Eigen::LLT<MatN> llt(K_mat);
    if (llt.info() != Eigen::Success) {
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

    double u_rt_prev = u_prev_;
    for (int k = 0; k < N; ++k) {
      const double lim = (k == 0) ? du_max_0 : du_max_k;
      const double lo = std::max(lb(k), u_rt_prev - lim);
      const double hi = std::min(ub(k), u_rt_prev + lim);
      double uk = lo <= hi ? std::clamp(u_sol(k), lo, hi) : u_bar[k];
      uk = std::clamp(uk, u_rt_prev - lim, u_rt_prev + lim);
      u_bar[k] = std::clamp(uk, -cfg.steer_max, cfg.steer_max);
      u_rt_prev = u_bar[k];
    }
  }

  if (num_fault || !AllFinite(u_bar.data(), N) || !AllFinite(u_ff.data(), N)) {
    return fault_result(true);
  }

  double u_cmd = std::clamp(u_bar[0], -cfg.steer_max, cfg.steer_max);
  u_cmd = std::clamp(u_cmd, u_prev_ - du_max_0, u_prev_ + du_max_0);
  const double w_em = w_em_hold_;
  // Emergency countersteer blend on high rear slip (smooth 0.35 s decay back to u_ff)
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

  u_bar[0] = u_cmd;
  State7 xp = x_hat;
  for (int k = 0; k < std::min(8, N); ++k) {
    if (k > 0) u_bar[k] = std::clamp(u_bar[k], u_bar[k-1] - du_max_k, u_bar[k-1] + du_max_k);
    for (int j = 0; j < 4; ++j) {
      xp = IntegrateStep(xp, u_bar[k], 0.25 * cfg.dt_mpc, hpts[k].vx_ref, hpts[k].ax_ref, hpts[k].kappa);
      if (!AllFinite(xp.data(), 7)) return fault_result(true);
      pred_alpha_r_peak = std::max(pred_alpha_r_peak, std::abs(std::atan2(xp[2] - geom.lr * xp[3], hpts[k].vx_ref)));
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
    if (w_em > 0.05 || y_inf > 1e6 || !qp_converged) {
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
