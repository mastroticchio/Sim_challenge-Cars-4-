#pragma once

#include <array>
#include <cstddef>

namespace control {

struct MpcConfig {
  static constexpr int kN = 25;         // 25 * 0.04 s = 1.0 s horizon
  static constexpr int kDelayHist = 64; // command history buffer for delay compensation

  double dt_mpc         = 0.04;   // [s]
  double steer_tau      = 0.016;  // [s] steering actuator time constant
  double steer_delay_s  = 0.052;  // [s] actuator + transport delay
  double steer_max      = 0.321;  // [rad]
  double steer_rate_max = 3.60;   // [rad/s]

  // Vehicle lateral model (bicycle + Pacejka + first-order tyre relaxation)
  double Iz         = 772.5;  // [kg m^2]
  double sigma_f    = 0.470;  // [m] front relaxation length
  double sigma_r    = 0.385;  // [m] rear relaxation length
  double Bf = 15.488, Cf = 1.6751, df0 = 1.5749, df1 = -0.3929;
  double Br = 13.881, Cr = 1.5495, dr0 = 1.6203, dr1 = -0.2347;
  double tyre_scale = 1.00;

  // Cost weights
  double w_ey       = 5.0;
  double w_course   = 14.0;
  double w_yaw_rate = 10.0;
  double w_alpha_r  = 12.0;
  double w_u_ff     = 1.5;
  double w_du       = 25.0;
  double w_d2u      = 10.0;

  // Soft/hard constraints
  double alpha_r_limit  = 0.100;  // [rad]
  double alpha_f_limit  = 0.120;  // [rad]
  double p_alpha_slack  = 8000.0;
  double p_border_slack = 800.0;

  int rti_iters  = 2;
  int admm_iters = 45;
};

struct MpcVehicleGeom {
  double m    = 720.0;
  double lf   = 1.760;
  double lr   = 1.355;
  double L    = 3.115;
  double h    = 0.358;
  double rho  = 1.225;
  double ClfA = 2.038;
  double ClrA = 1.736;
  double g    = 9.81;
};

struct MpcHorizonPoint {
  double s      = 0.0;
  double kappa  = 0.0;
  double vx_ref = 20.0;
  double ax_ref = 0.0;
  double ey_min = -4.0;
  double ey_max = +4.0;
};

struct MpcInputState {
  double s              = 0.0;
  double e_y            = 0.0;
  double e_psi          = 0.0;
  double vx             = 0.0;
  double vy             = 0.0;
  double yaw_rate       = 0.0;
  double ax             = 0.0;
  double delta_meas     = 0.0;
  bool   has_delta_meas = false;
};

struct MpcResult {
  double steer_cmd        = 0.0;
  double steer_ff0        = 0.0;
  double pred_ey_0        = 0.0;
  double pred_alpha_r_max = 0.0;
  double solve_time_ms    = 0.0;
  int    admm_iters_used  = 0;
  double override_weight  = 0.0;
  bool   qp_converged     = true;
  bool   fault            = false;
};

class LateralMpc {
 public:
  struct HorizonCallback {
    const void* ctx = nullptr;
    void (*fn)(const void*, double, MpcHorizonPoint&) = nullptr;
    void operator()(double s_q, MpcHorizonPoint& out) const { fn(ctx, s_q, out); }
  };

  LateralMpc() { Reset(); }

  void Reset();
  void ResetToSteer(double u);
  double last_command() const { return u_prev_; }

  template <typename HorizonQueryFn>
  MpcResult Step(const MpcInputState& st, double dt_ctrl, const HorizonQueryFn& query_fn) {
    const HorizonCallback cb{
        &query_fn,
        [](const void* p, double s_q, MpcHorizonPoint& o) { (*static_cast<const HorizonQueryFn*>(p))(s_q, o); }};
    return StepWithCallback(st, dt_ctrl, cb);
  }

  MpcConfig cfg;
  MpcVehicleGeom geom;

 private:
  using State7 = std::array<double, 7>;  // [e_y, e_psi, vy, r, delta, Fyf, Fyr]
  static constexpr int kM = 4 * MpcConfig::kN;

  std::array<double, MpcConfig::kDelayHist> u_hist_{};
  std::array<double, MpcConfig::kDelayHist> dt_hist_{};
  std::array<double, MpcConfig::kN> u_plan_{};
  std::array<double, kM> z_admm_prev_{};
  std::array<double, kM> y_admm_prev_{};
  bool admm_warm_valid_ = false;
  double w_em_hold_ = 0.0;
  double u_prev_ = 0.0;
  double delta_int_est_ = 0.0;
  double Fyf_est_ = 0.0;
  double Fyr_est_ = 0.0;
  bool initialized_ = false;
  bool low_speed_mode_ = true;

  MpcResult StepWithCallback(const MpcInputState& st, double dt_ctrl, const HorizonCallback& query);

  void TyreCapacity(double vx, double ax, double& Df, double& Dr) const;
  void ComputeSteadyForces(double af, double ar, double vx, double ax, double& Fyf_ss, double& Fyr_ss,
                           double& Cf_tan, double& Cr_tan) const;
  State7 IntegrateStep(const State7& x, double u, double dt, double vx, double ax, double kappa) const;
  double ComputeNonlinearSteerFF(double vx, double ax, double kappa) const;
  double DelayedCommand(double td) const;
};

}  // namespace control
