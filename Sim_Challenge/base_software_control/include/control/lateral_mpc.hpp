#pragma once

#include <array>
#include <cstddef>

namespace control {

struct MpcConfig {
  static constexpr int kN = 25;         // prediction horizon steps (25 * 0.04s = 1.00s)
  // History of (u, dt) pairs for the Smith predictor. 64 entries cover the max 0.12 s delay down to
  // 2 ms control periods (500 Hz) and the 52 ms nominal delay up to ~1.2 kHz (v4.4: was 16 -> only
  // 32 ms compensated at 500 Hz).
  static constexpr int kDelayHist = 64;

  double dt_mpc           = 0.04;   // [s] horizon discretization step
  double steer_tau        = 0.017;  // [s] identified steering 1st-order time constant (16.9 ms)
  double steer_delay_s    = 0.052;  // [s] 46 ms actuator delay + ~6 ms ROS transport latency
  double steer_max        = 0.32;   // [rad] road-wheel angle saturation
  double steer_rate_max   = 3.40;   // [rad/s] max steering rate

  // Identified nonlinear Pacejka + yaw inertia parameters (from 360k telemetry samples, R^2 = 0.9945)
  double Iz               = 1326.0; // [kg m^2] yaw moment of inertia
  double Bf = 13.013, Cf = 1.623, df0 = 1.770, df1 = -0.306;
  double Br = 11.081, Cr = 1.817, dr0 = 1.620, dr1 = -0.242;
  double tyre_scale       = 1.00;   // [-] overall lateral tyre force multiplier

  // Stage weights (aligned with validated parameters.param.yaml)
  double w_ey             = 5.18;   // [1/m^2] lateral tracking error weight
  double w_course         = 14.58;  // [1/rad^2] course-angle error (e_psi + vy/vx) weight
  double w_yaw_rate       = 20.0;   // [s^2/rad^2] yaw-rate tracking weight
  double w_alpha_r        = 12.0;   // [1/rad^2] nominal rear slip regularization
  double w_u_ff           = 1.5;    // [1/rad^2] deviation from nonlinear steady-state steer
  double w_du             = 61.0;   // [1/rad^2] steering rate smoothness weight (per step)
  double w_d2u            = 20.0;   // [1/rad^2] steering jerk smoothness weight

  // Safety constraints (enforced along the entire horizon via quadratic-penalty ADMM)
  double alpha_r_limit    = 0.0945;  // [rad] ~5.0 deg rear slip bound (Pacejka peak is at 6.06 deg!)
  double alpha_f_limit    = 0.155;  // [rad] ~8.9 deg front slip bound (prevents 18 deg understeer plowing!)
  double border_margin    = 1.05;   // [m] half-track (0.803m) + 0.25m safety buffer from white lines
  double p_alpha_slack    = 8000.0; // [-] quadratic penalty weight on rear slip bound
  double p_border_slack   = 800.0;  // [-] quadratic penalty weight on the track-limit bounds

  int rti_iters           = 2;      // sequential nonlinear Real-Time Iterations per step
  int admm_iters          = 45;     // max ADMM iterations per QP solve (with convergence check)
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
  double s       = 0.0;
  double kappa   = 0.0;
  double vx_ref  = 20.0;
  double ax_ref  = 0.0;
  double ey_min  = -4.0;  // [m] right track-limit bound for CoG
  double ey_max  = +4.0;  // [m] left track-limit bound for CoG
};

struct MpcInputState {
  double s         = 0.0;
  double e_y       = 0.0;
  double e_psi     = 0.0;
  double vx        = 0.0;
  double vy        = 0.0;
  double yaw_rate  = 0.0;
  double ax        = 0.0;
  double delta_meas = 0.0;
  bool   has_delta_meas = false;
};

struct MpcResult {
  double steer_cmd        = 0.0;
  double steer_ff0        = 0.0;
  double pred_ey_0        = 0.0;  // post-delay predicted e_y
  double pred_alpha_r_max = 0.0;  // peak |alpha_r| over the predicted horizon
  double solve_time_ms    = 0.0;
  int    admm_iters_used  = 0;    // total ADMM iterations across RTI passes
  double override_weight  = 0.0;  // emergency countersteer blend weight [0..1]
  bool   qp_converged     = true; // last ADMM solve met the primal/dual tolerance
  bool   fault            = false;// non-finite input/internal state detected: output = held steer, MPC reset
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
  /// Reset all internal states but re-seed the history/plan with a given (finite) steering angle,
  /// so a fault recovery does not produce a step in the command.
  void ResetToSteer(double u);
  double last_command() const { return u_prev_; }

  /// Zero-allocation templated entry point for horizon queries.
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
  using State5 = std::array<double, 5>;  // [e_y, e_psi, vy, r, delta]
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
  bool initialized_ = false;
  bool low_speed_mode_ = true;  // kinematic law active (hysteresis: enter < 7.0 m/s, exit > 8.0 m/s)

  MpcResult StepWithCallback(const MpcInputState& st, double dt_ctrl, const HorizonCallback& query);

  State5 Dynamics(const State5& x, double u, double vx, double ax, double kappa) const;
  State5 IntegrateRK2(const State5& x, double u, double dt, double vx, double ax, double kappa) const;
  double ComputeNonlinearSteerFF(double vx, double ax, double kappa) const;
  double DelayedCommand(double td) const;  // command issued td seconds ago (what the actuator applies now)
};

}  // namespace control
