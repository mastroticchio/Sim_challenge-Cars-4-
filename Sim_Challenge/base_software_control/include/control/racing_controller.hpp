#pragma once
// ######################### Standard Libraries ###########################
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>
#include <thread>
#include <vector>

#include "control/lateral_mpc.hpp"

namespace control {

/**
 * Racing controller (v3 - Nonlinear RTI-MPC + Coupled Axle-Pacejka Architecture):
 *   1) Delay-compensated Nonlinear RTI-MPC (25-step 1.0s horizon, 45ms Smith predictor,
 *      analytical Pacejka tangent linearization, Crank-Nicolson discretization, OSQP-style ADMM
 *      enforcing rear slip-angle |alpha_r| <= alpha_r_limit and track-limit bounds).
 *   2) Coupled Two-Axle Pacejka Speed Profiler (uses telemetry-identified axle load sensitivity
 *      and coupled forward/rear load transfer so trail-braking never destabilizes the rear axle,
 *      with dual-scale curvature so tight hairpins are never smoothed out).
 *   3) Coupled Longitudinal Force/Slip Controller: online rear-slip safety governor, online
 *      carbon-ceramic brake thermal observer, dynamic axle brake bias, 4-wheel closed-loop ABS,
 *      corner-aware friction-ellipse + rear-slip PI traction control, and predictive gearshift.
 */

struct ControllerParams {
  // Speed profile (aligned with validated v4.4.3 parameters.param.yaml & constants.param.yaml)
  double grip_scale       = 0.795; // [-]   lateral grip fraction of true identified Pacejka model
  double brake_grip_scale = 0.928; // [-]   braking grip fraction (with adaptive bias + sharper 4-wheel ABS)
  double traction_scale   = 0.98;  // [-]   rear traction grip fraction used by the speed profile
  double v_max            = 88.0;  // [m/s] absolute speed cap

  // Iterative Learning Control (ILC) on per-sector speed profile across laps
  bool   ilc_enable       = true;  // [-]   adapt v_prof(s) lap-by-lap from measured slip/ey/track-limit margins
  double ilc_step_up      = 0.022; // [-]   max speed increase per lap in bins with comfortable margin (+2.2%)
  double ilc_step_down    = 0.045; // [-]   speed reduction per lap in bins exceeding slip/ey/border limits
  double ilc_max_scale    = 1.12;  // [-]   upper cap on learned per-sector speed multiplier

  // Lateral Nonlinear RTI-MPC parameters
  bool   use_mpc           = true;   // [-]     true = Nonlinear RTI-MPC, false = fallback PID
  double mpc_w_ey          = 5.18;   // [1/m^2] MPC lateral path error weight
  double mpc_w_course      = 14.58;  // [1/rad^2] MPC course-angle error (e_psi + vy/vx) weight
  double mpc_w_yaw         = 20.0;   // [s^2/rad^2] MPC yaw-rate tracking weight
  double mpc_w_du          = 61.0;   // [1/rad^2] MPC steering-rate smoothness weight
  double mpc_alpha_r_limit = 0.0945; // [rad]   ~5.4 deg max rear slip constraint (Pacejka peaks at 6.06 deg)
  double mpc_alpha_f_limit = 0.155;  // [rad]   ~8.9 deg max front slip constraint (prevents slow-corner plowing)
  double mpc_border_margin = 1.05;   // [m]     CoG clearance from white lines (0.803m half-track + 0.25m buffer)
  double steer_delay_s     = 0.052;  // [s]     46 ms actuator delay + ~6 ms ROS transport latency

  // Fallback Lateral PID + limits
  double lat_omega        = 2.60;  // [rad/s]
  double lat_omega_high   = 2.10;  // [rad/s]
  double lat_zeta         = 1.05;  // [-]
  double lat_ki           = 0.10;  // [1/s^3]
  double lat_int_limit    = 0.02;  // [rad]
  double steer_limit      = 0.32;  // [rad]
  double preview_time     = 0.09;  // [s]
  double ff_lead_time     = 0.03;  // [s]

  // ESP: differential outer-front braking backup on extreme oversteer
  bool   esp_enable       = true;
  double esp_beta_thresh  = 0.080; // [rad]   ~4.6 deg emergency backup threshold (MPC already bounds alpha_r)
  double esp_yaw_thresh   = 0.22;  // [rad/s]
  double esp_gain_beta    = 240.0; // [bar/rad]
  double esp_gain_yaw     = 30.0;  // [bar/(rad/s)]
  double esp_max_bar      = 45.0;  // [bar]

  // Longitudinal tracking
  double lon_kp           = 2.20;  // [1/s]
  double lon_ki           = 0.40;  // [1/s^2]
  double lon_int_limit    = 2.00;  // [m/s^2]
  double lon_preview_time = 0.09;  // [s]     feedforward a_ff lookahead (actuator lag; e_v uses current s)

  // Braking, dynamic slip-adaptive brake bias & 4-wheel ABS
  bool   dynamic_brake_bias = true;
  double brake_bias_front   = 0.62;
  double brake_rear_margin  = 0.88;  // [-] rear stability margin during trail-braking (bias_adapt shifts rearward on straights)
  double brake_ay_preview   = 0.08;  // [s]
  double abs_scale          = 0.98;
  bool   abs_enable         = true;
  double abs_slip_target    = 0.10;
  double abs_kp             = 9.0;
  double abs_ki             = 16.0;
  double abs_kd             = 0.04;  // [s] clamped slip-rate damping to catch rapid front lockups
  double brake_front_max    = 90.0;  // [bar]
  double brake_rear_max     = 50.0;  // [bar]

  // Progressive traction control & rear-slip governor
  double tc_grip_scale    = 1.08;  // [-]   straight-line rear grip envelope
  double tc_grip_corner   = 0.94;  // [-]   high-ay cornering rear grip envelope (relaxed: MPC guards alpha_r)
  double beta_cut         = 0.065; // [rad] sideslip where progressive power reduction starts
  double beta_cut_full    = 0.135; // [rad] sideslip where drive force reaches zero
  double tc_slip          = 0.085; // [-]   target rear wheel drive slip
  double tc_kp            = 6.0;
  double tc_ki            = 10.0;

  // Smart gearshift
  double upshift_rpm             = 7975.0;  // [rpm] target rpm at which the gear change COMPLETES (limiter 8000)
  double shift_lookahead         = 0.20;    // [s]   upshift prediction horizon = measured sim shift latency (~208 ms)
  double downshift_margin        = 450.0;
  double downshift_margin_corner = 1100.0;
  double shift_cooldown          = 0.35;

  bool use_csv_speed      = true;
};

struct VehicleModel {
  double m       = 720.0;
  double a       = 1.760, b = 1.355;
  double L       = 3.115;
  double h       = 0.358;
  double track_f = 1.6059;
  double track_r = 1.5105;
  double rho     = 1.225, CdA = 1.194, ClfA = 2.038, ClrA = 1.736;
  double c2      = 0.731325;
  double Rw      = 0.3109;
  double Rw_f    = 0.3103;
  double T_eb    = -30.0;
  double K_brake_f = 1.51e-4;
  double K_brake_r = 1.38e-4;
  double k_us    = -0.000508;
  std::array<double, 6> G{8.6894, 6.4416, 4.9733, 4.0048, 3.355, 2.9188};

  // Telemetry-identified axle-level Pacejka model (aligned with constants.param.yaml)
  double Iz    = 1326.0;
  double Bf = 13.013, Cf = 1.623, df0 = 1.770, df1 = -0.306;
  double Br = 11.081, Cr = 1.817, dr0 = 1.620, dr1 = -0.242;
  // Legacy single-tyre parameters kept for YAML compatibility
  double mu0_f = 1.80, mu1_f = -0.10;
  double mu0_r = 1.66, mu1_r = -0.11;
  double g = 9.81;
};

struct VehicleState {
  double t_sim      = 0.0;
  double x = 0, y = 0, heading = 0;
  double vx = 0, vy = 0, yaw_rate = 0;
  double ax = 0, ay = 0;
  double steer_angle = 0;       // [rad] actual measured road-wheel angle (SimOut::steering_wheel_angle)
  bool   has_steer_angle = false;
  double engine_rpm = 0;
  int gear = 1;
  double wheel_fl = 0, wheel_fr = 0;
  double wheel_rl = 0, wheel_rr = 0;
  bool   has_front_wheels = true;
  bool   has_rear_wheels  = true;
  double brake_p_fl = 0, brake_p_fr = 0;
  double brake_p_rl = 0, brake_p_rr = 0;
  bool   track_limit_any = false;
};

struct Command {
  double steer    = 0;
  double pedal    = 0;
  double brake_fl = 0;
  double brake_fr = 0;
  double brake_rl = 0;
  double brake_rr = 0;
  int gear        = 1;
};

struct Diagnostics {
  double s = 0, e_y = 0, e_psi = 0, kappa = 0, v_ref = 0, a_cmd = 0, dt = 0;
  double steer_ff = 0, steer_fb = 0, mpc_ms = 0;
  double beta = 0, alpha_r = 0, pred_alpha_r = 0;
  double slip_drv = 0, slip_brk_max = 0, esp_bar = 0;
  double rw_f_est = 0.3103, rw_r_est = 0.3095, brake_eff = 1.0;
  double bias_adapt = 0.0;
  int    ilc_lap = 0;
  double ilc_mean_scale = 1.0;
  int    admm_iters = 0;
  double override_w = 0.0;
  int    fault_count = 0;   // v4.4: cumulative input/output/internal-state faults handled by the safe path
};

class RacingController {
 public:
  RacingController() = default;
  ~RacingController();
  RacingController(const RacingController&) = delete;
  RacingController& operator=(const RacingController&) = delete;

  void LoadTrack(const std::vector<double>& x, const std::vector<double>& y, const std::vector<double>& v);
  /// Returns false (borders not applied, default +-5 m track-limit bounds kept) if the border data is unusable.
  bool LoadTrackBorders(const std::vector<double>& in_x, const std::vector<double>& in_y,
                        const std::vector<double>& out_x, const std::vector<double>& out_y);
  /// Synchronous rebuild (joins the worker; ~14 ms). Use only at start-up.
  void BuildSpeedProfile();
  /// Non-blocking rebuild on the worker thread from a snapshot of params/veh/ILC. If a rebuild is already
  /// running, the request is queued and launched by Step() as soon as the worker is free.
  void RequestProfileRebuild() { LaunchAsyncProfileRebuild(); }
  void ResetStates();

  Command Step(const VehicleState& st, double dt_hint);

  /// Failsafe command: hold the last valid steering angle, pedal 0, moderate front-biased braking
  /// (25% of the pressure limits above 5 m/s, 10% below). Never NaN.
  Command SafeCommand() const;

  ControllerParams params;
  VehicleModel veh;
  const Diagnostics& diag() const { return diag_; }
  const std::vector<double>& profile() const { return v_prof_; }
  double track_length() const { return length_; }
  const std::vector<double>& accel_profile() const { return a_prof_; }
  /// Current ILC per-bin speed multipliers (20 m bins along the racing line).
  const std::vector<double>& ilc_scale() const { return ilc_scale_; }
  /// v4.4.2: initial ILC multipliers (e.g. learned on the best lap of a previous run). Call after LoadTrack(),
  /// at start-up: rebuilds the speed profile synchronously and becomes the baseline restored by ResetStates().
  /// Returns false (nothing changed) if the size does not match the track bins or a value is not finite.
  bool SetIlcInit(const std::vector<double>& scale);
  std::uint32_t profile_version() const { return profile_version_; }

 private:
  std::vector<double> x_, y_, s_, psi_, kappa_, kappa_tight_, v_csv_, v_prof_, a_prof_;
  std::vector<double> v_prof_next_, a_prof_next_;
  std::thread profile_worker_;
  std::atomic<bool> profile_busy_{false};
  std::atomic<bool> profile_ready_{false};
  bool rebuild_pending_ = false;             // control thread only
  std::uint32_t profile_version_ = 0;        // incremented each time a new profile becomes active
  // Snapshots read by the worker (written by the control thread only while the worker is idle)
  ControllerParams params_snap_;
  VehicleModel veh_snap_;
  std::vector<double> ilc_snap_buf_, ilc_next_buf_;  // preallocated in LoadTrack (no per-lap allocation)
  std::vector<double> border_left_, border_right_;  // signed lateral offsets [m] (left > 0, right < 0)
  double ds_ = 0.5, length_ = 0;
  std::size_t idx_ = 0;
  bool localised_ = false;

  LateralMpc mpc_;

  // Dynamic states
  double int_lat_ = 0.0, int_lon_ = 0.0;
  double tc_int_ = 0.0;
  std::array<double, 4> abs_int_{0.0, 0.0, 0.0, 0.0};
  std::array<double, 4> prev_slip_b_{0.0, 0.0, 0.0, 0.0};
  double bias_adapt_ = 0.0;  // slip-based adaptive front/rear brake bias shift

  // Iterative Learning Control (ILC) state across laps (20 m bins)
  static constexpr double kIlcBinLen = 20.0;
  std::vector<double> ilc_scale_;
  std::vector<double> ilc_init_;  // v4.4.2: start-up / reset baseline (empty = all 1.0)
  std::vector<double> ilc_max_ar_, ilc_max_af_, ilc_max_ey_, ilc_max_sbf_;
  std::vector<std::uint8_t> ilc_offtrack_, ilc_visited_;
  int ilc_lap_count_ = 0;
  double prev_s_ = -1.0;
  void ResetIlcLapStats();
  void UpdateIlcOnLapComplete();
  void ComputeProfileBuffers(const ControllerParams& p, const VehicleModel& vm,
                             const std::vector<double>& ilc_snap,
                             std::vector<double>& vp_out,
                             std::vector<double>& ap_out) const;
  void LaunchAsyncProfileRebuild();
  double prev_beta_ = 0.0, beta_dot_filt_ = 0.0;
  double ay_filt_ = 0.0;
  double prev_rpm_ = 0.0, rpm_dot_filt_ = 0.0;
  double rw_f_est_ = 0.3103;
  bool rw_f_init_ = false;
  double rw_r_est_ = 0.3095;
  bool rw_r_init_ = false;
  double last_pedal_cmd_ = 0.0;
  double brake_eff_ = 1.0;
  double since_shift_ = 1e3;
  int gear_cmd_ = 0;
  bool have_prev_ = false;
  double prev_x_ = 0.0, prev_y_ = 0.0;
  double prev_t_sim_ = 0.0;
  Diagnostics diag_;

  // v4.4 fault handling: last valid values used by the safe path / input substitution
  double last_valid_steer_ = 0.0;
  double last_valid_vx_ = 0.0;
  double last_valid_rpm_ = 0.0;
  int    last_valid_gear_ = 1;
  int    fault_count_ = 0;
  bool SanitizeInput(const VehicleState& raw, VehicleState& out,
                     bool* raw_ax_bad = nullptr, bool* raw_bp_bad = nullptr);
  bool ScrubInternalStates();
  void RecoverFromFault();
  Command FinalizeCommand(Command cmd, double vx);

  std::size_t Wrap(long i) const;
  double Interp(const std::vector<double>& f, double s) const;
  void Project(double x, double y, double& s, double& e_y, double& psi_ref);
  // Vehicle-limit helpers take params/vehicle explicitly so the profile worker can run on snapshots.
  static double AyMax(const ControllerParams& p, const VehicleModel& vm, double v);
  static double AxBrakeMax(const ControllerParams& p, const VehicleModel& vm, double v);
  static double AxBrakeTrailMax(const ControllerParams& p, const VehicleModel& vm, double v, double kappa_abs);
  static double AxDriveMax(const ControllerParams& p, const VehicleModel& vm, double v);
  static double EngineTorque(double pedal, double rpm);
  static double PedalForTorque(double T, double rpm);
  int    SelectGear(const VehicleState& st, double dt, bool braking, double ay_abs, double vx);
};

}  // namespace control
