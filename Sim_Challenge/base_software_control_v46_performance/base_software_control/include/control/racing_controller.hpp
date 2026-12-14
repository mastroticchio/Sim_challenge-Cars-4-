#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "control/lateral_mpc.hpp"

namespace control {

struct ControllerParams {
  // Speed profile
  double grip_scale       = 0.950;
  double brake_grip_scale = 0.928;
  double traction_scale   = 0.98;
  double v_max            = 88.0;

  // Lateral MPC
  double mpc_w_ey          = 5.0;
  double mpc_w_course      = 14.0;
  double mpc_w_yaw         = 10.0;
  double mpc_w_alpha_r = 12.0;
  double mpc_w_u_ff = 1.5;
  double mpc_w_d2u = 10.0;
  double mpc_p_alpha_slack = 8000.0;
  double mpc_p_border_slack = 800.0;
  double mpc_w_du          = 25.0;
  double mpc_alpha_r_limit = 0.100;
  double mpc_alpha_f_limit = 0.120;
  double mpc_border_margin = 1.05;
  double steer_delay_s     = 0.052;
  double steer_limit       = 0.321;

  // ESP backup (outer-front braking on high oversteer)
  bool   esp_enable      = true;
  double esp_beta_thresh = 0.080;
  double esp_yaw_thresh  = 0.22;
  double esp_gain_beta   = 240.0;
  double esp_gain_yaw    = 30.0;
  double esp_max_bar     = 45.0;

  // Longitudinal speed tracking
  double lon_kp           = 2.20;
  double lon_ki           = 0.40;
  double lon_int_limit    = 2.00;
  double lon_preview_time = 0.09;

  // Braking & ABS
  bool   dynamic_brake_bias = true;
  double brake_bias_front   = 0.62;
  double brake_rear_margin  = 0.88;
  double brake_ay_preview   = 0.08;
  double abs_scale          = 0.98;
  bool   abs_enable         = true;
  double abs_slip_target    = 0.10;
  double abs_kp             = 9.0;
  double abs_ki             = 16.0;
  double abs_kd             = 0.04;
  double brake_front_max    = 90.0;
  double brake_rear_max     = 50.0;

  // Traction control
  double tc_grip_scale  = 1.08;
  double tc_grip_corner = 0.94;
  double beta_cut       = 0.065;
  double beta_cut_full  = 0.135;
  double tc_slip        = 0.085;
  double tc_kp          = 6.0;
  double tc_ki          = 10.0;

  // Gearshift
  double upshift_rpm             = 7975.0;
  double shift_lookahead         = 0.20;
  double downshift_margin        = 450.0;
  double downshift_margin_corner = 1100.0;
  double shift_cooldown          = 0.35;

  bool use_csv_speed = true;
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
  double Rw      = 0.3060;
  double Rw_f    = 0.3102;
  double T_eb    = -30.0;
  double K_brake_f = 1.51e-4;
  double K_brake_r = 1.38e-4;
  double k_us    = -0.000508;
  std::array<double, 6> G{8.6894, 6.4416, 4.9733, 4.0048, 3.355, 2.9188};

  // Lateral model (Pacejka + relaxation)
  double Iz        = 772.5;
  double sigma_f   = 0.470;
  double sigma_r   = 0.385;
  double steer_tau = 0.016;
  double Bf = 15.488, Cf = 1.6751, df0 = 1.5749, df1 = -0.3929;
  double Br = 13.881, Cr = 1.5495, dr0 = 1.6203, dr1 = -0.2347;
  double mu0_f = 1.80, mu1_f = -0.10;
  double mu0_r = 1.66, mu1_r = -0.11;
  double g = 9.81;
};

struct VehicleState {
  double t_sim      = 0.0;
  double x = 0, y = 0, heading = 0;
  double vx = 0, vy = 0, yaw_rate = 0;
  double ax = 0, ay = 0;
  double steer_angle = 0;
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
  double rw_f_est = 0.3102, rw_r_est = 0.3060, brake_eff = 1.0;
  double bias_adapt = 0.0;
  int    admm_iters = 0;
  double override_w = 0.0;
  int    fault_count = 0;
};

class RacingController {
 public:
  RacingController() = default;
  ~RacingController() = default;
  RacingController(const RacingController&) = delete;
  RacingController& operator=(const RacingController&) = delete;

  void LoadTrack(const std::vector<double>& x, const std::vector<double>& y, const std::vector<double>& v);
  bool LoadTrackBorders(const std::vector<double>& in_x, const std::vector<double>& in_y,
                        const std::vector<double>& out_x, const std::vector<double>& out_y);
  void BuildSpeedProfile();
  void ResetStates();

  Command Step(const VehicleState& st, double dt_hint);
  Command SafeCommand() const;

  ControllerParams params;
  VehicleModel veh;
  const Diagnostics& diag() const { return diag_; }
  const std::vector<double>& profile() const { return v_prof_; }
  double track_length() const { return length_; }
  const std::vector<double>& accel_profile() const { return a_prof_; }

 private:
  std::vector<double> x_, y_, s_, psi_, kappa_, kappa_tight_, v_csv_, v_prof_, a_prof_;
  std::vector<double> border_left_, border_right_;
  double ds_ = 0.5, length_ = 0;
  std::size_t idx_ = 0;
  bool localised_ = false;

  LateralMpc mpc_;

  // Internal controller states
  double int_lon_ = 0.0;
  double tc_int_ = 0.0;
  std::array<double, 4> abs_int_{0.0, 0.0, 0.0, 0.0};
  std::array<double, 4> prev_slip_b_{0.0, 0.0, 0.0, 0.0};
  double bias_adapt_ = 0.0;

  double prev_beta_ = 0.0, beta_dot_filt_ = 0.0;
  double ay_filt_ = 0.0;
  double prev_rpm_ = 0.0, rpm_dot_filt_ = 0.0;
  double rw_f_est_ = 0.3102;
  double rw_r_est_ = 0.3060;
  double last_pedal_cmd_ = 0.0;
  double brake_eff_ = 1.0;
  double since_shift_ = 1e3;
  int gear_cmd_ = 0;
  bool have_prev_ = false;
  double prev_x_ = 0.0, prev_y_ = 0.0;
  double prev_t_sim_ = 0.0;
  Diagnostics diag_;

  // Last valid values for failsafe fallback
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

  static double AyMax(const ControllerParams& p, const VehicleModel& vm, double v);
  static double AxBrakeMax(const ControllerParams& p, const VehicleModel& vm, double v);
  static double AxBrakeTrailMax(const ControllerParams& p, const VehicleModel& vm, double v, double kappa_abs);
  static double AxDriveMax(const ControllerParams& p, const VehicleModel& vm, double v);
  static double EngineTorque(double pedal, double rpm);
  static double PedalForTorque(double T, double rpm);
  int SelectGear(const VehicleState& st, double dt, bool braking, double ay_abs, double vx);
};

}  // namespace control
