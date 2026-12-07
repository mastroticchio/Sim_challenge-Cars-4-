// ########################### Header Includes ###########################
#include "control/control_node.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace control {

namespace {

/// Reads the first n_rows rows of a CSV file. Throws std::runtime_error with a clear message (label, path,
/// row, column, offending text) on a missing file, a missing/empty row or a non-numeric cell.
std::vector<std::vector<double>> LoadCsvRows(const std::string &path, std::size_t n_rows, const std::string &label) {
  std::ifstream f(path);
  if (!f.is_open()) {
    throw std::runtime_error(label + ": cannot open file '" + path + "'");
  }
  std::vector<std::vector<double>> rows;
  rows.reserve(n_rows);
  for (std::size_t r = 0; r < n_rows; ++r) {
    std::vector<double> row;
    try {
      row = ReadRow(f);
    } catch (const std::exception &e) {
      throw std::runtime_error(label + " '" + path + "', row " + std::to_string(r) + ": " + e.what());
    }
    if (row.empty()) {
      throw std::runtime_error(label + " '" + path + "': row " + std::to_string(r) + " missing or empty (expected " +
                               std::to_string(n_rows) + " comma-separated rows)");
    }
    rows.push_back(std::move(row));
  }
  return rows;
}

struct ParamRange {
  const char *name;
  double lo;
  double hi;
};

// Accepted ranges for live-tunable doubles (bounds inclusive). They reject values that would make the
// controller ill-defined (std::clamp with lo > hi is UB, negative QP weights, zero/negative rates...).
constexpr ParamRange kParamRanges[] = {
    {"grip_scale", 0.1, 2.0},           {"brake_grip_scale", 0.1, 2.0},     {"traction_scale", 0.1, 2.0},
    {"v_max", 1.0, 150.0},              {"ilc_step_up", 0.0, 0.2},          {"ilc_step_down", 0.0, 0.3},
    {"ilc_max_scale", 0.85, 2.0},       {"mpc_w_ey", 0.0, 1e5},             {"mpc_w_course", 0.0, 1e5},
    {"mpc_w_yaw", 0.0, 1e5},            {"mpc_w_du", 0.0, 1e5},             {"mpc_alpha_r_limit", 0.005, 0.5},
    {"mpc_alpha_f_limit", 0.005, 0.6},  {"mpc_border_margin", -2.0, 5.0},   {"steer_delay_s", 0.0, 0.12},
    {"lat_omega", 0.0, 20.0},           {"lat_omega_high", 0.0, 20.0},      {"lat_zeta", 0.0, 10.0},
    {"lat_ki", 0.0, 10.0},              {"lat_int_limit", 0.0, 0.5},        {"steer_limit", 0.01, 1.0},
    {"preview_time", 0.0, 1.0},         {"ff_lead_time", 0.0, 1.0},         {"esp_beta_thresh", 0.0, 1.0},
    {"esp_yaw_thresh", 0.0, 5.0},       {"esp_gain_beta", 0.0, 5000.0},     {"esp_gain_yaw", 0.0, 5000.0},
    {"esp_max_bar", 0.0, 300.0},        {"lon_kp", 0.0, 50.0},              {"lon_ki", 0.0, 50.0},
    {"lon_int_limit", 0.0, 20.0},       {"lon_preview_time", 0.0, 1.0},     {"brake_bias_front", 0.0, 1.0},
    {"brake_rear_margin", 0.0, 1.5},    {"brake_ay_preview", 0.0, 1.0},     {"abs_scale", 0.1, 2.0},
    {"abs_slip_target", 0.01, 0.5},     {"abs_kp", 0.0, 100.0},             {"abs_ki", 0.0, 500.0},
    {"abs_kd", 0.0, 1.0},               {"brake_front_max", 5.0, 300.0},    {"brake_rear_max", 0.0, 300.0},
    {"tc_grip_scale", 0.1, 3.0},        {"tc_grip_corner", 0.1, 3.0},       {"beta_cut", 0.0, 1.0},
    {"beta_cut_full", 0.0, 1.0},        {"tc_slip", 0.0, 1.0},              {"tc_kp", 0.0, 100.0},
    {"tc_ki", 0.0, 500.0},              {"upshift_rpm", 3000.0, 8000.0},    {"downshift_margin", 0.0, 8000.0},
    {"downshift_margin_corner", 0.0, 8000.0}, {"shift_cooldown", 0.0, 5.0}, {"shift_lookahead", 0.0, 0.5},
    {"control_rate_hz", 10.0, 1000.0},
    {"sim_out_timeout_s", 0.02, 2.0},
};

// Read only once in the constructor: a live change would be silently ignored, so it is rejected.
bool IsStartupOnlyParameter(const std::string &name) {
  return name == "control_rate_hz" || name == "racing_line_file" || name == "inner_track_file" ||
         name == "outer_track_file" || name == "use_csv_speed" || name == "ilc_init_file" || name.rfind("vehicle.", 0) == 0;
}

bool CommandIsFinite(const Command &c) {
  return std::isfinite(c.steer) && std::isfinite(c.pedal) && std::isfinite(c.brake_fl) &&
         std::isfinite(c.brake_fr) && std::isfinite(c.brake_rl) && std::isfinite(c.brake_rr);
}

}  // namespace

ControlNode::ControlNode(const rclcpp::NodeOptions &node_options)
    : rclcpp::Node("base_software_control", node_options) {

  const ControllerParams d{};
  declare_parameter<double>("grip_scale", d.grip_scale);
  declare_parameter<double>("brake_grip_scale", d.brake_grip_scale);
  declare_parameter<double>("traction_scale", d.traction_scale);
  declare_parameter<double>("v_max", d.v_max);

  // Iterative Learning Control (ILC)
  declare_parameter<bool>("ilc_enable", d.ilc_enable);
  declare_parameter<double>("ilc_step_up", d.ilc_step_up);
  declare_parameter<double>("ilc_step_down", d.ilc_step_down);
  declare_parameter<double>("ilc_max_scale", d.ilc_max_scale);

  // Nonlinear RTI-MPC parameters
  declare_parameter<bool>("use_mpc", d.use_mpc);
  declare_parameter<double>("mpc_w_ey", d.mpc_w_ey);
  declare_parameter<double>("mpc_w_course", d.mpc_w_course);
  declare_parameter<double>("mpc_w_yaw", d.mpc_w_yaw);
  declare_parameter<double>("mpc_w_du", d.mpc_w_du);
  declare_parameter<double>("mpc_alpha_r_limit", d.mpc_alpha_r_limit);
  declare_parameter<double>("mpc_alpha_f_limit", d.mpc_alpha_f_limit);
  declare_parameter<double>("mpc_border_margin", d.mpc_border_margin);
  declare_parameter<double>("steer_delay_s", d.steer_delay_s);

  // Fallback PID + steering saturation
  declare_parameter<double>("lat_omega", d.lat_omega);
  declare_parameter<double>("lat_omega_high", d.lat_omega_high);
  declare_parameter<double>("lat_zeta", d.lat_zeta);
  declare_parameter<double>("lat_ki", d.lat_ki);
  declare_parameter<double>("lat_int_limit", d.lat_int_limit);
  declare_parameter<double>("steer_limit", d.steer_limit);
  declare_parameter<double>("preview_time", d.preview_time);
  declare_parameter<double>("ff_lead_time", d.ff_lead_time);

  // ESP backup
  declare_parameter<bool>("esp_enable", d.esp_enable);
  declare_parameter<double>("esp_beta_thresh", d.esp_beta_thresh);
  declare_parameter<double>("esp_yaw_thresh", d.esp_yaw_thresh);
  declare_parameter<double>("esp_gain_beta", d.esp_gain_beta);
  declare_parameter<double>("esp_gain_yaw", d.esp_gain_yaw);
  declare_parameter<double>("esp_max_bar", d.esp_max_bar);

  // Longitudinal & brakes / ABS
  declare_parameter<double>("lon_kp", d.lon_kp);
  declare_parameter<double>("lon_ki", d.lon_ki);
  declare_parameter<double>("lon_int_limit", d.lon_int_limit);
  declare_parameter<double>("lon_preview_time", d.lon_preview_time);

  declare_parameter<bool>("dynamic_brake_bias", d.dynamic_brake_bias);
  declare_parameter<double>("brake_bias_front", d.brake_bias_front);
  declare_parameter<double>("brake_rear_margin", d.brake_rear_margin);
  declare_parameter<double>("brake_ay_preview", d.brake_ay_preview);
  declare_parameter<double>("abs_scale", d.abs_scale);
  declare_parameter<bool>("abs_enable", d.abs_enable);
  declare_parameter<double>("abs_slip_target", d.abs_slip_target);
  declare_parameter<double>("abs_kp", d.abs_kp);
  declare_parameter<double>("abs_ki", d.abs_ki);
  declare_parameter<double>("abs_kd", d.abs_kd);
  declare_parameter<double>("brake_front_max", d.brake_front_max);
  declare_parameter<double>("brake_rear_max", d.brake_rear_max);

  // Traction control
  declare_parameter<double>("tc_grip_scale", d.tc_grip_scale);
  declare_parameter<double>("tc_grip_corner", d.tc_grip_corner);
  declare_parameter<double>("beta_cut", d.beta_cut);
  declare_parameter<double>("beta_cut_full", d.beta_cut_full);
  declare_parameter<double>("tc_slip", d.tc_slip);
  declare_parameter<double>("tc_kp", d.tc_kp);
  declare_parameter<double>("tc_ki", d.tc_ki);

  // Gearshift
  declare_parameter<double>("upshift_rpm", d.upshift_rpm);
  declare_parameter<double>("downshift_margin", d.downshift_margin);
  declare_parameter<double>("downshift_margin_corner", d.downshift_margin_corner);
  declare_parameter<double>("shift_cooldown", d.shift_cooldown);
  declare_parameter<double>("shift_lookahead", d.shift_lookahead);

  declare_parameter<bool>("debug_log", false);
  control_rate_hz_ = declare_parameter<double>("control_rate_hz", 100.0);
  // [s] /sim_out older than this (or with a frozen stamp) -> failsafe command instead of Step()
  sim_out_timeout_s_ = declare_parameter<double>("sim_out_timeout_s", 0.10);
  if (!std::isfinite(control_rate_hz_) || control_rate_hz_ < 10.0 || control_rate_hz_ > 1000.0) {
    throw std::runtime_error("control_rate_hz must be in [10, 1000] Hz, got " + std::to_string(control_rate_hz_));
  }

  // Racing line: 3 rows (x, y, v). Any problem here is fatal (clear message, caught in main()).
  const std::string racing_line_param = declare_parameter<std::string>("racing_line_file", "");
  if (racing_line_param.empty()) {
    throw std::runtime_error("parameter 'racing_line_file' is not set (load param/constants.param.yaml)");
  }
  const std::string racing_line_file = ExpandHome(racing_line_param);
  const std::vector<std::vector<double>> line_rows = LoadCsvRows(racing_line_file, 3, "racing line");
  const std::vector<double> &x = line_rows[0];
  const std::vector<double> &y = line_rows[1];
  const std::vector<double> &v = line_rows[2];
  if (x.size() != y.size() || x.size() != v.size()) {
    throw std::runtime_error("racing line '" + racing_line_file + "': rows X/Y/V have different sizes (" +
                             std::to_string(x.size()) + "/" + std::to_string(y.size()) + "/" +
                             std::to_string(v.size()) + ")");
  }

  // Vehicle constants (constants.param.yaml)
  VehicleModel &veh = controller_.veh;
  veh.m         = declare_parameter<double>("vehicle.mass", veh.m);
  veh.a         = declare_parameter<double>("vehicle.lf", veh.a);
  veh.b         = declare_parameter<double>("vehicle.lr", veh.b);
  veh.h         = declare_parameter<double>("vehicle.h_cog", veh.h);
  veh.track_f   = declare_parameter<double>("vehicle.track_f", veh.track_f);
  veh.track_r   = declare_parameter<double>("vehicle.track_r", veh.track_r);
  veh.CdA       = declare_parameter<double>("vehicle.CdA", veh.CdA);
  veh.ClfA      = declare_parameter<double>("vehicle.ClfA", veh.ClfA);
  veh.ClrA      = declare_parameter<double>("vehicle.ClrA", veh.ClrA);
  veh.Rw        = declare_parameter<double>("vehicle.wheel_radius", veh.Rw);
  veh.Rw_f      = declare_parameter<double>("vehicle.wheel_radius_front", veh.Rw_f);
  veh.T_eb      = declare_parameter<double>("vehicle.engine_brake_torque", veh.T_eb);
  const double k_brake_legacy = declare_parameter<double>("vehicle.K_brake", 1.45e-4);
  veh.K_brake_f = declare_parameter<double>("vehicle.K_brake_f", k_brake_legacy);
  veh.K_brake_r = declare_parameter<double>("vehicle.K_brake_r", k_brake_legacy);
  veh.k_us      = declare_parameter<double>("vehicle.k_us", veh.k_us);
  veh.Iz        = declare_parameter<double>("vehicle.Iz", veh.Iz);
  veh.Bf        = declare_parameter<double>("vehicle.Bf", veh.Bf);
  veh.Cf        = declare_parameter<double>("vehicle.Cf", veh.Cf);
  veh.df0       = declare_parameter<double>("vehicle.df0", veh.df0);
  veh.df1       = declare_parameter<double>("vehicle.df1", veh.df1);
  veh.Br        = declare_parameter<double>("vehicle.Br", veh.Br);
  veh.Cr        = declare_parameter<double>("vehicle.Cr", veh.Cr);
  veh.dr0       = declare_parameter<double>("vehicle.dr0", veh.dr0);
  veh.dr1       = declare_parameter<double>("vehicle.dr1", veh.dr1);
  veh.mu0_f     = declare_parameter<double>("vehicle.mu0_f", veh.mu0_f);
  veh.mu1_f     = declare_parameter<double>("vehicle.mu1_f", veh.mu1_f);
  veh.mu0_r     = declare_parameter<double>("vehicle.mu0_r", veh.mu0_r);
  veh.mu1_r     = declare_parameter<double>("vehicle.mu1_r", veh.mu1_r);

  const std::vector<double> G = declare_parameter<std::vector<double>>(
      "vehicle.gear_ratios", std::vector<double>(veh.G.begin(), veh.G.end()));
  if (G.size() != veh.G.size()) {
    throw std::runtime_error("vehicle.gear_ratios must have 6 elements");
  }
  for (double g : G) {
    if (!std::isfinite(g) || g <= 0.0) throw std::runtime_error("vehicle.gear_ratios must be finite and > 0");
  }
  std::copy(G.begin(), G.end(), veh.G.begin());
  {
    const std::pair<const char *, double> positive[] = {
        {"vehicle.mass", veh.m},         {"vehicle.lf", veh.a},          {"vehicle.lr", veh.b},
        {"vehicle.track_f", veh.track_f}, {"vehicle.track_r", veh.track_r}, {"vehicle.Iz", veh.Iz},
        {"vehicle.wheel_radius", veh.Rw}, {"vehicle.wheel_radius_front", veh.Rw_f},
        {"vehicle.K_brake_f", veh.K_brake_f}, {"vehicle.K_brake_r", veh.K_brake_r},
        {"vehicle.Bf", veh.Bf}, {"vehicle.Cf", veh.Cf}, {"vehicle.Br", veh.Br}, {"vehicle.Cr", veh.Cr},
        {"vehicle.df0", veh.df0}, {"vehicle.dr0", veh.dr0}, {"vehicle.mu0_f", veh.mu0_f}, {"vehicle.mu0_r", veh.mu0_r}};
    for (const auto &pv : positive) {
      if (!std::isfinite(pv.second) || pv.second <= 0.0) {
        throw std::runtime_error(std::string(pv.first) + " must be finite and > 0, got " + std::to_string(pv.second));
      }
    }
    const double non_negative[] = {veh.h, veh.CdA, veh.ClfA, veh.ClrA};
    for (double nnv : non_negative) {
      if (!std::isfinite(nnv) || nnv < 0.0) {
        throw std::runtime_error("vehicle.{cog_height,CdA,ClfA,ClrA} must be finite and >= 0");
      }
    }
    if (veh.Cf < 0.85 || veh.Cr < 0.85) {
      throw std::runtime_error("vehicle.Cf and vehicle.Cr must be >= 0.85 for Pacejka stability");
    }
    const double finite_only[] = {veh.T_eb, veh.k_us, veh.df1, veh.dr1, veh.mu1_f, veh.mu1_r};
    for (double fv : finite_only) {
      if (!std::isfinite(fv)) throw std::runtime_error("vehicle.* parameters must be finite");
    }
  }
  veh.L  = veh.a + veh.b;
  veh.c2 = 0.5 * veh.rho * veh.CdA;
  controller_.params.use_csv_speed = declare_parameter<bool>("use_csv_speed", false);

  // Validate the whole initial configuration with the same rules used for live changes.
  {
    const auto names = list_parameters({}, 10).names;
    const auto initial = ValidateParameters(get_parameters(names));
    if (!initial.successful) {
      throw std::runtime_error("invalid parameter configuration: " + initial.reason);
    }
  }

  ReadParameters();
  controller_.LoadTrack(x, y, v);

  // v4.4.2: optional ILC start-up profile (per-bin speed multipliers learned on the best lap of a previous run,
  // written by mpc_tuning/replay). Rejected if it was made for a different racing line (length / bin count).
  const std::string ilc_param = declare_parameter<std::string>("ilc_init_file", "");
  if (!ilc_param.empty()) {
    const std::string ilc_file = ExpandHome(ilc_param);
    std::vector<double> ilc0;
    double ilc_len = 0.0;
    std::string ilc_line;
    const std::size_t slash_pos = racing_line_file.find_last_of("/\\");
    const std::string line_name =
        (slash_pos == std::string::npos) ? racing_line_file : racing_line_file.substr(slash_pos + 1);
    if (!LoadIlcInitFile(ilc_file, ilc0, ilc_len, &ilc_line)) {
      RCLCPP_WARN(get_logger(), "ILC init file '%s' not readable: starting from ILC = 1.0", ilc_file.c_str());
    } else if (ilc_line.empty()) {
      RCLCPP_WARN(get_logger(), "ILC init file '%s' missing '# racing_line=' metadata: ignored", ilc_file.c_str());
    } else if (ilc_line != line_name) {
      // v4.4.3: lines of similar length (traj_filo2 5212.6 m / traj_filo5 5212.8 m) passed the length check
      RCLCPP_WARN(get_logger(), "ILC init file '%s' made for '%s', current racing line is '%s': ignored",
                  ilc_file.c_str(), ilc_line.c_str(), line_name.c_str());
    } else if (!std::isfinite(ilc_len) || std::abs(ilc_len - controller_.track_length()) > 0.5) {
      RCLCPP_WARN(get_logger(), "ILC init file '%s' made for a %.1f m line, current line is %.1f m: ignored",
                  ilc_file.c_str(), ilc_len, controller_.track_length());
    } else if (!controller_.SetIlcInit(ilc0)) {
      RCLCPP_WARN(get_logger(), "ILC init file '%s': %zu bins, controller expects %zu: ignored",
                  ilc_file.c_str(), ilc0.size(), controller_.ilc_scale().size());
    } else {
      double mean = 0.0;
      for (double sc : controller_.ilc_scale()) mean += sc;
      mean /= static_cast<double>(controller_.ilc_scale().size());
      RCLCPP_INFO(get_logger(), "ILC start-up profile loaded from '%s' (%zu bins, mean scale %.4f)",
                  ilc_file.c_str(), controller_.ilc_scale().size(), mean);
    }
  }

  // Inner/outer track borders for the exact MPC track-limit constraints (row 0 = S, row 1 = X, row 2 = Y).
  // Not fatal (the car can still drive), but a failure is reported loudly: the track-limit bounds fall back to +-5 m.
  const std::string inner_file = ExpandHome(declare_parameter<std::string>(
      "inner_track_file", "$HOME/sim_challenge/trajectory_db/track_lines/inner_track_line.csv"));
  const std::string outer_file = ExpandHome(declare_parameter<std::string>(
      "outer_track_file", "$HOME/sim_challenge/trajectory_db/track_lines/outer_track_line.csv"));
  std::string border_error;
  std::size_t n_in = 0, n_out = 0;
  try {
    const auto in_rows  = LoadCsvRows(inner_file, 3, "inner track border");
    const auto out_rows = LoadCsvRows(outer_file, 3, "outer track border");
    n_in  = in_rows[1].size();
    n_out = out_rows[1].size();
    if (!controller_.LoadTrackBorders(in_rows[1], in_rows[2], out_rows[1], out_rows[2])) {
      border_error = "border data rejected (need >= 10 finite points per border and equal X/Y row sizes; got inner " +
                     std::to_string(in_rows[1].size()) + "/" + std::to_string(in_rows[2].size()) + ", outer " +
                     std::to_string(out_rows[1].size()) + "/" + std::to_string(out_rows[2].size()) + ")";
    }
  } catch (const std::exception &e) {
    border_error = e.what();
  }
  if (border_error.empty()) {
    RCLCPP_INFO(get_logger(), "Track borders loaded for MPC track-limit constraints (%zu / %zu pts).", n_in, n_out);
  } else {
    RCLCPP_ERROR(get_logger(),
                 "TRACK BORDERS NOT LOADED: %s. The MPC track-limit bounds fall back to +-5 m around the racing line: "
                 "track-limit protection is DEGRADED.", border_error.c_str());
  }

  logged_profile_version_ = controller_.profile_version();
  RCLCPP_INFO(get_logger(),
              "Racing line loaded: %zu pts, %.1f m | MPC=%d | profile est lap %.2f s (lat=%.2f, brk=%.2f, drv=%.2f)",
              x.size(), controller_.track_length(), static_cast<int>(controller_.params.use_mpc),
              EstimateProfileLapTime(), controller_.params.grip_scale, controller_.params.brake_grip_scale,
              controller_.params.traction_scale);

  // Live parameters: validate before they are set, copy them into the controller only after a change.
  on_set_params_handle_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> &params) { return ValidateParameters(params); });
  post_set_params_handle_ = add_post_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> &) { params_dirty_.store(true, std::memory_order_release); });
  params_initialized_ = true;

  // Defer pub/sub and timer creation until parameters, track, ILC, and borders are fully initialized.
  auto qos_best_effort = rclcpp::QoS(rclcpp::QoSInitialization(RMW_QOS_POLICY_HISTORY_KEEP_LAST, 1));
  qos_best_effort.best_effort();
  rclcpp::SubscriptionOptions options;
  options.callback_group = sub_callback_group_;
  sub_sim_out_ = create_subscription<custom_msgs::msg::SimOut>(
      "/sim_out", qos_best_effort, std::bind(&ControlNode::SimOutCbk, this, std::placeholders::_1), options);

  auto qos_reliable = rclcpp::QoS(rclcpp::QoSInitialization(RMW_QOS_POLICY_HISTORY_KEEP_LAST, 1));
  qos_reliable.reliable();
  pub_command_ = create_publisher<custom_msgs::msg::SimIn>("/sim_in", qos_reliable);

  timer_ = rclcpp::create_timer(this, clock_, rclcpp::Duration::from_seconds(1.0 / control_rate_hz_),
                                std::bind(&ControlNode::TimerLoop, this), timer_callback_group_);

  RCLCPP_INFO(get_logger(), "%s node started!", get_name());
}

ControlNode::~ControlNode() { RCLCPP_INFO(get_logger(), "%s destructor!", get_name()); }

double ControlNode::EstimateProfileLapTime() const {
  const auto &vp = controller_.profile();
  if (vp.empty()) return 0.0;
  const double ds = controller_.track_length() / static_cast<double>(vp.size());
  double t = 0.0;
  for (double v : vp) t += ds / std::max(v, 1.0);
  return t;
}

void ControlNode::SimOutCbk(const custom_msgs::msg::SimOut::SharedPtr msg) {
  const auto now = SteadyClock::now();
  std::lock_guard<std::mutex> lock(sim_out_msg_mutex_);
  sim_out_msg_ = msg;
  sim_out_rx_time_ = now;
  ++sim_out_seq_;
}

rcl_interfaces::msg::SetParametersResult ControlNode::ValidateParameters(
    const std::vector<rclcpp::Parameter> &params) {
  rcl_interfaces::msg::SetParametersResult res;
  res.successful = true;
  for (const auto &p : params) {
    const std::string &name = p.get_name();
    if (params_initialized_ && IsStartupOnlyParameter(name)) {
      res.successful = false;
      res.reason = "'" + name + "' is read only at start-up (restart the node to change it)";
      return res;
    }
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      const double v = p.as_double();
      if (!std::isfinite(v)) {
        res.successful = false;
        res.reason = "'" + name + "' must be finite";
        return res;
      }
      for (const auto &r : kParamRanges) {
        if (name == r.name && (v < r.lo || v > r.hi)) {
          res.successful = false;
          res.reason = "'" + name + "' = " + std::to_string(v) + " outside [" + std::to_string(r.lo) + ", " +
                       std::to_string(r.hi) + "]";
          return res;
        }
      }
    } else if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
      for (double v : p.as_double_array()) {
        if (!std::isfinite(v)) {
          res.successful = false;
          res.reason = "'" + name + "' must contain only finite values";
          return res;
        }
      }
    }
  }
  auto pending_double = [this, &params](const char *key) {
    for (const auto &p : params) {
      if (p.get_name() == key && p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
        return p.as_double();
      }
    }
    return get_parameter(key).as_double();
  };
  const double beta_cut = pending_double("beta_cut");
  const double beta_cut_full = pending_double("beta_cut_full");
  if (beta_cut >= beta_cut_full) {
    res.successful = false;
    res.reason = "'beta_cut' must be strictly less than 'beta_cut_full'";
    return res;
  }
  const double rate_hz = pending_double("control_rate_hz");
  const double timeout_s = pending_double("sim_out_timeout_s");
  const double min_timeout = std::max(0.02, 1.5 / std::max(rate_hz, 10.0));
  if (timeout_s < min_timeout) {
    res.successful = false;
    res.reason = "'sim_out_timeout_s' must be >= max(0.02, 1.5 / control_rate_hz)";
    return res;
  }
  if (8000.0 - pending_double("downshift_margin") < 1500.0 ||
      8000.0 - pending_double("downshift_margin_corner") < 1500.0) {
    res.successful = false;
    res.reason = "'downshift_margin' and 'downshift_margin_corner' must keep downshift target >= 1500 RPM";
    return res;
  }
  return res;
}

// Copies all live parameters into the controller. Called once at start-up and then only when a parameter
// actually changed (post-set callback), never unconditionally in the control loop.
void ControlNode::ReadParameters() {
  ControllerParams &p = controller_.params;
  p.grip_scale       = get_parameter("grip_scale").as_double();
  p.brake_grip_scale = get_parameter("brake_grip_scale").as_double();
  p.traction_scale   = get_parameter("traction_scale").as_double();
  p.v_max            = get_parameter("v_max").as_double();

  p.ilc_enable       = get_parameter("ilc_enable").as_bool();
  p.ilc_step_up      = get_parameter("ilc_step_up").as_double();
  p.ilc_step_down    = get_parameter("ilc_step_down").as_double();
  p.ilc_max_scale    = get_parameter("ilc_max_scale").as_double();

  p.use_mpc           = get_parameter("use_mpc").as_bool();
  p.mpc_w_ey          = get_parameter("mpc_w_ey").as_double();
  p.mpc_w_course      = get_parameter("mpc_w_course").as_double();
  p.mpc_w_yaw         = get_parameter("mpc_w_yaw").as_double();
  p.mpc_w_du          = get_parameter("mpc_w_du").as_double();
  p.mpc_alpha_r_limit = get_parameter("mpc_alpha_r_limit").as_double();
  p.mpc_alpha_f_limit = get_parameter("mpc_alpha_f_limit").as_double();
  p.mpc_border_margin = get_parameter("mpc_border_margin").as_double();
  p.steer_delay_s     = get_parameter("steer_delay_s").as_double();

  p.lat_omega        = get_parameter("lat_omega").as_double();
  p.lat_omega_high   = get_parameter("lat_omega_high").as_double();
  p.lat_zeta         = get_parameter("lat_zeta").as_double();
  p.lat_ki           = get_parameter("lat_ki").as_double();
  p.lat_int_limit    = get_parameter("lat_int_limit").as_double();
  p.steer_limit      = get_parameter("steer_limit").as_double();
  p.preview_time     = get_parameter("preview_time").as_double();
  p.ff_lead_time     = get_parameter("ff_lead_time").as_double();

  p.esp_enable       = get_parameter("esp_enable").as_bool();
  p.esp_beta_thresh  = get_parameter("esp_beta_thresh").as_double();
  p.esp_yaw_thresh   = get_parameter("esp_yaw_thresh").as_double();
  p.esp_gain_beta    = get_parameter("esp_gain_beta").as_double();
  p.esp_gain_yaw     = get_parameter("esp_gain_yaw").as_double();
  p.esp_max_bar      = get_parameter("esp_max_bar").as_double();

  p.lon_kp           = get_parameter("lon_kp").as_double();
  p.lon_ki           = get_parameter("lon_ki").as_double();
  p.lon_int_limit    = get_parameter("lon_int_limit").as_double();
  p.lon_preview_time = get_parameter("lon_preview_time").as_double();

  p.dynamic_brake_bias = get_parameter("dynamic_brake_bias").as_bool();
  p.brake_bias_front   = get_parameter("brake_bias_front").as_double();
  p.brake_rear_margin  = get_parameter("brake_rear_margin").as_double();
  p.brake_ay_preview   = get_parameter("brake_ay_preview").as_double();
  p.abs_scale          = get_parameter("abs_scale").as_double();
  p.abs_enable         = get_parameter("abs_enable").as_bool();
  p.abs_slip_target    = get_parameter("abs_slip_target").as_double();
  p.abs_kp             = get_parameter("abs_kp").as_double();
  p.abs_ki             = get_parameter("abs_ki").as_double();
  p.abs_kd             = get_parameter("abs_kd").as_double();
  p.brake_front_max    = get_parameter("brake_front_max").as_double();
  p.brake_rear_max     = get_parameter("brake_rear_max").as_double();

  p.tc_grip_scale    = get_parameter("tc_grip_scale").as_double();
  p.tc_grip_corner   = get_parameter("tc_grip_corner").as_double();
  p.beta_cut         = get_parameter("beta_cut").as_double();
  p.beta_cut_full    = get_parameter("beta_cut_full").as_double();
  p.tc_slip          = get_parameter("tc_slip").as_double();
  p.tc_kp            = get_parameter("tc_kp").as_double();
  p.tc_ki            = get_parameter("tc_ki").as_double();

  p.upshift_rpm             = get_parameter("upshift_rpm").as_double();
  p.downshift_margin        = get_parameter("downshift_margin").as_double();
  p.downshift_margin_corner = get_parameter("downshift_margin_corner").as_double();
  p.shift_cooldown          = get_parameter("shift_cooldown").as_double();
  p.shift_lookahead         = get_parameter("shift_lookahead").as_double();

  debug_log_         = get_parameter("debug_log").as_bool();
  sim_out_timeout_s_ = get_parameter("sim_out_timeout_s").as_double();
}

void ControlNode::ApplyParameterChanges() {
  const ControllerParams old = controller_.params;
  ReadParameters();
  const ControllerParams &p = controller_.params;
  const bool profile_changed = p.grip_scale != old.grip_scale || p.brake_grip_scale != old.brake_grip_scale ||
                               p.traction_scale != old.traction_scale || p.v_max != old.v_max ||
                               p.ilc_enable != old.ilc_enable || p.ilc_max_scale != old.ilc_max_scale ||
                               p.brake_front_max != old.brake_front_max || p.brake_rear_max != old.brake_rear_max;
  if (profile_changed) {
    // Asynchronous rebuild on the worker thread (the synchronous one took ~14 ms > control period)
    rebuild_base_version_ = controller_.profile_version();
    controller_.RequestProfileRebuild();
    profile_rebuild_requested_ = true;
    RCLCPP_INFO(get_logger(), "Speed profile rebuild requested (lat=%.2f, brk=%.2f, drv=%.2f, v_max=%.1f)",
                p.grip_scale, p.brake_grip_scale, p.traction_scale, p.v_max);
  }
}

void ControlNode::Publish(const Command &cmd) {
  custom_msgs::msg::SimIn out{};
  out.steering_cmd          = cmd.steer;
  out.accelerator_pedal_cmd = cmd.pedal;
  out.gear_cmd              = static_cast<double>(cmd.gear);
  out.brake_fl_cmd          = cmd.brake_fl;
  out.brake_fr_cmd          = cmd.brake_fr;
  out.brake_rl_cmd          = cmd.brake_rl;
  out.brake_rr_cmd          = cmd.brake_rr;
  out.push_to_pass_cmd      = 0.0;
  pub_command_->publish(out);
  last_out_      = out;
  have_last_cmd_ = true;
}

void ControlNode::TimerLoop() {
  if (params_dirty_.exchange(false, std::memory_order_acq_rel)) {
    ApplyParameterChanges();
  }

  custom_msgs::msg::SimOut::SharedPtr msg;
  SteadyClock::time_point rx_time;
  std::uint64_t rx_seq = 0;
  {
    std::lock_guard<std::mutex> lock(sim_out_msg_mutex_);
    msg     = sim_out_msg_;
    rx_time = sim_out_rx_time_;
    rx_seq  = sim_out_seq_;
  }
  if (!msg) {
    return;
  }

  // ---- /sim_out staleness failsafe: no message, or a frozen stamp, for longer than sim_out_timeout_s
  const auto now     = SteadyClock::now();
  const double stamp = static_cast<double>(msg->stamp.sec) + 1e-9 * static_cast<double>(msg->stamp.nanosec);
  if (stamp != last_stamp_seen_) {
    last_stamp_seen_   = stamp;
    last_stamp_change_ = now;
  }
  const double rx_age    = std::chrono::duration<double>(now - rx_time).count();
  const double stamp_age = std::chrono::duration<double>(now - last_stamp_change_).count();
  if (rx_age > sim_out_timeout_s_ || (stamp > 0.0 && stamp_age > sim_out_timeout_s_)) {
    if (!in_failsafe_) {
      RCLCPP_ERROR(get_logger(),
                   "/sim_out stale (rx age %.0f ms, stamp age %.0f ms > %.0f ms): FAILSAFE (hold steer, pedal 0, "
                   "moderate brake)", 1e3 * rx_age, 1e3 * stamp_age, 1e3 * sim_out_timeout_s_);
      in_failsafe_ = true;
    }
    RCLCPP_WARN_THROTTLE(get_logger(), *clock_, 1000, "/sim_out still stale (%.0f ms): failsafe active",
                         1e3 * std::max(rx_age, stamp > 0.0 ? stamp_age : 0.0));
    Publish(controller_.SafeCommand());
    return;
  }
  if (in_failsafe_) {
    RCLCPP_WARN(get_logger(), "/sim_out fresh again: leaving failsafe");
    in_failsafe_ = false;
  }

  // ---- Same sample as last tick (timer faster than /sim_out): do not re-run Step(), re-publish
  const bool same_sample = (stamp > 0.0) ? (stamp == last_stamp_processed_) : (rx_seq == last_seq_processed_);
  if (same_sample && have_last_cmd_) {
    pub_command_->publish(last_out_);
    return;
  }
  last_stamp_processed_ = stamp;
  last_seq_processed_   = rx_seq;

  VehicleState st;
  st.t_sim           = stamp;
  st.x               = msg->x;
  st.y               = msg->y;
  st.heading         = msg->heading;
  st.vx              = msg->vx;
  st.vy              = msg->vy;
  st.yaw_rate        = msg->omegaz;
  st.ax              = msg->ax;
  st.ay              = msg->ay;
  st.steer_angle     = msg->steering_wheel_angle;
  st.has_steer_angle = true;
  st.engine_rpm      = msg->engine_rpm;
  // lround(NaN) is UB: invalid / out-of-range gear -> 0 (RacingController keeps the last valid gear)
  const double gear_raw = msg->gear_data;
  st.gear            = (std::isfinite(gear_raw) && gear_raw > 0.5 && gear_raw < 6.5)
                           ? static_cast<int>(std::lround(gear_raw)) : 0;
  st.wheel_fl        = msg->wheel_fl;
  st.wheel_fr        = msg->wheel_fr;
  st.wheel_rl        = msg->wheel_rl;
  st.wheel_rr        = msg->wheel_rr;
  st.brake_p_fl      = msg->brake_fl_pressure;
  st.brake_p_fr      = msg->brake_fr_pressure;
  st.brake_p_rl      = msg->brake_rl_pressure;
  st.brake_p_rr      = msg->brake_rr_pressure;
  st.track_limit_any = msg->track_limit_fl || msg->track_limit_fr ||
                       msg->track_limit_rl || msg->track_limit_rr;

  Command cmd = controller_.Step(st, 1.0 / control_rate_hz_);
  if (profile_rebuild_requested_ && controller_.profile_version() != rebuild_base_version_) {
    logged_profile_version_    = controller_.profile_version();
    profile_rebuild_requested_ = false;
    RCLCPP_INFO(get_logger(), "Speed profile rebuilt: est lap %.2f s", EstimateProfileLapTime());
  }
  if (!CommandIsFinite(cmd)) {  // defence in depth: Step() already guarantees finite outputs
    RCLCPP_ERROR_THROTTLE(get_logger(), *clock_, 1000, "Non-finite command from controller: failsafe command sent");
    cmd = controller_.SafeCommand();
  }
  Publish(cmd);

  const Diagnostics &dg = controller_.diag();
  if (dg.fault_count != last_fault_count_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *clock_, 1000,
                         "[FAULT] invalid input / numerical fault handled by the safe path (total %d)",
                         dg.fault_count);
    last_fault_count_ = dg.fault_count;
  }
  if (dg.override_w > 0.05) {
    RCLCPP_WARN_THROTTLE(get_logger(), *clock_, 250,
                         "[OVERRIDE] s=%.0f v=%.1f ar=%+.1fd beta=%+.1fd w_em=%.2f st=%+.3f admm=%d mpc=%.2fms",
                         dg.s, st.vx, dg.alpha_r * 57.2958, dg.beta * 57.2958, dg.override_w, cmd.steer,
                         dg.admm_iters, dg.mpc_ms);
  }
  if (debug_log_ && (++log_counter_ % 20 == 0)) {
    RCLCPP_INFO(get_logger(),
                "s %.0f ey %+.2f v %.1f/%.1f ar %+.3f(p %.3f) st %+.3f mpc %.2fms(%dit) ilc %.3f(L%d) rw %.4f/%.4f eff %.2f ped %.2f brk %.0f/%.0f g %d",
                dg.s, dg.e_y, st.vx, dg.v_ref, dg.alpha_r, dg.pred_alpha_r, cmd.steer, dg.mpc_ms,
                dg.admm_iters, dg.ilc_mean_scale, dg.ilc_lap, dg.rw_f_est, dg.rw_r_est, dg.brake_eff,
                cmd.pedal, cmd.brake_fl, cmd.brake_rl, cmd.gear);
  }
}

}  // namespace control
