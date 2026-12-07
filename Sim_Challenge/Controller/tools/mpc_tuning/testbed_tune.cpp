#include <cstdlib>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <fstream>
#include <iostream>
#include <vector>

#include "control/datatypes.hpp"
#include "control/racing_controller.hpp"

// High-fidelity 500 Hz nonlinear vehicle + actuator + brake-thermal + wheel-slip simulator
// calibrated on 360,000 samples of Yas Marina telemetry (R^2 = 0.9945)
int main(int argc, char** argv) {
  // osc4hz: plant_Iz sigma_f sigma_r ctrl_Iz laps trace.csv [extra_delay_steps]
  double mismatch_rear = 1.0;  // plant rear grip multiplier (override plant_rear_grip=...)
  const double plant_Iz = (argc > 1) ? std::stod(argv[1]) : 1326.3;
  const double sigma_f  = (argc > 2) ? std::stod(argv[2]) : 0.0;
  const double sigma_r  = (argc > 3) ? std::stod(argv[3]) : 0.0;
  const double ctrl_Iz  = (argc > 4) ? std::stod(argv[4]) : 1326.3;
  const int    n_laps   = (argc > 5) ? std::stoi(argv[5]) : 3;
  const std::string trace_p = (argc > 6) ? std::string(argv[6]) : std::string("trace.csv");
  const int    extra_dl = (argc > 7) ? std::stoi(argv[7]) : 0;
  const std::string track_dir = "";
  control::RacingController ctl;
  ctl.veh.Iz = ctrl_Iz;
  // key=value overrides (argv[8..]) for controller params
  for (int ai = 8; ai < argc; ++ai) {
    std::string kv(argv[ai]); auto eq = kv.find('='); if (eq == std::string::npos) continue;
    const std::string k = kv.substr(0, eq); const double v = std::stod(kv.substr(eq + 1));
    if (k == "plant_rear_grip") { mismatch_rear = v; continue; }
    auto& P = ctl.params;
    const std::pair<const char*, double*> dmap[] = {
        {"steer_delay_s", &P.steer_delay_s}, {"mpc_w_du", &P.mpc_w_du}, {"mpc_w_course", &P.mpc_w_course},
        {"mpc_w_ey", &P.mpc_w_ey}, {"mpc_w_yaw", &P.mpc_w_yaw}, {"mpc_alpha_r_limit", &P.mpc_alpha_r_limit},
        {"mpc_alpha_f_limit", &P.mpc_alpha_f_limit}, {"mpc_border_margin", &P.mpc_border_margin},
        {"grip_scale", &P.grip_scale}, {"brake_grip_scale", &P.brake_grip_scale}, {"traction_scale", &P.traction_scale},
        {"v_max", &P.v_max}, {"ilc_step_up", &P.ilc_step_up}, {"ilc_step_down", &P.ilc_step_down},
        {"ilc_max_scale", &P.ilc_max_scale}, {"esp_beta_thresh", &P.esp_beta_thresh}, {"tc_grip_corner", &P.tc_grip_corner},
        {"lon_kp", &P.lon_kp}, {"brake_rear_margin", &P.brake_rear_margin},
        {"upshift_rpm", &P.upshift_rpm}, {"shift_lookahead", &P.shift_lookahead}};
    bool found = false;
    for (const auto& e : dmap) if (k == e.first) { *e.second = v; found = true; }
    if (k == "use_csv_speed") { P.use_csv_speed = (v > 0.5); found = true; }
    if (k == "ilc_enable") { P.ilc_enable = (v > 0.5); found = true; }
    if (k == "esp_enable") { P.esp_enable = (v > 0.5); found = true; }
    if (found) continue;
    else std::fprintf(stderr, "unknown override %s\n", k.c_str());
  }
  std::FILE* ftr = (trace_p == "-") ? nullptr : std::fopen(trace_p.c_str(), "w");
  if (ftr) std::fprintf(ftr, "t,vx,steer_cmd,steer_act,r,vy,ey,ar\n");
  // 4 Hz band-pass (RBJ biquad, fs = 100 Hz, f0 = 4 Hz, Q = 1.2) on the steering command, RMS for vx > 30 m/s
  const double bp_w0 = 2.0 * 3.141592653589793 * 4.0 / 100.0, bp_al = std::sin(bp_w0) / (2.0 * 1.2);
  const double bp_a0 = 1.0 + bp_al, bp_b0 = bp_al / bp_a0, bp_b2 = -bp_al / bp_a0;
  const double bp_a1 = -2.0 * std::cos(bp_w0) / bp_a0, bp_a2 = (1.0 - bp_al) / bp_a0;
  double bp_x1 = 0, bp_x2 = 0, bp_y1 = 0, bp_y2 = 0, bp_sum2 = 0; long bp_n = 0;
  std::vector<double> lap_times; double spin_dist = -1.0, max_af_all = 0.0;
  double Fyf_st = 0.0, Fyr_st = 0.0;

  const char* traj_env = std::getenv("TRAJ");
  const std::string opt_p = traj_env ? std::string(traj_env) : std::string("/home/mbb/sim_challenge/traj_db/optimal.csv");
  const std::string in_p  = track_dir.empty() ? "/home/mbb/sim_challenge/trajectory_db/track_lines/inner_track_line.csv" : (track_dir + "/inner_track_line.csv");
  const std::string out_p = track_dir.empty() ? "/home/mbb/sim_challenge/trajectory_db/track_lines/outer_track_line.csv" : (track_dir + "/outer_track_line.csv");
  std::ifstream ft(opt_p);
  if (!ft.is_open()) { std::cerr << "Cannot open " << opt_p << "\n"; return 1; }
  auto rx = control::ReadRow(ft);
  auto ry = control::ReadRow(ft);
  auto rv = control::ReadRow(ft);

  std::ifstream fi(in_p);
  std::ifstream fo(out_p);
  if (!fi.is_open() || !fo.is_open()) { std::cerr << "Cannot open track_line CSVs\n"; return 1; }
  (void)control::ReadRow(fi); auto ix = control::ReadRow(fi); auto iy = control::ReadRow(fi);
  (void)control::ReadRow(fo); auto ox = control::ReadRow(fo); auto oy = control::ReadRow(fo);

  ctl.LoadTrack(rx, ry, rv);
  ctl.LoadTrackBorders(ix, iy, ox, oy);
  // v4.4.2: ILC start-up file (env ILC_INIT) as the node does with param ilc_init_file
  if (const char* ie = std::getenv("ILC_INIT")) {
    std::vector<double> sc; double len = 0;
    const bool ok = control::LoadIlcInitFile(ie, sc, len) && ctl.SetIlcInit(sc);
    std::printf("ILC init %s: %s (%zu bin)\n", ie, ok ? "caricato" : "RIFIUTATO", sc.size());
  }
  // REAL_GEARBOX=1: gearbox as measured on the real sim (log 07/12/2026): ~208 ms latency with FULL torque in the
  // old gear (no cut), soft limiter at 8000 rpm (~-20% torque). Default (unset) = legacy model (180 ms, cut).
  const bool real_gb = std::getenv("REAL_GEARBOX") != nullptr;

  // Theoretical profile lap time
  double t_prof = 0.0;
  const double ds_p = ctl.track_length() / ctl.profile().size();
  for (double v : ctl.profile()) t_prof += ds_p / std::max(v, 1.0);
  std::printf("Profile est lap time: %.2f s (%dm%05.2fs) | rear_mismatch=%.2f\n",
              t_prof, int(t_prof / 60), std::fmod(t_prof, 60.0), mismatch_rear);

  // Initial state on racing line point 0
  const double psi0 = std::atan2(ry[2] - ry[0], rx[2] - rx[0]);
  double x = rx[0], y = ry[0], psi = psi0;
  double vx = 12.0, vy = 0.0, r = 0.0, ax = 0.0, ay = 0.0;
  double delta_act = 0.0, pedal_act = 0.0;
  std::array<double, 4> p_brk{0, 0, 0, 0};  // [Pa]
  std::array<double, 4> omega{12.0 / 0.3103, 12.0 / 0.3103, 12.0 / 0.3109, 12.0 / 0.3109};
  double brake_temp_eff = 1.0;  // 1.0 cold -> 1.80 hot
  int gear_act = 1, gear_target = 1;
  double shift_timer = 0.0;

  // 500 Hz delay queues: steer 22 steps (44ms), pedal 24 steps (48ms), brake 25 steps (50ms)
  std::deque<double> q_steer(22 + extra_dl, 0.0), q_pedal(24, 0.0);
  std::deque<std::array<double, 4>> q_brake(25, {0, 0, 0, 0});

  control::Command cmd{};
  const double dt_sim = 0.002;
  double dist = 0.0;
  int lap = 0;
  double lap_start_t = 0.0;
  double max_beta = 0.0, max_ar = 0.0, max_ey = 0.0, sum_mpc_ms = 0.0, max_mpc_ms = 0.0;
  double max_step_ms = 0.0, sum_step_ms = 0.0;
  long long sum_admm = 0;
  double steer_prev = 0.0, sum_dsteer2 = 0.0;
  int mpc_calls = 0, spins = 0, off_tracks_any = 0, off_tracks_4 = 0;
  bool last_tl_any = false;
  double lap_max_ey = 0.0, lap_max_ar = 0.0, lap_max_af = 0.0;
  std::vector<double> lap_sbf, lap_sbr, lap_sd;
  double lap_bias_sum = 0.0; int lap_bias_cnt = 0;

  // Torque lookup helper (matches plant)
  constexpr int kNp = 7, kNn = 23;
  constexpr double kPed[kNp] = {0.0, 0.30, 0.40, 0.50, 0.60, 0.75, 1.00};
  constexpr double kTorq[kNn][kNp] = {
      {-22.4,89.2,94.0,119.2,132.2,146.1,153.8},{-27.4,80.3,94.0,120.2,132.2,146.1,167.4},
      {-32.5,67.7,91.2,123.1,142.9,160.7,198.6},{-33.7,60.7,89.2,127.0,157.2,186.2,245.8},
      {-34.5,54.4,89.0,135.1,175.5,216.6,308.6},{-34.0,49.8,89.9,144.7,193.4,245.8,376.9},
      {-33.2,44.6,88.4,150.6,206.2,268.5,421.9},{-32.1,41.9,89.8,155.1,216.1,284.6,448.1},
      {-31.1,39.7,94.1,165.7,231.9,302.1,468.3},{-30.4,35.7,95.9,180.6,251.9,323.9,485.5},
      {-31.2,35.7,95.1,191.3,267.3,343.9,502.7},{-31.1,35.7,97.5,198.7,278.3,359.2,520.0},
      {-30.6,35.7,102.8,206.9,288.2,372.4,537.2},{-30.3,35.7,107.5,216.6,297.8,385.2,532.0},
      {-30.1,35.7,112.2,224.0,304.1,395.2,525.9},{-30.1,35.7,117.3,230.6,310.0,403.0,522.6},
      {-30.1,35.7,118.2,236.4,315.2,409.1,520.6},{-30.1,35.7,122.7,240.4,319.0,413.3,518.7},
      {-30.1,35.7,122.7,243.8,322.2,416.2,516.8},{-30.1,35.7,122.7,247.9,326.6,420.5,517.1},
      {-30.1,35.7,122.7,252.4,331.3,426.0,518.0},{-30.1,35.7,122.7,256.9,336.0,431.1,518.8},
      {-30.1,35.7,122.7,260.3,338.6,431.1,518.8}};
  auto eng_torq = [&](double ped, double rpm) {
    if (rpm > 8000.0 && !std::getenv("REAL_GEARBOX")) return -40.0;  // hard rev limiter cut! (legacy model)
    double rr = std::clamp((rpm - 2500.0) / 250.0, 0.0, double(kNn - 1));
    int i0 = std::min(int(rr), kNn - 2); double w = rr - i0;
    ped = std::clamp(ped, 0.0, 1.0);
    for (int j = 0; j < kNp - 1; ++j) {
      if (ped <= kPed[j + 1]) {
        double wp = (ped - kPed[j]) / (kPed[j + 1] - kPed[j]);
        double t0 = (1 - w) * kTorq[i0][j] + w * kTorq[i0 + 1][j];
        double t1 = (1 - w) * kTorq[i0][j + 1] + w * kTorq[i0 + 1][j + 1];
        return (1 - wp) * t0 + wp * t1;
      }
    }
    return 0.0;
  };

  const auto& veh = ctl.veh;
  const double Fz0f = veh.m * veh.g * veh.b / veh.L;
  const double Fz0r = veh.m * veh.g * veh.a / veh.L;

  // Simulate up to 800 seconds (enough for 6 full laps)
  std::size_t bin_hint = 0, bout_hint = 0;
  for (int step = 0; step < 400000; ++step) {
    const double t_sim = (step + 1) * dt_sim;
    const double G = veh.G[gear_act - 1];
    const double rpm = std::clamp(0.5 * (omega[2] + omega[3]) * G * 30.0 / 3.141592653589793, 1000.0, 8200.0);

    // 100 Hz controller tick (every 5 plant steps)
    if (step % 5 == 0) {
      control::VehicleState st{};
      st.t_sim = t_sim;
      st.x = x; st.y = y; st.heading = psi;
      st.vx = vx; st.vy = vy; st.yaw_rate = r;
      st.ax = ax; st.ay = ay;
      st.steer_angle = delta_act; st.has_steer_angle = true;
      st.engine_rpm = real_gb ? std::min(rpm, 8000.0) : rpm; st.gear = gear_act;
      st.wheel_fl = omega[0]; st.wheel_fr = omega[1];
      st.wheel_rl = omega[2]; st.wheel_rr = omega[3];
      st.brake_p_fl = p_brk[0]; st.brake_p_fr = p_brk[1];
      st.brake_p_rl = p_brk[2]; st.brake_p_rr = p_brk[3];
      st.track_limit_any = last_tl_any;

      const auto t0_s = std::chrono::steady_clock::now();
      cmd = ctl.Step(st, 0.01);
      const double step_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0_s).count();
      sum_step_ms += step_ms;
      max_step_ms = std::max(max_step_ms, step_ms);
      const auto& dg = ctl.diag();
      sum_admm += dg.admm_iters;
      lap_max_ey = std::max(lap_max_ey, std::abs(dg.e_y));
      lap_max_ar = std::max(lap_max_ar, std::abs(dg.alpha_r));
      const double af_now = delta_act - std::atan2(vy + veh.a * r, std::max(vx, 3.0));
      lap_max_af = std::max(lap_max_af, std::abs(af_now));
      if (cmd.brake_fl > 5.0 && vx > 15.0) {
        const double sfl = (vx - omega[0] * 0.3103) / vx;
        const double sfr = (vx - omega[1] * 0.3103) / vx;
        const double srl = (vx - omega[2] * 0.3109) / vx;
        const double srr = (vx - omega[3] * 0.3109) / vx;
        lap_sbf.push_back(std::max(sfl, sfr));
        lap_sbr.push_back(std::max(srl, srr));
        lap_bias_sum += dg.bias_adapt;
        ++lap_bias_cnt;
      }
      if (cmd.pedal > 0.25 && vx > 15.0) {
        const double srl = (omega[2] * 0.3109 - vx) / vx;
        const double srr = (omega[3] * 0.3109 - vx) / vx;
        lap_sd.push_back(std::max(srl, srr));
      }
      if (step % 50 == 0 && lap >= 1 && (std::abs(dg.e_y) > 1.20 || std::abs(dg.alpha_r) > 0.13)) {
        if (false) std::printf("  [WARN] t=%5.1f s=%6.1f ey=%+5.2f vx=%4.1f/%4.1f ax=%+5.1f ay=%+5.1f ar=%+5.1fd af=%+5.1fd st=%+6.3f ped=%.2f brk=%.0f/%.0f\n",
                    t_sim, dg.s, dg.e_y, vx, dg.v_ref, ax, ay, dg.alpha_r*57.2958, af_now*57.2958, cmd.steer, cmd.pedal, cmd.brake_fl, cmd.brake_rl);
      }
      sum_mpc_ms += dg.mpc_ms;
      max_mpc_ms = std::max(max_mpc_ms, dg.mpc_ms);
      if (lap >= 1) {
        max_ey = std::max(max_ey, std::abs(dg.e_y));
        sum_dsteer2 += (cmd.steer - steer_prev) * (cmd.steer - steer_prev);
      }
      steer_prev = cmd.steer;
      if (ftr) std::fprintf(ftr, "%.3f,%.3f,%.5f,%.5f,%.5f,%.4f,%.4f,%.5f\n", t_sim, vx, cmd.steer, delta_act, r, vy, dg.e_y, dg.alpha_r);
      {
        const double yb = bp_b0 * cmd.steer + bp_b2 * bp_x2 - bp_a1 * bp_y1 - bp_a2 * bp_y2;
        bp_x2 = bp_x1; bp_x1 = cmd.steer; bp_y2 = bp_y1; bp_y1 = yb;
        if (vx > 30.0 && t_sim > 5.0) { bp_sum2 += yb * yb; ++bp_n; }
      }
      if (lap >= 1) max_af_all = std::max(max_af_all, std::abs(af_now));
      ++mpc_calls;

      if (cmd.gear != gear_target && shift_timer <= 0.0) {
        gear_target = std::clamp(cmd.gear, 1, 6);
        shift_timer = real_gb ? 0.208 : 0.18;  // 180 ms shift delay! (real sim: 208 ms)
      }
    }

    // Push into 500 Hz actuator delay lines
    q_steer.push_back(cmd.steer); const double u_st = q_steer.front(); q_steer.pop_front();
    q_pedal.push_back(cmd.pedal); const double u_pd = q_pedal.front(); q_pedal.pop_front();
    q_brake.push_back({cmd.brake_fl * 1e5, cmd.brake_fr * 1e5, cmd.brake_rl * 1e5, cmd.brake_rr * 1e5});
    const auto u_br = q_brake.front(); q_brake.pop_front();

    // Actuator dynamics
    const double d_rate = std::clamp((u_st - delta_act) / 0.0169, -3.63, 3.63);
    delta_act = std::clamp(delta_act + d_rate * dt_sim, -0.32, 0.32);
    pedal_act += (dt_sim / (0.002 + dt_sim)) * (u_pd - pedal_act);
    for (int i = 0; i < 4; ++i) {
      const double max_dp = ((i < 2) ? 1.06e8 : 0.76e8) * dt_sim;
      p_brk[i] = std::clamp(p_brk[i] + std::clamp(u_br[i] - p_brk[i], -max_dp, max_dp), 0.0, 100e5);
    }
    if (shift_timer > 0.0) {
      shift_timer -= dt_sim;
      if (shift_timer <= 0.0) gear_act = gear_target;
    }

    // Brake disc thermal heating / cooling
    const double p_tot = 0.5 * (p_brk[0] + p_brk[1] + p_brk[2] + p_brk[3]);
    if (p_tot > 15e5 && vx > 15.0) {
      brake_temp_eff = std::min(1.82, brake_temp_eff + dt_sim * 0.95 * (p_tot / 1e7) * (vx / 60.0));
    } else {
      brake_temp_eff += (dt_sim / 6.0) * (1.0 - brake_temp_eff);
    }

    // Normal loads on front/rear & left/right
    const double Fzf = std::max(Fz0f + 0.5 * veh.rho * veh.ClfA * vx * vx - veh.m * ax * veh.h / veh.L, 300.0);
    const double Fzr = std::max(Fz0r + 0.5 * veh.rho * veh.ClrA * vx * vx + veh.m * ax * veh.h / veh.L, 300.0);
    const double dFz_lat_f = 0.52 * veh.m * ay * veh.h / veh.track_f;
    const double dFz_lat_r = 0.48 * veh.m * ay * veh.h / veh.track_r;
    const std::array<double, 4> Fz_w{
        std::max(0.5 * Fzf - dFz_lat_f, 150.0), std::max(0.5 * Fzf + dFz_lat_f, 150.0),
        std::max(0.5 * Fzr - dFz_lat_r, 150.0), std::max(0.5 * Fzr + dFz_lat_r, 150.0)};

    // Wheel longitudinal dynamics & combined-slip tyre forces
    const std::array<double, 4> vw{
        std::max(vx - 0.5 * veh.track_f * r, 2.0), std::max(vx + 0.5 * veh.track_f * r, 2.0),
        std::max(vx - 0.5 * veh.track_r * r, 2.0), std::max(vx + 0.5 * veh.track_r * r, 2.0)};
    const std::array<double, 4> rw{0.3103, 0.3103, 0.3109, 0.3109};

    // Drive torque split (during shift_timer > 0, torque cut by 70%!)
    const double T_e = real_gb ? eng_torq(pedal_act, std::min(rpm, 8000.0)) * (rpm >= 7995.0 ? 0.8 : 1.0)
                               : ((shift_timer > 0.02) ? -15.0 : eng_torq(pedal_act, rpm));
    const double T_axle_r = T_e * veh.G[gear_act - 1];

    double Fx_sum_f = 0.0, Fx_sum_r = 0.0, Mz_fx = 0.0;
    std::array<double, 4> Fx_w{};
    for (int i = 0; i < 4; ++i) {
      const double kap_lon = std::clamp((omega[i] * rw[i] - vw[i]) / std::max(vw[i], 3.0), -0.99, 0.99);
      const double mu_pk = (i < 2) ? (1.78 * (1.0 - 0.10 * (2 * Fz_w[i] - Fz0f) / Fz0f))
                                   : (mismatch_rear * 1.66 * (1.0 - 0.11 * (2 * Fz_w[i] - Fz0r) / Fz0r));
      // Pacejka longitudinal curve peaking at slip ~0.10, dropping above 0.12
      Fx_w[i] = Fz_w[i] * mu_pk * std::sin(1.65 * std::atan(14.0 * kap_lon));
      const double K_b = ((i < 2) ? 1.51e-4 : 1.38e-4) * brake_temp_eff;
      const double T_brk = (omega[i] > 0.1) ? p_brk[i] * K_b : 0.0;
      const double T_drv = (i >= 2) ? 0.5 * T_axle_r : 0.0;
      const double Iw = 1.25;
      omega[i] = std::max(0.0, omega[i] + (T_drv - T_brk - Fx_w[i] * rw[i]) / Iw * dt_sim);
    }
    Fx_sum_f = Fx_w[0] + Fx_w[1];
    Fx_sum_r = Fx_w[2] + Fx_w[3];
    Mz_fx = 0.5 * veh.track_f * (Fx_w[1] - Fx_w[0]) + 0.5 * veh.track_r * (Fx_w[3] - Fx_w[2]);

    // Lateral Pacejka with combined-slip friction circle coupling!
    const double af = delta_act - std::atan2(vy + veh.a * r, std::max(vx, 3.0));
    const double ar = -std::atan2(vy - veh.b * r, std::max(vx, 3.0));
    const double Df_pure = Fzf * std::max(veh.df0 + veh.df1 * (Fzf - Fz0f) / Fz0f, 0.65);
    const double Dr_pure = mismatch_rear * Fzr * std::max(veh.dr0 + veh.dr1 * (Fzr - Fz0r) / Fz0r, 0.65);
    const double comb_f = std::sqrt(std::max(1.0 - std::pow(std::min(std::abs(Fx_sum_f) / std::max(Df_pure, 1.0), 0.97), 2), 0.06));
    const double comb_r = std::sqrt(std::max(1.0 - std::pow(std::min(std::abs(Fx_sum_r) / std::max(Dr_pure, 1.0), 0.97), 2), 0.06));

    const double Fyf_ss = comb_f * Df_pure * std::sin(veh.Cf * std::atan(veh.Bf * af));
    const double Fyr_ss = comb_r * Dr_pure * std::sin(veh.Cr * std::atan(veh.Br * ar));
    // first-order tyre relaxation (relaxation length sigma): dF/dt = vx/sigma * (F_ss - F)
    if (sigma_f > 1e-3) Fyf_st += std::min(dt_sim * std::max(vx, 3.0) / sigma_f, 1.0) * (Fyf_ss - Fyf_st); else Fyf_st = Fyf_ss;
    if (sigma_r > 1e-3) Fyr_st += std::min(dt_sim * std::max(vx, 3.0) / sigma_r, 1.0) * (Fyr_ss - Fyr_st); else Fyr_st = Fyr_ss;
    const double Fyf = Fyf_st, Fyr = Fyr_st;

    const double F_drag = veh.c2 * vx * vx;
    ax = (Fx_sum_f * std::cos(delta_act) - Fyf * std::sin(delta_act) + Fx_sum_r - F_drag) / veh.m;
    ay = (Fyf * std::cos(delta_act) + Fx_sum_f * std::sin(delta_act) + Fyr) / veh.m;
    const double vx_dot = ax + vy * r;
    const double vy_dot = ay - vx * r;
    const double r_dot = (veh.a * (Fyf * std::cos(delta_act) + Fx_sum_f * std::sin(delta_act)) - veh.b * Fyr + Mz_fx) / plant_Iz;

    vx = std::max(vx + vx_dot * dt_sim, 1.0);
    vy += vy_dot * dt_sim;
    r += r_dot * dt_sim;
    const double dx_w = (vx * std::cos(psi) - vy * std::sin(psi)) * dt_sim;
    const double dy_w = (vx * std::sin(psi) + vy * std::cos(psi)) * dt_sim;
    x += dx_w; y += dy_w;
    psi += r * dt_sim;
    while (psi > 3.141592653589793) psi -= 6.283185307179586;
    while (psi < -3.141592653589793) psi += 6.283185307179586;
    dist += std::hypot(dx_w, dy_w);

    const double beta = std::atan2(vy, vx);
    if (lap >= 1) {
      max_beta = std::max(max_beta, std::abs(beta));
      max_ar = std::max(max_ar, std::abs(ar));
    }
    if (vx > 8.0 && std::abs(beta) > 0.35) {
      ++spins;
      spin_dist = dist;
      std::printf("  [SPIN!] t=%.2fs dist=%.0fm vx=%.1f beta=%.1f deg ar=%.1f deg\n",
                  t_sim, dist, vx, beta * 57.2958, ar * 57.2958);
      break;
    }

    // Check 4-wheel track limits every 5 steps (100 Hz)
    if (step % 5 == 0) {
      auto min_dist_poly = [&](double px, double py, const std::vector<double>& bx,
                               const std::vector<double>& by, std::size_t& hint) {
        const long nb = static_cast<long>(bx.size());
        long best = static_cast<long>(hint); double bd = 1e18;
        for (long k = -120; k <= 120; ++k) {
          std::size_t j = static_cast<std::size_t>(((static_cast<long>(hint) + k) % nb + nb) % nb);
          double d = (bx[j] - px) * (bx[j] - px) + (by[j] - py) * (by[j] - py);
          if (d < bd) { bd = d; best = static_cast<long>(j); }
        }
        if (bd > 400.0) {
          for (long j = 0; j < nb; ++j) {
            double d = (bx[j] - px) * (bx[j] - px) + (by[j] - py) * (by[j] - py);
            if (d < bd) { bd = d; best = j; }
          }
        }
        hint = static_cast<std::size_t>(best);
        return std::sqrt(bd);
      };
      const double din = min_dist_poly(x, y, ix, iy, bin_hint);
      const double dout = min_dist_poly(x, y, ox, oy, bout_hint);
      last_tl_any = (din < 0.803 || dout < 0.803);
      if (last_tl_any) ++off_tracks_any;
      if (din + dout > 16.0) ++off_tracks_4;  // completely outside corridor
    }

    // Lap counter by distance
    const int new_lap = static_cast<int>(dist / ctl.track_length());
    if (new_lap > lap) {
      const double lt = t_sim - lap_start_t;
      auto pct90 = [](std::vector<double>& v) {
        if (v.empty()) return 0.0;
        std::sort(v.begin(), v.end());
        return v[static_cast<std::size_t>(0.90 * (v.size() - 1))];
      };
      const double sbf90 = pct90(lap_sbf) * 100.0;
      const double sbr90 = pct90(lap_sbr) * 100.0;
      const double sd90 = pct90(lap_sd) * 100.0;
      const double b_avg = lap_bias_cnt > 0 ? (lap_bias_sum / lap_bias_cnt) : 0.0;
      const auto& dg = ctl.diag();
      std::printf("  Lap %d: %6.2f s (%dm%05.2fs) | ilc=%.4f(L%d) | ey=%.2fm ar=%.1fd af=%.1fd | sbf90=%.1f%% sbr90=%.1f%% sd90=%.1f%% bias_ad=%+.3f\n",
                  new_lap, lt, int(lt / 60), std::fmod(lt, 60.0),
                  dg.ilc_mean_scale, dg.ilc_lap,
                  lap_max_ey, lap_max_ar * 57.2958, lap_max_af * 57.2958,
                  sbf90, sbr90, sd90, b_avg);
      lap_times.push_back(lt);
      lap = new_lap;
      lap_start_t = t_sim;
      lap_max_ey = 0.0; lap_max_ar = 0.0; lap_max_af = 0.0;
      lap_sbf.clear(); lap_sbr.clear(); lap_sd.clear();
      lap_bias_sum = 0.0; lap_bias_cnt = 0;
      if (lap >= n_laps) break;
    }
  }

  std::printf("SUMMARY: spins=%d | wheel_touch_border=%d | max|ey|=%.2fm | max|beta|=%.2f deg | max|ar|=%.2f deg | dsteer_rms=%.4f rad | step avg/max=%.3f/%.3f ms | mpc avg=%.3f ms (admm %.1f)\n",
              spins, off_tracks_any, max_ey, max_beta * 57.2958, max_ar * 57.2958,
              std::sqrt(sum_dsteer2 / std::max(mpc_calls, 1)),
              sum_step_ms / std::max(mpc_calls, 1), max_step_ms,
              sum_mpc_ms / std::max(mpc_calls, 1), double(sum_admm) / std::max(mpc_calls, 1));
  if (ftr) std::fclose(ftr);
  std::printf("RESULT {\"laps\": [");
  for (std::size_t i = 0; i < lap_times.size(); ++i) std::printf("%s%.3f", i ? ", " : "", lap_times[i]);
  std::printf("], \"spins\": %d, \"spin_dist\": %.1f, \"dist\": %.1f, \"track_len\": %.1f, \"touch\": %d, \"max_ey\": %.3f, \"max_ar_deg\": %.3f, \"max_af_deg\": %.3f, \"rms4hz_mrad\": %.3f}\n",
              spins, spin_dist, dist, ctl.track_length(), off_tracks_any, max_ey, max_ar * 57.2958, max_af_all * 57.2958,
              1e3 * std::sqrt(bp_sum2 / std::max(bp_n, 1L)));
  return spins > 0 ? 2 : 0;
}
