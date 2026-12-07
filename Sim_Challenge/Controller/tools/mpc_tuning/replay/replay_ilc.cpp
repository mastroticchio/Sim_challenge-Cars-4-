// Replay di un log del simulatore nel controllore vero (100 Hz, open loop sugli stati misurati).
// Ricostruisce lo stato ILC e il profilo v/a che il controllore aveva in ogni giro, e scrive il file
// di inizializzazione ILC (param ilc_init_file) per il giro scelto.
// Uso: TRAJ=<racing line> ./replay_ilc <log100.csv> <t_inizio_giro> <t_fine_giro> <out_prefix> [key=value ...]
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>
#include "control/racing_controller.hpp"
#include "control/datatypes.hpp"

int main(int argc, char** argv) {
  if (argc < 5) { std::fprintf(stderr, "uso: replay_ilc log100.csv t0 t1 out_prefix [k=v...]\n"); return 1; }
  const std::string logp = argv[1];
  const double t0 = std::stod(argv[2]), t1 = std::stod(argv[3]);
  const std::string outp = argv[4];
  control::RacingController ctl;
  auto& P = ctl.params;
  P.use_csv_speed = true;
  for (int ai = 5; ai < argc; ++ai) {
    std::string kv(argv[ai]); auto eq = kv.find('='); if (eq == std::string::npos) continue;
    const std::string k = kv.substr(0, eq); const double v = std::stod(kv.substr(eq + 1));
    const std::pair<const char*, double*> dmap[] = {
        {"mpc_w_du", &P.mpc_w_du}, {"mpc_w_course", &P.mpc_w_course}, {"mpc_w_ey", &P.mpc_w_ey},
        {"mpc_w_yaw", &P.mpc_w_yaw}, {"mpc_alpha_r_limit", &P.mpc_alpha_r_limit}, {"grip_scale", &P.grip_scale},
        {"brake_grip_scale", &P.brake_grip_scale}, {"v_max", &P.v_max}, {"ilc_step_up", &P.ilc_step_up},
        {"ilc_step_down", &P.ilc_step_down}, {"ilc_max_scale", &P.ilc_max_scale}, {"upshift_rpm", &P.upshift_rpm},
        {"shift_lookahead", &P.shift_lookahead}};
    bool found = false;
    for (const auto& e : dmap) if (k == e.first) { *e.second = v; found = true; }
    if (k == "use_csv_speed") { P.use_csv_speed = v > 0.5; found = true; }
    if (!found) std::fprintf(stderr, "override sconosciuto %s\n", k.c_str());
  }
  const char* te = std::getenv("TRAJ");
  std::ifstream ft(te ? te : "/home/mbb/sim_challenge/traj_db/traj_filo2.csv");
  auto rx = control::ReadRow(ft), ry = control::ReadRow(ft), rv = control::ReadRow(ft);
  std::ifstream fi("/home/mbb/sim_challenge/trajectory_db/track_lines/inner_track_line.csv");
  std::ifstream fo("/home/mbb/sim_challenge/trajectory_db/track_lines/outer_track_line.csv");
  (void)control::ReadRow(fi); auto ix = control::ReadRow(fi); auto iy = control::ReadRow(fi);
  (void)control::ReadRow(fo); auto ox = control::ReadRow(fo); auto oy = control::ReadRow(fo);
  ctl.LoadTrack(rx, ry, rv);
  ctl.LoadTrackBorders(ix, iy, ox, oy);
  if (const char* ie = std::getenv("ILC_INIT")) {  // same start-up check as the node (length within 0.5 m)
    std::vector<double> sc; double len = NAN;
    const bool rd = control::LoadIlcInitFile(ie, sc, len);
    const bool len_ok = !std::isfinite(len) || std::abs(len - ctl.track_length()) <= 0.5;
    const bool ok = rd && len_ok && ctl.SetIlcInit(sc);
    std::printf("ILC init %s: %s (file %.3f m, linea %.3f m)\n", ie, ok ? "caricato" : "RIFIUTATO", len, ctl.track_length());
  }

  std::ifstream fl(logp);
  std::string line;
  int last_ilc_lap = 0;
  // ILC state samples: (t, ilc_lap, scale)
  std::vector<double> best_scale; double best_frac = -1;
  std::map<int, std::vector<double>> scale_by_lap; std::map<int, double> time_in_lap;  // time inside [t0,t1]
  std::map<int, std::vector<double>> vprof_by_lap, aprof_by_lap;
  scale_by_lap[0] = ctl.ilc_scale();
  double prev_t = -1, se_st = 0, se_pd = 0, n_cmp = 0, n_gear_ok = 0, n_gear = 0;
  std::FILE* fc = std::fopen((outp + "_cmd.csv").c_str(), "w");
  std::fprintf(fc, "t,ilc_lap,v_ref,a_cmd,steer_rep,steer_log,pedal_rep,pedal_log,gear_rep,gear_log,s\n");
  std::uint32_t pv_seen = ctl.profile_version();
  while (std::getline(fl, line)) {
    std::vector<double> c; std::stringstream ss(line); std::string tok;
    while (std::getline(ss, tok, ',')) c.push_back(tok == "nan" ? NAN : std::stod(tok));
    if (c.size() < 30) continue;
    control::VehicleState st;
    st.t_sim = c[0]; st.x = c[1]; st.y = c[2]; st.heading = c[3]; st.vx = c[4]; st.vy = c[5]; st.yaw_rate = c[6];
    st.ax = c[7]; st.ay = c[8]; st.steer_angle = c[9]; st.has_steer_angle = true; st.engine_rpm = c[10];
    st.gear = (std::isfinite(c[11]) && c[11] > 0.5 && c[11] < 6.5) ? int(std::lround(c[11])) : 0;
    st.wheel_fl = c[12]; st.wheel_fr = c[13]; st.wheel_rl = c[14]; st.wheel_rr = c[15];
    st.brake_p_fl = c[16]; st.brake_p_fr = c[17]; st.brake_p_rl = c[18]; st.brake_p_rr = c[19];
    st.track_limit_any = (c[20] + c[21] + c[22] + c[23]) > 0.5;
    const control::Command cmd = ctl.Step(st, 0.01);
    const auto& d = ctl.diag();
    if (ctl.profile_version() != pv_seen) {  // a rebuilt profile became active: store it for the current ILC lap
      pv_seen = ctl.profile_version();
      vprof_by_lap[d.ilc_lap] = ctl.profile(); aprof_by_lap[d.ilc_lap] = ctl.accel_profile();
    }
    if (d.ilc_lap != last_ilc_lap) {
      last_ilc_lap = d.ilc_lap;
      scale_by_lap[d.ilc_lap] = ctl.ilc_scale();
      std::printf("  ILC update -> lap %d at t=%.2f s_ctrl=%.1f m  mean scale %.4f\n", d.ilc_lap, st.t_sim, d.s,
                  d.ilc_mean_scale);
    }
    if (prev_t > 0 && st.t_sim >= t0 && st.t_sim < t1) time_in_lap[d.ilc_lap] += st.t_sim - prev_t;
    prev_t = st.t_sim;
    if (st.vx > 10 && std::isfinite(c[26]) && std::isfinite(c[27])) {
      se_st += std::pow(cmd.steer - c[26], 2); se_pd += std::pow(cmd.pedal - c[27], 2); n_cmp++;
      if (std::isfinite(c[28])) { n_gear++; n_gear_ok += (cmd.gear == int(c[28])); }
    }
    std::fprintf(fc, "%.3f,%d,%.3f,%.3f,%.5f,%.5f,%.4f,%.4f,%d,%.0f,%.1f\n", st.t_sim, d.ilc_lap, d.v_ref, d.a_cmd,
                 cmd.steer, c[26], cmd.pedal, c[27], cmd.gear, c[28], d.s);
  }
  std::fclose(fc);
  std::printf("Fedelta' replay (vx>10): RMS err sterzo %.2f mrad | RMS err pedale %.3f | marcia uguale %.1f%%\n",
              1e3 * std::sqrt(se_st / n_cmp), std::sqrt(se_pd / n_cmp), 100.0 * n_gear_ok / std::max(n_gear, 1.0));
  int best_lap = -1; double best_t = -1;
  for (auto& kv : time_in_lap) {
    std::printf("  nel giro [%.2f, %.2f]: stato ILC #%d attivo per %.2f s\n", t0, t1, kv.first, kv.second);
    if (kv.second > best_t) { best_t = kv.second; best_lap = kv.first; }
  }
  const auto& sc = scale_by_lap[best_lap];
  double mean = 0, mn = 9, mx = 0; for (double v : sc) { mean += v; mn = std::min(mn, v); mx = std::max(mx, v); }
  mean /= sc.size();
  std::FILE* fo2 = std::fopen((outp + "_ilc.csv").c_str(), "w");
  std::fprintf(fo2, "# ILC init (v4.4.2) - stato ILC #%d attivo nel giro migliore [%.2f, %.2f] di %s\n", best_lap, t0, t1,
               logp.c_str());
  {
    std::string tn = te ? te : "traj_filo2.csv"; const auto sl = tn.find_last_of('/');
    if (sl != std::string::npos) tn = tn.substr(sl + 1);
    std::fprintf(fo2, "# racing_line=%s\n", tn.c_str());
  }
  std::fprintf(fo2, "# track_length=%.3f\n# bins=%zu mean=%.4f min=%.4f max=%.4f grip_scale=%.4f\n", ctl.track_length(),
               sc.size(), mean, mn, mx, P.grip_scale);
  for (std::size_t b = 0; b < sc.size(); ++b) std::fprintf(fo2, "%.6f%s", sc[b], (b + 1 < sc.size()) ? "," : "\n");
  std::fclose(fo2);
  std::printf("Scritto %s_ilc.csv: stato ILC #%d, %zu bin, media %.4f [%.4f, %.4f]\n", outp.c_str(), best_lap, sc.size(),
              mean, mn, mx);
  // speed / accel profile active in that lap (for inspection)
  if (vprof_by_lap.count(best_lap)) {
    std::FILE* fp = std::fopen((outp + "_profile.csv").c_str(), "w");
    const auto& vp = vprof_by_lap[best_lap]; const auto& ap = aprof_by_lap[best_lap];
    const double ds = ctl.track_length() / vp.size();
    double tl = 0; for (double v : vp) tl += ds / std::max(v, 1.0);
    std::fprintf(fp, "s,v,a\n");
    for (std::size_t i = 0; i < vp.size(); ++i) std::fprintf(fp, "%.2f,%.3f,%.3f\n", i * ds, vp[i], ap[i]);
    std::fclose(fp);
    std::printf("Profilo v/a del giro: %s_profile.csv (tempo teorico %.2f s)\n", outp.c_str(), tl);
  }
  return 0;
}
