#pragma once

// ######################### Standard Libraries ###########################
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace control {

// Output of the lateral controller.
struct LateralCmd {
  double steer_angle = 0.0; // [rad] Front wheel steering angle command
};

// Output of the longitudinal controller. Throttle and brakes are never both non zero.
struct LongitudinalCmd {
  double throttle          = 0.0; // [0-1] Accelerator pedal command
  double brake_pressure_fl = 0.0; // [Pa]  Front left brake pressure command
  double brake_pressure_fr = 0.0; // [Pa]  Front right brake pressure command
  double brake_pressure_rl = 0.0; // [Pa]  Rear left brake pressure command
  double brake_pressure_rr = 0.0; // [Pa]  Rear right brake pressure command
  std::int64_t gear        = 0;   // [#]   Gear command
};

// Vehicle data that never changes at run time, loaded once from constants.param.yaml.
struct VehicleConstants {
  double brake_bias_front   = 0.0; // [-]  Share of the braking demand sent to the front axle
  double max_brake_pressure = 0.0; // [Pa] Maximum pressure command
  int64_t min_gear     = 0;   // [#]  Lowest selectable gear
  int64_t max_gear     = 0;   // [#]  Highest selectable gear
};

// Reads one line of the csv and returns its comma separated values.
///        Each call consumes the next line, so the caller decides which field each row holds.
///        v4.4: empty cells (trailing comma), surrounding blanks and CR (CRLF files) are skipped; a non-numeric
///        or non-finite cell throws std::runtime_error with the column index and the offending text (was an
///        uncaught std::invalid_argument from std::stod). Returns an empty vector at end of file.
inline std::vector<double> ReadRow(std::ifstream &t_infile) {
  std::vector<double> values;
  std::string line;
  if (!std::getline(t_infile, line)) {
    return values;
  }

  std::istringstream iss(line);
  std::string cell;
  std::size_t col = 0;
  while (std::getline(iss, cell, ',')) {
    const auto first = cell.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
      ++col;
      continue;
    }
    const auto last = cell.find_last_not_of(" \t\r\n");
    const std::string tok = cell.substr(first, last - first + 1);
    char *end = nullptr;
    const double v = std::strtod(tok.c_str(), &end);
    if (end == tok.c_str() || *end != '\0' || !std::isfinite(v)) {
      throw std::runtime_error("invalid CSV value '" + tok + "' at column " + std::to_string(col));
    }
    values.push_back(v);
    ++col;
  }

  return values;
}

// Replaces a leading "$HOME" in the path with the HOME environment variable.
///        ROS 2 parameter files do not expand environment variables on their own.
inline std::string ExpandHome(const std::string &t_path) {
  const std::string prefix = "$HOME";
  const char *home         = std::getenv("HOME");
  if (home == nullptr || t_path.rfind(prefix, 0) != 0) {
    return t_path;
  }

  return std::string(home) + t_path.substr(prefix.size());
}

/// v4.4.2: ILC start-up file. Lines starting with '#' are comments; "# track_length=<m>" and
/// "# racing_line=<file name>" (v4.4.3) are parsed when present.
/// The remaining numbers (comma / whitespace / newline separated) are the per-bin ILC multipliers.
/// Returns false if the file cannot be opened, contains any non-numeric/non-finite token, or holds no value.
inline bool LoadIlcInitFile(const std::string &path, std::vector<double> &scale, double &track_length,
                            std::string *racing_line = nullptr) {
  scale.clear();
  track_length = std::numeric_limits<double>::quiet_NaN();
  if (racing_line) racing_line->clear();
  std::ifstream f(path);
  if (!f.is_open()) return false;
  std::string line;
  while (std::getline(f, line)) {
    const auto first = line.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) continue;
    if (line[first] == '#') {
      const auto kr = line.find("racing_line=", first);
      if (racing_line && racing_line->empty() && kr != std::string::npos) {
        std::string val = line.substr(kr + 12);
        const auto v0 = val.find_first_not_of(" \t");
        if (v0 != std::string::npos) {
          val = val.substr(v0);
          const auto v1 = val.find_first_of(" \t\r\n#");
          if (v1 != std::string::npos) val.resize(v1);
          const auto slash = val.find_last_of("/\\");
          *racing_line = (slash != std::string::npos) ? val.substr(slash + 1) : val;
        }
      }
      const auto k = line.find("track_length=", first);
      if (k != std::string::npos) {
        const std::string lstr = line.substr(k + 13);
        char *end = nullptr;
        const double tl = std::strtod(lstr.c_str(), &end);
        if (end != lstr.c_str() && std::isfinite(tl) && tl > 0.0) {
          track_length = tl;
        }
      }
      continue;
    }
    for (char &c : line) if (c == ',' || c == ';') c = ' ';
    std::istringstream is(line);
    std::string tok;
    while (is >> tok) {
      char *end = nullptr;
      const double v = std::strtod(tok.c_str(), &end);
      if (end == tok.c_str() || *end != '\0' || !std::isfinite(v)) {
        scale.clear();
        return false;
      }
      scale.push_back(v);
    }
  }
  return !scale.empty();
}

// Reference line to follow. The four vectors are parallel: index i describes the same point.
struct Track {
  std::vector<double> x;  // [m]   x coordinate (ENU frame)
  std::vector<double> y;  // [m]   y coordinate (ENU frame)
  std::vector<double> vx; // [m/s] Reference longitudinal speed

  /// @brief Index of the reference point closest to (t_x, t_y).
  ///        Brute force scan over the whole line: no assumption is made on where the vehicle was
  ///        at the previous cycle, at the cost of a full pass per call.
  std::size_t FindClosestPoint(double t_x, double t_y) const {
    std::size_t closest_idx = 0;
    double min_dist_sq      = std::numeric_limits<double>::max();

    // Squared distance: comparing it is equivalent to comparing the distance, and saves the sqrt.
    for (std::size_t i = 0; i < x.size(); i++) {
      const double dist_sq = (x.at(i) - t_x) * (x.at(i) - t_x) + (y.at(i) - t_y) * (y.at(i) - t_y);
      if (dist_sq < min_dist_sq) {
        min_dist_sq = dist_sq;
        closest_idx = i;
      }
    }

    return closest_idx;
  }
};

} // namespace control
