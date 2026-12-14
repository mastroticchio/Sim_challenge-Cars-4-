# Critical Issues Report — `base_software_control` (v4.4.3 Audit)

Audit multi-agente della logica di controllo su `C:\Users\elven\Sim_challenge-Cars-4-\Sim_Challenge\base_software_control\` suddiviso in 4 domini indipendenti:
1. **Lateral MPC & Solver** (`lateral_mpc.hpp`, `lateral_mpc.cpp`)
2. **Speed Profiler & ILC** (`datatypes.hpp`, `racing_controller.hpp`, `racing_controller.cpp`)
3. **Longitudinal, Braking, Actuators & Safety** (`racing_controller.hpp`, `racing_controller.cpp`)
4. **ROS 2 Node, Parameters & Build Config** (`control_node.hpp`, `control_node.cpp`, `control_executor.cpp`, `parameters.param.yaml`, `constants.param.yaml`, `CMakeLists.txt`, `package.xml`, `launch/base_software_control.launch.py`)

---


## 4. ROS 2 Node, Config & Build — Criticalities Found

### ROS-1 — C++ Struct Defaults in `ControllerParams`, `MpcConfig`, and `VehicleModel` Diverge from Validated YAML Defaults
- **Severity:** `HIGH`
- **File / Symbol / Lines:**
  - `include/control/racing_controller.hpp` (`ControllerParams`, lines `30–31`, `43–47`, `106`; `VehicleModel`, lines `117`, `127`)
  - `include/control/lateral_mpc.hpp` (`MpcConfig`, lines `22`, `28–30`, `33`, `37`)
  - `src/control_node.cpp` (`ControlNode::ControlNode`, lines `86–160`, `260`)
  - `param/parameters.param.yaml` (lines `7–8`, `20–24`) and `param/constants.param.yaml` (lines `9`, `25`)
- **Root Cause:**
  `ControlNode` declares its ROS 2 parameters using a default-constructed `const ControllerParams d{};` (`control_node.cpp:86`) as fallback defaults, and standalone C++ callers (testbed/replay) instantiate `ControllerParams` / `MpcConfig` / `VehicleModel` directly. Those C++ defaults still hold stale pre-v4.4.1 values and disagree both with the validated YAML configs and between `ControllerParams` and `MpcConfig`:
  - `grip_scale`: `0.90` (`ControllerParams:30`) vs `0.795` (`parameters.param.yaml:7`)
  - `brake_grip_scale`: `0.95` (`ControllerParams:31`) vs `0.928` (`parameters.param.yaml:8`)
  - `mpc_w_ey`: `20.0` (`ControllerParams:43`) vs `18.0` (`MpcConfig:28`) vs `5.18` (`parameters.param.yaml:20`)
  - `mpc_w_course`: `32.0` (`ControllerParams:44`) vs `28.0` (`MpcConfig:29`) vs `14.58` (`parameters.param.yaml:21`)
  - `mpc_w_yaw`: `3.0` (`ControllerParams:45`) vs `2.5` (`MpcConfig:30`) vs `20.0` (`parameters.param.yaml:22`)
  - `mpc_w_du`: `45.0` (`ControllerParams:46`, `MpcConfig:33`) vs `61.0` (`parameters.param.yaml:23`)
  - `mpc_alpha_r_limit`: `0.088` (`ControllerParams:47`, `MpcConfig:37`) vs `0.0945` (`parameters.param.yaml:24`)
  - `use_csv_speed`: `false` (`ControllerParams:106`) vs `true` (`constants.param.yaml:9`)
  - `Iz`: `1326.3` (`VehicleModel:127`, `MpcConfig:22`) vs `1326.0` (`constants.param.yaml:25`), and `VehicleModel::c2 = 0.7313` (`VehicleModel:117`) vs `0.5 * 1.225 * 1.194 = 0.731325` (`control_node.cpp:259`).
- **Reachable Failure Scenario:**
  If `control_exe` is launched with `constants.param.yaml` alone or an incomplete/omitted `parameters.param.yaml` (or via `ros2 run` without matching node/namespace remapping plus manual `-p racing_line_file:=...`), `ControlNode` silently starts with `ControllerParams{}` (`grip_scale = 0.90`, `mpc_w_ey = 20.0`, `mpc_w_course = 32.0`, `mpc_w_yaw = 3.0`, `mpc_w_du = 45.0`, `use_csv_speed = false`). Those legacy weights exhibited 14.6 mrad 4 Hz lateral oscillation and spins under `Iz_basso` (`PATCH_LOG.md`), and pairing fallback `grip_scale = 0.90` with `ilc_init_traj_filo5.csv` (which was learned at `0.795` up to `1.12x` cap) commands corner speeds corresponding to `0.90 * 1.12^2 = 1.129` (113% of Pacejka peak lateral grip).
- **Minimal Fix Proposal:**
  Align all `ControllerParams`, `MpcConfig`, and `VehicleModel` defaults in `racing_controller.hpp` and `lateral_mpc.hpp` with the validated `parameters.param.yaml` and `constants.param.yaml` values, and optionally fail fast at startup if a required tuning parameter file/key is missing.

---

### ROS-2 — `LoadIlcInitFile` Silently Bypasses Missing Filename/Length Headers and Silently Truncates on Corrupt Tokens
- **Severity:** `MEDIUM`
- **File / Function / Lines:**
  - `include/control/datatypes.hpp`: `LoadIlcInitFile`, lines `93–122`
  - `src/control_node.cpp`: `ControlNode::ControlNode`, lines `282–295`
- **Root Cause:**
  1. Both compatibility checks in `control_node.cpp` only execute if optional comment metadata is present and finite: `!ilc_line.empty() && ilc_line != line_name` (line `285`) and `std::isfinite(ilc_len) && std::abs(ilc_len - controller_.track_length()) > 0.5` (line `289`). If `# racing_line=` is omitted (e.g., older v4.4.2 ILC files or manually edited files) or `# track_length=` is missing/unparseable/non-finite (note `std::stod("inf")` succeeds in `datatypes.hpp:111`), those checks are silently bypassed and only bin count (`ilc0.size() == ilc_scale_.size()`) is checked.
  2. Header parsing (`datatypes.hpp:103–108`) requires `#` at index `0`, does not trim leading whitespace after `racing_line=` or strip inline comments/directory prefixes (unlike `line_name` at `control_node.cpp:282`), and lets any subsequent `#` line containing `"racing_line="` overwrite `*racing_line`.
  3. Data parsing (`datatypes.hpp:118`, `while (is >> v) scale.push_back(v);`) stops silently on the first unparseable token or text `"NaN"`/`"Inf"` (since `std::istringstream::operator>>(double&)` sets `failbit` on `"NaN"`/`"Inf"` rather than producing a non-finite `double`, making line `120` `if (!std::isfinite(v)) return false;` dead for text tokens). Any corrupt token or `NaN` appearing after `n_ilc` valid numbers is silently ignored.
- **Reachable Failure Scenario:**
  Pointing `ilc_init_file` to an older or headerless ILC profile generated on a different racing line of similar length (e.g., `traj_filo2` 5212.6 m vs `traj_filo5` 5212.8 m, both 261 bins at 20 m spacing) silently passes every guard and applies mismatched per-sector multipliers (up to `1.12x`) into corners with different geometry. Likewise, a file with trailing garbage or `NaN` after 261 numbers passes validation and loads silently.
- **Minimal Fix Proposal:**
  Require both a non-empty `# racing_line=` header and a finite `# track_length=` header whenever `ilc_init_file` is configured (rejecting with a warning if absent or non-finite), trim both ends / extract basename / strip inline comments when parsing `racing_line=`, and tokenize each value explicitly (via `std::strtod` + `std::isfinite`, matching `ReadRow`) so any non-numeric or non-finite token causes `LoadIlcInitFile` to return `false`.

---

### ROS-3 — Speed-Profile Rebuild Completion Log Fires Prematurely on Stale ILC Profile Versions
- **Severity:** `LOW`
- **File / Function / Lines:**
  - `src/control_node.cpp`: `ControlNode::ControlNode` (line `333`), `ControlNode::ApplyParameterChanges` (lines `494–500`), `ControlNode::TimerLoop` (lines `530–537`)
  - Cross-reference: `src/racing_controller.cpp`, `RacingController::Step` (line `811`, `++profile_version_;`)
- **Root Cause:**
  `logged_profile_version_` is initialized at startup (`control_node.cpp:333`) and updated only inside `if (profile_rebuild_requested_ && controller_.profile_version() != logged_profile_version_)` (`control_node.cpp:533–535`). However, `controller_.profile_version()` also increments on every automatic lap-completion ILC rebuild (`UpdateIlcOnLapComplete()` -> `Step()` line `811`), leaving `controller_.profile_version() > logged_profile_version_` permanently once Lap 1 finishes.
- **Reachable Failure Scenario:**
  After at least one lap has been completed (`ilc_enable: true`), tuning any profile parameter live (e.g., `grip_scale` or `v_max`) sets `profile_rebuild_requested_ = true` inside `ApplyParameterChanges()` at line `531`. On the **very same tick** at line `533`—before the worker thread completes and before `Step()` swaps buffers—`controller_.profile_version() != logged_profile_version_` is already `true` from the earlier lap's ILC rebuild. `TimerLoop()` immediately logs `"Speed profile rebuilt: est lap ..."` with the **old** profile's lap time and clears `profile_rebuild_requested_`, then remains silent when the real parameter-change rebuild finishes ~14 ms later.
- **Minimal Fix Proposal:**
  Capture the pre-request version (or unconditionally advance `logged_profile_version_` when `profile_rebuild_requested_` is false), and move the completion check after `controller_.Step()` (or track the target version when queuing behind an in-flight rebuild).

---

### ROS-4 — `/sim_out` Staleness & Duplicate-Sample Guards Bypassed When `stamp == 0.0`, and `params_dirty_` Skipped Before First Message
- **Severity:** `MEDIUM`
- **File / Function / Lines:**
  - `src/control_node.cpp`: `ControlNode::SimOutCbk` (lines `364–369`), `ControlNode::TimerLoop` (lines `526–532`, `541–570`)
- **Root Cause:**
  1. Both the frozen-timestamp failsafe (`(stamp > 0.0 && stamp_age > sim_out_timeout_s_)` at line `548`) and the duplicate-sample guard (`if (stamp > 0.0 && stamp == last_stamp_processed_ && have_last_cmd_)` at line `566`) are gated on `stamp > 0.0`, without a fallback check on message arrival (`rx_time` or an atomic callback sequence counter).
  2. In `TimerLoop()`, `if (!msg) return;` (lines `526–528`) runs **before** `if (params_dirty_.exchange(false, ...)) ApplyParameterChanges();` (lines `530–532`).
- **Reachable Failure Scenario:**
  1. If `/sim_out` arrives with an unpopulated/zero timestamp (`stamp == 0.0`), a frozen publisher that continues republishing `stamp == 0.0` bypasses the stamp-age failsafe completely; furthermore, whenever `TimerLoop()` runs faster than `/sim_out` (up to `sim_out_timeout_s_`), `ControlNode` re-executes `controller_.Step()` on the exact same sample rather than re-publishing `last_out_`, corrupting `LateralMpc` delay-history spacing and advancing longitudinal/gearshift/ABS/TC timers on stale feedback.
  2. Live parameter edits made before the first `/sim_out` arrives are not copied into `controller_.params` and do not start the ~14 ms async speed-profile rebuild until the first live `/sim_out` tick, causing initial control ticks to run on the stale speed profile.
- **Minimal Fix Proposal:**
  Track a monotonic sequence counter (incremented in `SimOutCbk`) or `last_rx_time_processed_` so un-updated messages are detected even when `stamp == 0.0`, and move the `params_dirty_` check above `if (!msg) return;` in `TimerLoop()`.

---

### ROS-5 — `ValidateParameters` & Startup Validation Miss Cross-Parameter and Physical Invariants
- **Severity:** `MEDIUM`
- **File / Function / Lines:**
  - `src/control_node.cpp`: `kParamRanges` (lines `47–68`), `ControlNode::ControlNode` (lines `240–269`), `ControlNode::ValidateParameters` (lines `371–408`)
  - Cross-referenced invariants: `src/racing_controller.cpp` (lines `176`, `637`, `653`, `670–673`), `src/lateral_mpc.cpp` (lines `56`, `82–83`, `211`, `221`, `325`)
- **Root Cause:**
  `ValidateParameters()` checks each `PARAMETER_DOUBLE` in isolation against `kParamRanges`, and startup checks only test positivity/finiteness of a subset of `vehicle.*` keys:
  1. `sim_out_timeout_s` (`[0.01, 2.0]`) is validated independently of `control_rate_hz` (`[10.0, 1000.0]`). Values with `sim_out_timeout_s <= 1.0 / control_rate_hz` (e.g., `sim_out_timeout_s = 0.01 s` at default `100 Hz`, or default `0.10 s` at `10 Hz`) pass validation; similarly, `control_rate_hz > 500 Hz` (`dt < 0.002 s`) violates `LateralMpc`'s `0.002 s` `dt_hist_` floor (`lateral_mpc.cpp:56, 211, 221`) and `0.004 s` `dt_eff` floor (`lateral_mpc.cpp:325`).
  2. `brake_front_max` and `brake_rear_max` allow `0.0` (`[0.0, 300.0]`). Setting them to `0.0` removes all emergency braking from `SafeCommand()` (`racing_controller.cpp:670–673`), while `AxBrakeTrailMax()` (`racing_controller.cpp:176`) still floors predicted deceleration at `0.5 m/s^2`.
  3. `upshift_rpm` allows up to `10000.0` despite the hardcoded `8000 rpm` rev limiter / engine map ceiling (`racing_controller.cpp:26, 653`), and `beta_cut <= beta_cut_full` is unchecked.
  4. Startup checks (`control_node.cpp:240–256`) allow negative `vehicle.h`, `vehicle.CdA`, `vehicle.ClfA`, `vehicle.ClrA` (`finite_only[]`) and only enforce `Cf > 0`, `Cr > 0` even though `ComputeNonlinearSteerFF` (`lateral_mpc.cpp:82–83`) computes `std::tan(std::asin(rf) / Cf)`, which flips sign if `Cf <= 2 * asin(0.95) / pi ≈ 0.80`.
- **Reachable Failure Scenario:**
  Setting `sim_out_timeout_s = 0.01` live (or `control_rate_hz = 10.0` at startup) triggers continuous spurious `/sim_out stale` failsafe braking on healthy 100 Hz telemetry due to normal timer/transport jitter; setting `brake_front_max = 0.0` disables failsafe front braking; setting `upshift_rpm > 8000` pins the car against the rev limiter without upshifting.
- **Minimal Fix Proposal:**
  Enforce `sim_out_timeout_s >= std::max(0.02, 1.5 / control_rate_hz_)` (and tighten `control_rate_hz` upper bound to `500.0 Hz` or adjust `LateralMpc` clamp), require `brake_front_max > 0` (e.g., `>= 10.0`), cap `upshift_rpm <= 8000.0`, enforce `beta_cut < beta_cut_full`, and require `vehicle.h >= 0`, `CdA >= 0`, `ClfA >= 0`, `ClrA >= 0`, `Cf >= 0.85`, `Cr >= 0.85` at startup.

---

### ROS-6 — Hardcoded Node Name Mismatch, Launch Infinite Respawn Loop on Fatal Config Error, and Build/Packaging Gaps
- **Severity:** `LOW`
- **File / Function / Lines:**
  - `src/control_node.cpp`: `ControlNode::ControlNode`, lines `84`, `171–180`
  - `src/control_executor.cpp`: `main`, lines `25–33`
  - `launch/base_software_control.launch.py`: `generate_launch_description`, lines `24–36`
  - `package.xml` (lines `12–15`), `CMakeLists.txt` (lines `43–45`), `include/control/control_node.hpp` (line `65`), `src/control_node.cpp` (line `17`)
- **Root Cause:**
  1. `ControlNode` constructs `rclcpp::Node("control_control", node_options)` (`control_node.cpp:84`), whereas `constants.param.yaml`, `parameters.param.yaml`, `CMakeLists.txt`, `package.xml`, and `base_software_control.launch.py` all target `/polimove/base_software_control`.
  2. `base_software_control.launch.py:34–35` specifies `respawn=True, respawn_delay=0.5`, while `control_executor.cpp:25–33` returns `exit_code = 1` on deterministic startup configuration/CSV errors, and `control_node.cpp:171–180` creates `/sim_in` and `/sim_out` DDS endpoints *before* running fatal file/parameter validation (`racing_line_file`, `vehicle.*`, `ValidateParameters`).
  3. `package.xml` omits `<exec_depend>` entries for `launch`, `launch_ros`, and `ament_index_python` (imported by `base_software_control.launch.py`) as well as `<depend>rcl_interfaces</depend>` (used for `SetParametersResult`), `CMakeLists.txt:43–45` retains a dead `CAR_NAME` env check, and `control_node.hpp` (`std::uint32_t`) / `control_node.cpp` (`std::ifstream`) omit direct `#include <cstdint>` / `#include <fstream>`.
- **Reachable Failure Scenario:**
  Running `ros2 run base_software_control control_exe --ros-args --params-file ...` without explicit `__node`/`__ns` remapping fails to match either YAML file and aborts on empty `racing_line_file`. Launching via `base_software_control.launch.py` with any permanent config/CSV error causes `launch_ros` to respawn `control_exe` every 0.5 s forever, advertising/tearing down DDS endpoints and flooding logs with `RCLCPP_FATAL` until manually killed.
- **Minimal Fix Proposal:**
  Change the default node name in `control_node.cpp:84` to `"base_software_control"`, defer `create_subscription`/`create_publisher` until after all fatal startup validations succeed, use a distinct exit code or conditional respawn/max-retries for deterministic startup config failures if supported by the launch setup, add missing `package.xml` dependencies and direct `<cstdint>`/`<fstream>` includes, and remove the dead `CAR_NAME` block in `CMakeLists.txt`.

## 3. Longitudinal & Safety Layers — Criticalities Found

### `LON-1` — Both-wheel lockup on an axle silently disables 4-wheel ABS (`omega <= 0` conflated with missing sensor)
- **Severity**: `HIGH`
- **File / Function / Lines**:
  - `include/control/racing_controller.hpp` — `struct VehicleState` (lines 145–146)
  - `src/racing_controller.cpp` — `RacingController::SanitizeInput()` (lines 699–711) and `RacingController::Step()` (lines 1113–1114, 1129, 1215–1239)
- **Root cause**:
  `VehicleState` has no sensor-validity flags for the wheel speeds (unlike `has_steer_angle`), so `SanitizeInput()` signals "both wheel sensors on an axle are non-finite" by setting `out.wheel_fl = out.wheel_fr = 0.0` (or `rl/rr = 0.0`). `Step()` then infers sensor availability at lines 1113–1114 via:
  ```cpp
  const bool have_front_wheels = (st.wheel_fl > 0.0 || st.wheel_fr > 0.0);
  const bool have_rear_wheels = (st.wheel_rl > 0.0 || st.wheel_rr > 0.0);
  ```
  and gates the ABS loop on `sensor_ok = (w_i < 2) ? have_front_wheels : have_rear_wheels` (line 1216) as well as `bias_adapt_` on `have_front_wheels && have_rear_wheels` (line 1129). However, `omega <= 0.0` is also the physical angular speed of a fully locked wheel (100% braking slip).
- **Reachable failure scenario**:
  During heavy straight-line braking at `vx > 5.0 m/s`, if both front wheels lock simultaneously (`wheel_fl <= 0.0 && wheel_fr <= 0.0`) or both rear wheels lock simultaneously (`wheel_rl <= 0.0 && wheel_rr <= 0.0`)—or one wheel locks while the twin sensor is `NaN` so `fix_pair` copies `0.0`—`have_front_wheels` (or `have_rear_wheels`) evaluates to `false`. ABS immediately exits into the `else` branch (lines 1234–1238), decays `abs_int_[w_i]` toward zero at `-6.0 * dt`, resets `prev_slip_b_[w_i] = 0.0`, and commands **100% unmodulated `brake_raw[w_i]`** (up to `90 bar` front / `50 bar` rear). Simultaneously, `bias_adapt_` disables rear-lockup bias recovery (`sr_live = 0.0`). The locked axle cannot unlock until `brake_raw` drops below `1.0 bar` or `vx <= 5.0 m/s`, causing total loss of steering authority (front lockup) or an immediate spin (rear lockup).
- **Minimal fix proposal**:
  Add explicit `bool has_front_wheels = true;` and `bool has_rear_wheels = true;` (or per-wheel validity booleans) to `VehicleState`, set them to `false` in `SanitizeInput()` only when raw wheel measurements on that axle are non-finite, and gate ABS/TC/`bias_adapt_` on those flags rather than `wheel > 0.0`. Clamp `std::max(omega[w_i], 0.0)` inside slip calculations only so negative bounce yields `slip_b = 1.0`.

---

### `LON-2` — `SelectGear` lacks a vehicle-speed over-rev guard and deadlocks permanently on a rejected or missed shift
- **Severity**: `HIGH`
- **File / Function / Lines**:
  - `src/racing_controller.cpp` — `RacingController::SelectGear()` (lines 625–659, especially lines 629, 643, 652–656), called from `RacingController::Step()` (line 997)
  - `src/racing_controller.cpp` — `RacingController::SanitizeInput()` (lines 694–698)
- **Root cause**:
  1. Downshift protection in `SelectGear()` evaluates `rpm_low = st.engine_rpm * veh.G[gear_cmd_ - 2] / veh.G[gear_cmd_ - 1]` (line 652) and the high-`ay` downshift block `if (ay_abs > 8.5 && st.engine_rpm > 4000.0)` (line 643) solely from `st.engine_rpm`, without checking the vehicle-speed-implied RPM in the target lower gear (`vx * veh.G[gear_cmd_ - 2] / veh.Rw * 30.0 / kPi`).
  2. Line 629 (`if (fb != gear_cmd_ || since_shift_ < params.shift_cooldown) return gear_cmd_;`) holds `gear_cmd_` indefinitely whenever `fb != gear_cmd_` with no timeout/resynchronization path.
- **Reachable failure scenario**:
  1. During heavy braking at high speed (e.g., `vx = 65 m/s` in 5th gear, where ground-matched RPM is ~`6,700 rpm` in 4th, ~`8,300 rpm` in 3rd, and ~`10,750 rpm` in 2nd), rear brake slip or rear lockup pulls `st.engine_rpm` below `4000 rpm` (or `raw.engine_rpm` is `NaN`/`0.0` on start-up when `last_valid_rpm_ == 0.0`). Both the cornering downshift guard (line 643) and the `8000.0 - margin` over-rev threshold (line 653) are bypassed, driving cascading downshifts (`5 -> 4 -> 3 -> 2 -> 1`). When rear tyres regain speed, the engine over-revs above 8000 rpm and `|F_coast|` multiplies up to `G[0]/G[5] ~= 2.98x`, destabilizing the rear axle.
  2. If the gearbox model rejects a downshift (e.g., internal over-rev interlock keeps `fb` in the higher gear) or drops a shift message, `fb != gear_cmd_` persists indefinitely and `SelectGear()` is permanently wedged returning the rejected `gear_cmd_`, disabling all future upshifts and downshifts.
- **Minimal fix proposal**:
  Pass `vx` to `SelectGear()`: compute `rpm_ground_cur = std::max(vx, 0.0) * veh.G[gear_cmd_ - 1] / veh.Rw * 30.0 / kPi` and `rpm_ground_low = std::max(vx, 0.0) * veh.G[gear_cmd_ - 2] / veh.Rw * 30.0 / kPi`, gate line 643 using `std::max(st.engine_rpm, rpm_ground_cur) > 4000.0`, and require `std::max(rpm_low, rpm_ground_low) < 8000.0 - margin` before downshifting. Add a timeout resync in `SelectGear()` (e.g., if `fb != gear_cmd_ && since_shift_ > 0.6`, set `gear_cmd_ = fb` and `since_shift_ = params.shift_cooldown`).

---

### `LON-3` — Longitudinal PI anti-windup (`a_hi` / `a_lo`) ignores downstream TC, governor, ESP, gear, friction-ellipse, hydraulic, and ABS saturations
- **Severity**: `MEDIUM`
- **File / Function / Lines**:
  - `src/racing_controller.cpp` — `RacingController::Step()` (lines 977–984; downstream saturations at lines 991–993, 1052–1103, 1146–1239)
- **Root cause**:
  Conditional integration of `int_lon_` (line 980) only checks `a_cmd < a_hi` (`AxDriveMax(params, veh, vx) + 2.0`) and `a_cmd > a_lo` (`-AxBrakeMax(params, veh, vx) - 2.0`). Those bounds add `+-2.0 m/s^2` headroom and reflect ideal straight-line limits across all gears (`AxDriveMax`) and `1.18x` warm-disc straight braking (`AxBrakeMax`), completely ignoring actual downstream clipping by: (a) traction control (`F_x_max`, `tc_red`), `alpha_r`/`beta` governors, ESP throttle cut (`cmd.pedal = 0.0`), and current-gear `cmd.pedal == 1.0` ceiling; (b) trail-braking friction-ellipse caps (`Ff_cap`, `Fr_max`, `k_steer`, `ar_rear_guard`, `alpha_r` `ease`), hydraulic pressure caps (`brake_front_max`, `brake_rear_max` when `brake_eff_ < 1.18`), and ABS modulation.
- **Reachable failure scenario**:
  - Under trail-braking or ABS braking with `e_v < 0`, achievable deceleration saturates at `-10..-18 m/s^2` while `a_lo` is `-23..-27 m/s^2`. `a_cmd > a_lo` stays true, winding `int_lon_` to `-int_max` (`-2.0 m/s^2` integral bias). At the apex (`e_v -> 0`), the controller continues commanding braking instead of transitioning cleanly to throttle.
  - On corner exit with `e_v > 0` while TC, `alpha_r`/`beta` governors, ESP, or high-gear `cmd.pedal == 1.0` limits actual drive force well below `AxDriveMax + 2.0`, `int_lon_` winds up to `+int_max` (`+2.0 m/s^2` bias), causing speed overshoot and delayed braking on the following straight.
- **Minimal fix proposal**:
  Update `int_lon_` after sections 5–6 using post-allocation saturation feedback: inhibit `e_v > 0` integration whenever `cmd.pedal >= 0.999`, `F_des` was clipped by `F_x_max`, or ESP forced `cmd.pedal = 0.0`; inhibit `e_v < 0` integration whenever `is_braking` and any of `Ff_cap`, `Fr_max`, `brake_front_max`/`brake_rear_max`, `ease < 1.0`, or ABS (`red > 0.05`) clips the demand.

---

### `LON-4` — Brake allocation ignores hydraulic pressure ceilings (`brake_front_max` / `brake_rear_max`) and `bias_adapt_` has a `[5.0, 8.0] m/s^2` `ay` deadband + uncompensated rear saturation
- **Severity**: `MEDIUM`
- **File / Function / Lines**:
  - `src/racing_controller.cpp` — `RacingController::Step()` (lines 1128–1143 and 1188–1202)
- **Root cause**:
  1. Lines 1188–1196 allocate `F_b` between `Ff` and `Fr` using only tyre-friction ceilings (`Ff_cap`, `Fr_max`), omitting the hydraulic pressure ceilings `Ff_hw_max = 2.0 * params.brake_front_max * 1e5 * veh.K_brake_f * brake_eff_ / rw_f_est_` and `Fr_hw_max = 2.0 * params.brake_rear_max * 1e5 * veh.K_brake_r * brake_eff_ / veh.Rw`. Lines 1200–1201 then clamp `bf` and `br` independently to `brake_front_max` and `brake_rear_max`, discarding clipped force rather than shifting it to the unsaturated axle.
  2. In `bias_adapt_` (lines 1129–1139), straight-line adaptation applies for `ay_meas < 5.0 && |alpha_r| < 0.045` and trail-braking reset only starts above `|alpha_r| > 0.055 || ay_meas > 8.0`. Across `ay_meas in [5.0, 8.0] m/s^2` (with `|alpha_r| <= 0.055`), `bias_adapt_` freezes at its prior offset (down to `-0.14`) and rear-lockup recovery (`sr_live > 0.075`) is disabled. Furthermore, straight adaptation keeps shifting `bias_adapt_` rearward (`-= 0.45 * ...`) even after the rear axle has already saturated at `brake_rear_max`.
- **Reachable failure scenario**:
  At `vx = 60 m/s` with `brake_eff_ = 1.0`, `Fr_hw_max ~= 4,439 N` (`50 bar`) is far below `Fr_max ~= 7,831 N` (`Ff_hw_max ~= 8,759 N`, `Ff_cap ~= 13,154 N`). If `bias_adapt_` shifts rearward to `-0.10` (`bias_f ~= 0.527`) during a `F_b = 13,000 N` stop, `Ff` takes `6,848 N` (`~70.4 bar`, leaving `~19.6 bar` / `~1,911 N` unused front capacity) while `Fr` requests `6,152 N` (`~69.3 bar`) and is clipped to `50.0 bar` (`4,439 N`), losing `~1,713 N` (`~2.38 m/s^2`) of achievable deceleration. Entering a corner in `ay_meas in [5.0, 8.0] m/s^2`, `bias_adapt_` stays latched rearward without `sr_live > 0.075` protection.
- **Minimal fix proposal**:
  Fold `Ff_hw_max` and `Fr_hw_max` into `Ff_cap` and `Fr_max` before computing `bias_f`, `Ff`, and `Fr`; inhibit negative `bias_adapt_` updates when `br >= 0.99 * params.brake_rear_max`; and allow `sr_live > 0.075` forward pullback or smooth decay across `ay_meas in [5.0, 8.0] m/s^2`.

---

### `LON-5` — Negative longitudinal speed (`vx < 0`) passes `SanitizeInput` and commands full forward throttle while sliding backwards
- **Severity**: `MEDIUM`
- **File / Function / Lines**:
  - `src/racing_controller.cpp` — `RacingController::SanitizeInput()` (line 683) and `RacingController::Step()` (lines 973–988, 1052–1103, 1217)
- **Root cause**:
  `SanitizeInput()` checks `std::abs(raw.vx) < 150.0` (allowing `-149.9 < vx < 0`), while the longitudinal stack assumes `vx >= 0`: `e_v = v_ref - vx` becomes large positive (`> v_ref`), `F_des = veh.m * a_cmd + veh.c2 * vx * vx` adds positive aero drag compensation (`c2 * vx^2`), `AxDriveMax` clamps negative RPM up to `2500`, `is_braking` evaluates `false`, `v_wheel >= 3.0` with negative rear wheel speeds yields negative `slip_drv` (bypassing TC), and ABS is inactive (`vx > 5.0` is false).
- **Reachable failure scenario**:
  If a spin leaves the vehicle sliding backwards (e.g., `vx = -15 m/s`), `Step()` requests maximum positive acceleration and outputs `cmd.pedal = 1.0` (100% forward throttle in 1st gear) with `0 bar` brake pressure instead of braking the car to a halt.
- **Minimal fix proposal**:
  In `Step()`, if `vx < -1.0`, bypass forward speed tracking, force `cmd.pedal = 0.0`, and apply symmetric braking (e.g., `SafeCommand()` brake fractions) until `vx >= -1.0`.

---

### `LON-6` — Online front rolling-radius estimator `rw_f_est_` copies its first sample raw with wide `[0.25, 0.38]` bounds
- **Severity**: `MEDIUM`
- **File / Function / Lines**:
  - `src/racing_controller.cpp` — `RacingController::Step()` (lines 1011–1020; contrast with `rw_r_est_` at lines 1021–1029)
- **Root cause**:
  Unlike `rw_r_est_` (which v4.4 fixed to low-pass filter from its nominal `0.3095 m` baseline on the first sample), `rw_f_est_` still overwrites `rw_f_est_ = rw_meas` directly on `!rw_f_init_` (lines 1014–1016) with a wide clamp `[0.25, 0.38]` (`-19%` to `+22%` relative to `veh.Rw_f = 0.3103 m`), despite already being initialized to `veh.Rw_f` in `LoadTrack()` and `ScrubInternalStates()`.
- **Reachable failure scenario**:
  If a single noisy/corrupt wheel-speed sample (e.g., `wheel_fl/fr` slow to spin up or reading a transient spike `~11 rad/s`) coincides with the first tick exceeding `vx > 15.0 m/s` and `|yaw_rate| < 0.05`, `rw_f_est_` latches to `0.38 m` (`+22.5%`) or `0.25 m` (`-19.4%`). For the next `~1 s` of straight driving (`tau = 0.3 s`), front ABS slip `slip_b` is biased by `-22.5%` (blinding front ABS and allowing lockup) or `+19.4%` (triggering false front ABS pressure cuts), and `F_nom` in `brake_eff_` is skewed by ~`20%`.
- **Minimal fix proposal**:
  Remove the raw first-sample assignment (`!rw_f_init_` overwrite) so `rw_f_est_` always low-pass filters starting from `veh.Rw_f`, and tighten the clamp around `veh.Rw_f` (e.g., `[0.92 * veh.Rw_f, 1.08 * veh.Rw_f]`).

---

### `LON-7` — Traction control rear load transfer `a_lt` uses unachievable `a_cmd` up to straight-line `AxDriveMax` in corners
- **Severity**: `MEDIUM`
- **File / Function / Lines**:
  - `src/racing_controller.cpp` — `RacingController::Step()` (lines 1055–1062)
- **Root cause**:
  Inside the `!is_braking` traction-ellipse limit, rear normal load `Fzr` uses `a_lt = std::clamp(a_cmd, 0.0, std::max(AxDriveMax(params, veh, vx), 0.0))` (line 1055). When `e_v > 0` in a corner, `a_cmd` reaches straight-line `AxDriveMax` (e.g. `11 m/s^2`), crediting phantom longitudinal load transfer (`+m * a_lt * h / L ~= +910 N`) that cannot exist when lateral acceleration `ay_tc` consumes most of the rear tyre friction circle.
- **Reachable failure scenario**:
  Near corner apex/exit (`vx = 30 m/s`, `ay_tc = 14 m/s^2`, `v_ref > vx` so `a_cmd ~= 11 m/s^2`), actual `ax ~= 2 m/s^2` yields `Fzr ~= 5,113 N` and true `F_x_max ~= 4,817 N`, whereas `a_lt = 11 m/s^2` yields `Fzr ~= 5,858 N` and `F_x_max ~= 6,035 N` (`+25%` overestimate, and `>+50%` closer to the lateral grip ceiling), permitting excessive drive torque right before `slip_drv` or `alpha_r` cuts in.
- **Minimal fix proposal**:
  Determine `a_lt` self-consistently via a 2-iteration fixed-point loop using `a_lt = std::max((F_x_max - veh.c2 * vx * vx) / veh.m, 0.0)` seeded from `std::max(st.ax, 0.0)`, or bound `a_lt` with `std::max(st.ax, 0.0)`.

---

### `LON-8` — `ResetStates()` leaves fault/actuator/radius state stale across resets and runs after `SanitizeInput()` on `t_sim` rewind
- **Severity**: `LOW`
- **File / Function / Lines**:
  - `include/control/racing_controller.hpp` — member states (lines 258–262, 272–275)
  - `src/racing_controller.cpp` — `RacingController::ResetStates()` (lines 282–318), `RacingController::SafeCommand()` (lines 664–676), `RacingController::SanitizeInput()` (lines 690–720), `RacingController::Step()` (lines 821, 836–837)
- **Root cause**:
  `ResetStates()` resets dynamic states (`int_lon_`, `tc_int_`, `abs_int_`, `gear_cmd_`, `brake_eff_`, etc.) but omits `last_valid_steer_`, `last_valid_vx_`, `last_valid_rpm_`, `last_valid_gear_`, `last_pedal_cmd_`, `rw_f_est_`/`rw_f_init_`, and `rw_r_est_`/`rw_r_init_`. Additionally, inside `Step()`, `SanitizeInput()` (line 821) executes *before* the `t_sim < prev_t_sim_ - 0.5` reset check (lines 836–837).
- **Reachable failure scenario**:
  After a high-speed run or crash (`last_valid_steer_ = 0.30 rad`, `last_valid_vx_ = 70 m/s`, `last_valid_gear_ = 5`), if `ResetStates()` is called (or `t_sim` rewinds) and the next tick faults (`SanitizeInput` fails, `FinalizeCommand` triggers `SafeCommand()`, or `ControlNode` times out), `SafeCommand()` outputs the previous run's `0.30 rad` steer, `25%` brake pressure, and `gear = 5` at standstill. On the rewind tick itself, an invalid `gear = 0` or `NaN` `engine_rpm` is replaced by the pre-rewind values.
- **Minimal fix proposal**:
  Reset `last_valid_steer_ = 0.0`, `last_valid_vx_ = 0.0`, `last_valid_rpm_ = 0.0`, `last_valid_gear_ = 1`, `last_pedal_cmd_ = 0.0`, `rw_f_est_ = veh.Rw_f`, `rw_f_init_ = false`, `rw_r_est_ = 0.3095`, and `rw_r_init_ = false` in `ResetStates()`, and check `t_sim` rewind before running `SanitizeInput()` substitutions.

---

### `LON-9` — Single non-finite brake pressure feedback is zeroed instead of paired per axle, inflating `brake_eff_`
- **Severity**: `LOW`
- **File / Function / Lines**:
  - `src/racing_controller.cpp` — `RacingController::SanitizeInput()` (lines 712–714) and `RacingController::Step()` (lines 1033–1043, 1198–1199)
- **Root cause**:
  While `SanitizeInput()` pairs left/right wheel-speed sensors (`fix_pair`, lines 699–711) when one sensor on an axle is non-finite, lines 712–714 replace any non-finite `brake_p_*` individually with `0.0` (and do not clamp negative readings).
- **Reachable failure scenario**:
  During straight-line braking (`|st.ay| < 6.0`, `st.ax < -5.0`, `p_avg_total > 20e5`), if one front brake pressure sensor becomes `NaN` (`-> 0.0 Pa`), `p_front_sum` drops by ~50% (`F_nom` drops by ~33%) while `F_meas` remains full deceleration. `eff_meas = F_meas / F_nom` jumps by up to `+50%` (clamped at `2.00`), rapidly raising `brake_eff_` (`tau = 0.12 s`) and scaling down commanded brake pressures (`bar_per_N_*` inversely proportional to `brake_eff_`) on all four wheels by ~`33%`.
- **Minimal fix proposal**:
  Clamp finite `brake_p_* >= 0.0`, pair `brake_p_fl`/`brake_p_fr` and `brake_p_rl`/`brake_p_rr` with `fix_pair` when a single sensor on an axle is non-finite, and skip `brake_eff_` adaptation on cycles where any pressure or `ax` input was substituted.

---


---

## 1. Lateral MPC & Solver — Criticalities Found

### MPC-1 — Hard `alpha_f` Anti-Understeer Box Constraints Conflict with Hard Rate Bounds (QP Infeasibility) and Silently Drop Under Severe Plowing
- **Severity:** `HIGH`
- **File / Function / Lines:**
  - `src/lateral_mpc.cpp`: `LateralMpc::StepWithCallback`, lines `350–355`, `600–613`, `622–637`, `664–689`, `695–697`
- **Root Cause:**
  1. Block 1 (`C_admm` rows `N .. 2N-1`, lines `600–613`) enforces **hard** steering-rate constraints (no soft proximal relaxation at lines `670–676`, `z_new = cl`): `lb(N+0) = u_prev_ - du_max_0`, `ub(N+0) = u_prev_ + du_max_0` at `k = 0`, and `-du_max_k <= u_k - u_{k-1} <= +du_max_k` for `k >= 1`.
  2. Block 0 (`C_admm` rows `0 .. N-1`, lines `624–636`) also enforces **hard** box bounds (`z_new = cl`), starting from the trust-region box `[lo_k, hi_k] = [max(-steer_max, u_bar[k] - 0.08), min(+steer_max, u_bar[k] + 0.08)]` and shrinking it with `[u_lo_af, u_hi_af] = [theta_f_k - af_lim, theta_f_k + af_lim]` via:
     - `if (u_lo_af < hi_k - 0.02) lo_k = std::max(lo_k, u_lo_af);`
     - `if (u_hi_af > lo_k + 0.02) hi_k = std::min(hi_k, u_hi_af);`
  3. Although v4.4 clamped `u_bar[0]` to `u_prev_ +- du_max_0` (lines `350–353`) so the `+-0.08` trust region always overlaps row `N + 0`, lines `632–633` subsequently tighten `lo_k` / `hi_k` to `u_lo_af` / `u_hi_af` **without** respecting the rate-feasible tube (`u_prev_ +- du_max_0` at `k = 0`, or propagated `du_max_k` bounds for `k >= 1`). Because `lo_0` reaches `0.08` below `u_bar[0]` while `lb(N+0) = u_prev_ - du_max_0` (`du_max_0 = 0.051 rad` at 100 Hz, `0.034 rad` at 500 Hz), any `u_hi_af` inside `[lo_0 + 0.02, u_prev_ - du_max_0)` (or `u_lo_af` inside `(u_prev_ + du_max_0, hi_0 - 0.02]`) creates **disjoint** hard constraints (`ub(0) < lb(N+0)` or `lb(0) > ub(N+0)`). Moreover, between RTI passes, line `696` sets `u_bar[k] = clamp(u_sol(k), -steer_max, steer_max)` without projecting onto the rate bounds, allowing `u_bar[0]` to drift outside `u_prev_ +- du_max_0` on `rti > 0`.
  4. Conversely, whenever front slip is even larger (`u_hi_af <= lo_k + 0.02` or `u_lo_af >= hi_k - 0.02`, i.e., `|u_bar[k] - theta_f_k| >= af_lim + 0.06`), the guard in lines `632–633` evaluates to `false` and **silently omits** the `alpha_f` bound altogether, leaving `ub(k) = min(steer_max, u_bar[k] + 0.08)`.
- **Reachable Failure Scenario:**
  During corner-entry or mid-corner understeer (e.g., `u_prev_ = +0.28 rad`, `du_max_0 = 0.051 rad`, `u_bar[0] = 0.229 rad`, `lo_0 = 0.149 rad`, `hi_0 = 0.309 rad`, `af_lim = 0.155 rad`):
  - If `theta_f_0 = +0.045 rad` (`alpha_f = 13.5 deg`), `u_hi_af = 0.200 > 0.169` sets `ub(0) = 0.200 < lb(N+0) = 0.229`. The QP is **strictly primal infeasible**: ADMM exhausts all 45 iterations (`qp_converged = false`), while `y_admm(0)` and `y_admm(N+0)` diverge in opposite directions (`+-rho * gap` per iteration) and leak through `C_admm^T` across the rate-coupled horizon, corrupting `u_sol`.
  - If `theta_f_0 = 0.00 rad` (`alpha_f = 16.0 deg`), `u_hi_af = 0.155 <= 0.169` skips tightening `hi_0`, leaving `ub(0) = +0.309 rad` and allowing full-lock plowing into the understeer.
- **Minimal Fix Proposal:**
  Maintain the forward rate-reachable envelope (`reach_lo[0] = max(-steer_max, u_prev_ - du_max_0)`, `reach_hi[0] = min(steer_max, u_prev_ + du_max_0)`, `reach_lo[k] = max(-steer_max, reach_lo[k-1] - du_max_k)`, `reach_hi[k] = min(steer_max, reach_hi[k-1] + du_max_k)`), project `u_bar` back onto the rate bounds between RTI passes (`line 696`), and clamp `u_lo_af` / `u_hi_af` against `[feas_lo, feas_hi]` (`feas_lo = max(lo_k, k == 0 ? reach_lo[0] : max(reach_lo[k], lo_prev - du_max_k))`, `feas_hi = min(hi_k, k == 0 ? reach_hi[0] : min(reach_hi[k], hi_prev + du_max_k))`) via `lo_k = max(lo_k, min(u_lo_af, feas_hi))` and `hi_k = min(hi_k, max(u_hi_af, feas_lo))`. This keeps the hard box and rate rows feasible while forcing maximum legal rate unwind toward `alpha_f_limit`.

---

### MPC-2 — ADMM Warm-Start Block 1 Shifts Steering Increments $\Delta u_1$ into Absolute Steering $u_0$ (Plus Linearized Constraint Offset Mismatch)
- **Severity:** `MEDIUM`
- **File / Function / Lines:**
  - `src/lateral_mpc.cpp`: `LateralMpc::StepWithCallback`, lines `382–395`, `568–583`, `594–613`
- **Root Cause:**
  1. When `admm_warm_valid_` is true and `sh = 1` (`dt_ctrl > 1e-4`), lines `386–393` shift every one of the 4 blocks identically: `z_admm(base + k) = z_admm_prev_[base + min(k + 1, N - 1)]` (and likewise for `y_admm`).
  2. In Block 1 (`base = N`), row `N + 0` (`line 600`) has `C_admm(N + 0, 0) = 1.0`, so `z_admm(N + 0)` represents the **absolute steering angle** $u_0 \in [u_{\text{prev}} - \Delta u_{\max,0},\, u_{\text{prev}} + \Delta u_{\max,0}]$, whereas rows `N + k` for `k >= 1` (`lines 609–610`) have `C_admm(N + k, k) = 1.0`, `C_admm(N + k, k - 1) = -1.0`, so `z_admm_prev_[N + 1]` stores the **steering increment** $\Delta u_1 = u_1^{\text{prev}} - u_0^{\text{prev}}$.
  3. Shifting `N + 1` into `N + 0` initializes `z_admm(N + 0)` to $\Delta u_1 \approx 0$ instead of $u_1^{\text{prev}} \approx u_0$, and copies the $\Delta u_1$ multiplier into `y_admm(N + 0)`.
  4. In Blocks 2 and 3 (`alpha_r` and `e_y`), `z_admm_prev_` stores shifted values of `C_prev * u_prev_sol` (i.e., `alpha_r - ar0_prev` and `ey - ey0_prev`), which become offset from `C_admm * u_bar` whenever the re-blended trajectory `u_bar` (`line 349`) or LTV Jacobians `row_ar` / `row_ey` change between ticks.
- **Reachable Failure Scenario:**
  On every normal cornering tick (`|u_0| ~ 0.10–0.32 rad`), `z_admm(N + 0)` starts ~`0` instead of `u_0`, injecting an artificial primal error of `|u_0|` and a spurious force term $-\rho u_0$ directly onto `u_0` (the executed command) at iteration 0, degrading ADMM warm-start convergence and biasing `u_sol(0)` whenever the solver terminates early or hits the 45-iteration cap.
- **Minimal Fix Proposal:**
  For `blk = 1`, shift only `k = 1 .. N - 1`, and initialize `z_admm(N + 0) = z_admm_prev_[std::min(sh, N - 1)]` (matching `u_0` from Block 0) with `y_admm(N + 0) = y_admm_prev_[N + 0]` (or `0.0` when `sh == 1`). After assembling `C_admm` in RTI pass 0, initialize `z_admm.segment(2 * N, 2 * N) = C_admm.bottomRows(2 * N) * u_bar_vec` while retaining the shifted dual variables `y_admm`.

---

### MPC-3 — ADMM Dual Residual Check Omits $\rho$ and $C_{\text{admm}}^T$, Causing Premature Convergence Exit
- **Severity:** `MEDIUM`
- **File / Function / Lines:**
  - `src/lateral_mpc.cpp`: `LateralMpc::StepWithCallback`, lines `640–641`, `661–688` (specifically lines `680–685`)
- **Root Cause:**
  Line `681` accumulates `r_dual = std::max(r_dual, std::abs(z_new - z_old));` (`||z^{k+1} - z^k||_inf`) and stops early with `qp_converged = true` whenever `r_prim < 2e-4 && r_dual < 2e-4` (`line 685`). In ADMM for $\min \frac{1}{2} u^T H u + g_q^T u$ s.t. $C u = z$, the KKT dual residual in decision-variable space is $\|\rho C_{\text{admm}}^T (z^{k+1} - z^k)\|_\infty$ (plus $\rho(1-\alpha_{\text{rel}}) C_{\text{admm}}^T (C_{\text{admm}} u^{k+1} - z^{k+1})$ for over-relaxation), not $\|z^{k+1} - z^k\|_\infty$:
  1. Missing $\rho = 30.0$ underestimates the dual residual by `30x` even on identity rows (`0..N-1`).
  2. Missing $C_{\text{admm}}^T$ ignores the sensitivity scale of track-limit rows (`row_ey` in Block 3, whose entries reach `10–50 m/rad` at high speed over 1.0 s), underestimating $\|\rho C^T \Delta z\|_\infty$ by up to `>1000x`.
  3. On active soft rear-slip rows (`p_alpha_slack = 8000`, `rho = 30`, line `672`), `z_new = (30 * v_i + 8000 * cl) / 8030` shrinks `|z_new - z_old|` by `30 / 8030 ≈ 0.00374`, masking slow dual convergence of `y_admm`.
- **Reachable Failure Scenario:**
  When track-limit or rear-slip constraints are active, `|z_new - z_old|` and `|Cu - z_new|` can fall below `2e-4` as early as iteration `9` (`it + 1 == 10`), causing ADMM to break early and report `qp_converged = true` while the true Lagrangian stationarity error $\|H u + g_q + C_{\text{admm}}^T y\|_\infty$ remains `O(0.01–0.2)` (orders of magnitude above `2e-4`).
- **Minimal Fix Proposal:**
  Compute the true dual residual `const VecN r_dual_vec = rho * (C_admm.transpose() * (z_admm - z_old_vec));` at check steps (`chk`) and compare `r_dual_vec.lpNorm<Eigen::Infinity>()` against an appropriately scaled dual tolerance (or OSQP-style absolute/relative tolerance).

---

### MPC-4 — Emergency Countersteer Hold `w_em_hold_` Freezes During `low_speed_mode_` and Triggers Spurious Override Past 8.0 m/s
- **Severity:** `MEDIUM`
- **File / Function / Lines:**
  - `src/lateral_mpc.cpp`: `LateralMpc::StepWithCallback`, lines `227–260`, `714–725`
- **Root Cause:**
  When `st.vx < 7.0 m/s`, `low_speed_mode_` activates and lines `232–244` return early at line `243` **before** lines `247–256` compute `ar_now` and decay `w_em_hold_` (`w_em_hold_ = std::max(0.0, w_em_hold_ - dt_ctrl / 0.35)`). Consequently, `w_em_hold_` stays latched at its pre-slowdown value (up to `1.0`) for the entire time spent below `8.0 m/s`.
- **Reachable Failure Scenario:**
  After an oversteer/spin event (`|ar_now| > 0.130 rad` driving `w_em_hold_` toward `1.0`), if the car slows below `7.0 m/s` (or stops and stabilizes with `ar_now ~ 0`), `w_em_hold_` remains frozen. When the vehicle subsequently accelerates above `8.0 m/s` and exits `low_speed_mode_`, line `714` immediately activates with `w_em ~ 1.0`, overriding the MPC command with `u_em`, discarding `admm_warm_valid_`, and suppressing normal MPC tracking for up to `0.35 s`.
- **Minimal Fix Proposal:**
  Reset `w_em_hold_ = 0.0` (or decay `w_em_hold_ = std::max(0.0, w_em_hold_ - dt_ctrl / 0.35)` for `dt_ctrl > 1e-4`) inside the `if (low_speed_mode_)` block before returning at line `243`.

---

### MPC-5 — Smith-Predictor `dt_hist_` Clamping `[0.002, 0.05]` Breaks Delay Compensation Above 500 Hz / Below 20 Hz and Truncates Uncovered Tail Delay
- **Severity:** `MEDIUM`
- **File / Function / Lines:**
  - `include/control/lateral_mpc.hpp`: `MpcConfig::kDelayHist`, lines `10–13`
  - `src/lateral_mpc.cpp`: `LateralMpc::DelayedCommand` (line `56`), `LateralMpc::StepWithCallback` (lines `199`, `211`, `221`, `275–298`)
  - Cross-reference: `src/control_node.cpp` (line `66`, `control_rate_hz` allowed in `[10.0, 1000.0]`), `src/racing_controller.cpp` (line `840`, `dt` capped at `0.10 s`)
- **Root Cause:**
  1. `lateral_mpc.hpp:10–12` documents that `kDelayHist = 64` supports the `52 ms` nominal delay up to `~1.2 kHz`, and `control_node.cpp:66` allows `control_rate_hz` up to `1000 Hz` (`dt_ctrl = 0.001 s`) and down to `10 Hz` (`dt_ctrl = 0.10 s`). However, `lateral_mpc.cpp` clamps every `dt_hist_` entry to `[0.002, 0.05]` (`lines 199, 211, 221`) and floors `dt_hist_[i]` at `0.002` (`lines 56, 276, 289`).
  2. In addition, if `td` exceeds the total time in `dt_hist_` (so `rem > 0` after the backward scan at `lines 275–286`), the forward loop (`lines 288–298`) integrates only the buffered history duration and drops the remaining `rem` seconds.
- **Reachable Failure Scenario:**
  - At `control_rate_hz = 1000 Hz` (`dt_ctrl = 0.001 s`), every entry is stored as `0.002 s` (`2x` real time). For `td = 0.052 s`, `DelayedCommand` and the Smith predictor integrate only `26` steps — covering just **26 ms** of real command history instead of **52 ms** — leaving `26 ms` of uncompensated delay and degraded phase margin at high speed.
  - At `10–18 Hz` or after a `50–100 ms` loop stall (`dt_ctrl in (0.05, 0.10] s`), clamping `dt_hist_[63]` to `0.05 s` forces the Smith predictor to attribute `2–70 ms` to stale `u_hist_[62]` instead of `u_hist_[63]`.
- **Minimal Fix Proposal:**
  Relax the `dt_hist_` clamp from `[0.002, 0.05]` to `[1e-4, 0.15]` (and floor `std::max(dt_hist_[i], 1e-4)` matching the `dt_ctrl > 1e-4` gate). If `rem > 1e-5` remains after lines `275–286`, integrate an initial `rem` segment using `u_hist_[0]` before looping `i = 0 .. kDelayHist - 1`.

---

### MPC-6 — Zero-Elapsed-Time Call (`dt_ctrl <= 1e-4`) Uses Fallback `dt_eff = 0.010`, Allowing Single-Tick Steering Steps Without Updating State
- **Severity:** `LOW`
- **File / Function / Lines:**
  - `src/lateral_mpc.cpp`: `LateralMpc::StepWithCallback`, lines `233–243`, `325`, `329`, `707`, `718–719`, `742–755`
- **Root Cause:**
  While `low_speed_mode_` handles `dt_ctrl <= 1e-4` consistently by setting `du_kin = 0.0` (`line 233`) and holding `u_prev_`, the MPC path sets `dt_eff = (dt_ctrl > 1e-4) ? std::clamp(dt_ctrl, 0.004, 0.040) : 0.010;` (`line 325`). That yields `du_max_0 = 0.051 rad` (`line 329`) and `du_em = 0.068 rad` (`line 718`) even when `dt_ctrl <= 1e-4`, while `if (dt_ctrl > 1e-4)` (`line 742`) skips updating `u_prev_`, `u_plan_`, and `u_hist_`.
- **Reachable Failure Scenario:**
  If consecutive `/sim_out` messages arrive with `0 < raw_dt <= 1e-5` (passing `control_node.cpp:566`'s `stamp != last_stamp_processed_`, then mapped to `dt = 0.0` by `racing_controller.cpp:840`) or `LateralMpc::Step` is invoked with `dt_ctrl = 0.0`, the MPC outputs a steering command shifted up to `+-0.051 rad` (or `+-0.068 rad` in override) for zero elapsed time without recording it in `u_prev_` or the delay buffer.
- **Minimal Fix Proposal:**
  When `dt_ctrl <= 1e-4` and `initialized_` is true, return the held command (`u_prev_`, `ff_now`, `st.e_y`) directly (matching `low_speed_mode_`), or set `du_max_0 = 0.0` and `du_em = 0.0` when `dt_ctrl <= 1e-4`.

---

> **Sub-areas verified with no criticalities found:** `Dynamics` single-track path equations (`lines 87–130`), `IntegrateRK2` (`lines 132–144`), analytical Jacobians `Ac`/`Bc` and 2-substep Crank-Nicolson discretization (`lines 416–500`), dense sensitivity condensation `G[k]` (`lines 502–509`), quadratic cost assembly `H`/`g_q` and soft-penalty proximal operators (`lines 515–592`, `670–676`), and `Reset`/`ResetToSteer` member initialization (`lines 29–51`).


---

## 2. Speed Profiler & ILC — Criticalities Found

### PROF-1 — `UpdateIlcOnLapComplete` Applies Maximum Speed-Up (`+ilc_step_up`) to Unvisited Track Bins
- **Severity:** `MEDIUM`
- **File / Function / Lines:**
  - `src/racing_controller.cpp`: `RacingController::UpdateIlcOnLapComplete` (lines `229–274`, specifically `234`, `246–263`), `RacingController::ResetIlcLapStats` (lines `219–227`), `RacingController::Step` (lines `864–866`, `1248–1256`)
- **Root Cause:**
  `Step()` only marks `ilc_visited_[bi] = 1` and records peak telemetry (`ilc_max_ar_`, `ilc_max_af_`, `ilc_max_ey_`, `ilc_max_sbf_`, `ilc_offtrack_`) when `vx > 8.0` (line `1248`). Meanwhile, `UpdateIlcOnLapComplete()` proceeds with the lap update whenever at least 80% of bins were visited (`visited >= 0.80 * nb`, line `234`), allowing up to 20% of track bins to remain unvisited (`ilc_visited_ == 0`, with all `ilc_max_*` still at `0.0` from `ResetIlcLapStats()`). Inside the per-bin update loop (lines `246–263`), neither `ilc_visited_[b]` nor `ilc_visited_[b1]` is checked: any unvisited bin pair `(b, b1)` has `ar = af = ey = sbf = 0.0` and `off = false`, which satisfies `ar < 0.078 && af < 0.135 && ey < 0.72 && sbf < 0.18` with full margin `m_ar = 1.0`, applying the maximum `+params.ilc_step_up` (`+2.2%`) without any measured data.
- **Reachable Failure Scenario:**
  1. Starting an out-lap or pit-exit run in `(0, 0.20 * length_)` visits `>= 80%` of bins before crossing `s = 0`, causing `UpdateIlcOnLapComplete()` to boost `ilc_scale_` by `+2.2%` across all undriven Sector 1 bins `[0, s_start)`.
  2. A `/sim_out` dropout longer than `250 ms` at `80 m/s` (`> 20 m`, noting `PATCH_LOG.md` records real simulator gaps up to `0.483 s` ≈ `38.6 m`) or a spin/slow recovery (`vx <= 8.0 m/s` through a corner bin) leaves `ilc_visited_ == 0` in those bins and paradoxically increases their target speed by `+ilc_step_up` on the next lap.
- **Minimal Fix Proposal:**
  Require `ilc_visited_[b] != 0 && ilc_visited_[b1] != 0` before entering the `else if` step-up branch at lines `258–261` (hold `delta = 0.0` when either bin was unvisited and no over-limit event occurred on the visited bin).

---

### PROF-2 — `LoadTrackBorders` Lacks Global Fallback, Distance/Overflow Guards, and Width Sanity Checks
- **Severity:** `MEDIUM`
- **File / Function / Lines:**
  - `src/racing_controller.cpp`: `RacingController::LoadTrackBorders` (lines `418–455`), cross-reference `RacingController::Step` (lines `913–922`)
  - Cross-reference `src/lateral_mpc.cpp`: line `675` (`p_border_slack`)
  - Cross-reference `src/control_node.cpp`: lines `328–331`
- **Root Cause:**
  After `i == 0`, `signed_offset` searches only a fixed `win = 240`-index window around `hint` (`st_i = hint - 120`, lines `435–441`) with no distance threshold, no global fallback (unlike `Project()` at lines `602–607`), no overflow protection on `(bx[j] - px)^2 + (by[j] - py)^2`, and no validation of the resulting lateral bounds or track width. It writes directly to `border_left_`/`border_right_` in place (lines `451–452`) and unconditionally returns `true` (line `454`).
- **Reachable Failure Scenario:**
  If border CSVs have finer point spacing than the `0.5 m` resampled racing line (e.g., `0.05 m` spacing → `±120` indices = only `±6 m` along a sharp outer hairpin), contain a discontinuity > 120 indices, or come from a mismatched track/origin (or extreme finite coordinates `|x| > 1e154` overflowing `d` to `+Inf` so `d < best_d` never triggers), `hint` loses synchronization or produces corrupt/non-finite offsets while `LoadTrackBorders()` still returns `true` and overwrites the safe `±5 m` defaults. When `b_l < b_r + 0.30` in `Step()` (lines `915–922`), the MPC bounds collapse to `0.5 * (b_l + b_r) ± 0.15 m` around the shifted offset, causing `p_border_slack = 800.0` (`lateral_mpc.cpp:675`) to steer the car off-track toward the phantom corridor instead of preserving `±5 m` as `control_node.cpp:328–331` expects on `false`.
- **Minimal Fix Proposal:**
  Compute offsets into temporary `bl`/`br` vectors; inside `signed_offset`, fall back to a global `[0, nb)` search if `best_d > 30.0 * 30.0` or `!std::isfinite(best_d)`; return `false` (preserving the existing `±5 m` bounds) if any final `best_d > 50.0 * 50.0`, any offset is non-finite, or `bl[i] - br[i] < 2.0`.

---

### PROF-3 — `Project` Can Return Negative `s` (UB in `Step` ILC Bin Cast) or `NaN` on Large Finite Coordinates
- **Severity:** `MEDIUM`
- **File / Function / Lines:**
  - `src/racing_controller.cpp`: `RacingController::Project` (lines `589–620`, specifically `597`, `604`, `617–618`), `RacingController::SanitizeInput` (lines `681–683`), `RacingController::Step` (lines `867`, `1250`), cf. `RacingController::Interp` (lines `211–212`)
- **Root Cause:**
  1. `Project()` line `617` wraps longitudinal progress via a single addition `s = std::fmod(s_[i0] + along + length_, length_);` rather than normalizing negative `fmod` results like `Interp()` (`lines 211–212`). Whenever `s_[i0] + along < -length_`, `std::fmod` keeps the negative sign and outputs `s < 0.0`.
  2. `SanitizeInput()` lines `681–683` only checks `std::isfinite(raw.x) && std::isfinite(raw.y)` with no magnitude bound (unlike `vx, vy, yaw_rate`). For large finite coordinates (`|x|` or `|y| > ~1e154`), `(x_[i] - x)^2 + (y_[i] - y)^2` in `Project()` lines `597, 604` overflows to `+Inf`, making `d < best_d` (`+Inf < DBL_MAX`) always `false`, so `along` overflows to `±Inf` and `std::fmod(±Inf, length_)` produces `s = NaN` and `e_y = NaN`.
- **Reachable Failure Scenario:**
  1. On a short closed test track (`5.0 m < length_ < 20 m`, permitted by `LoadTrack` line `342`) or on a corrupt localization jump `> length_` behind point `0`, `Project()` outputs `s < 0.0`, triggering **undefined behavior** at `Step()` line `1250` (`static_cast<std::size_t>((s / length_) * static_cast<double>(nb))`) when casting a negative `double` to `std::size_t`.
  2. A finite extreme coordinate (`|x| > 1e154`, analogous to the `heading = 1e300` fault test) passes `SanitizeInput()` and yields `s = NaN, e_y = NaN` from `Project()`, latching `prev_s_ = NaN` at `Step()` line `867`.
- **Minimal Fix Proposal:**
  Wrap `s` in `Project()` identically to `Interp()`: `s = std::fmod(s_[i0] + along, length_); if (s < 0.0) s += length_; if (s >= length_) s = 0.0;`. Guard `std::isfinite(s) && s >= 0.0` before the `size_t` cast at `Step()` line `1250`, and enforce a plausibility bound on `raw.x, raw.y` in `SanitizeInput()` (or overflow-safe `std::hypot` comparison in `Project()`).

---

### PROF-4 — `LoadTrack` Mutates `ds_` Across Multiple Calls and Corrupts `length_` if Validation Throws
- **Severity:** `LOW`
- **File / Function / Lines:**
  - `src/racing_controller.cpp`: `RacingController::LoadTrack` (lines `341–345`)
  - `include/control/racing_controller.hpp`: `RacingController::ds_` (line `227`)
- **Root Cause:**
  `LoadTrack()` uses the member `ds_` (initialized to `0.5` in `racing_controller.hpp:227`) in the minimum-length check (`length_ > 10.0 * ds_`, line `342`) and sample count (`floor(length_ / ds_)`, line `344`), then overwrites `ds_ = length_ / n` (line `345`). In addition, `length_ = s_raw.back()` (line `341`) is written before line `342` can throw.
- **Reachable Failure Scenario:**
  When reusing a single `RacingController` instance across multiple `LoadTrack()` calls (e.g., unit tests or replay tools), a prior track with `ds_ != 0.5` (up to `~0.55 m` on short tracks) shifts the minimum length threshold, sample count, and curvature averaging span for subsequent tracks; if a second `LoadTrack()` throws at line `342`, `length_` is overwritten with the degenerate track length while `x_` and `v_prof_` still hold the previous track, breaking `Interp()` and `Project()`. (Single-shot ROS startup via `ControlNode` is unaffected.)
- **Minimal Fix Proposal:**
  Compute `const double len = s_raw.back();` and validate `len > 10.0 * kNominalDs` (`0.5`) locally before committing `length_ = len;` and `ds_ = len / static_cast<double>(n);`.

---

### PROF-5 — `LoadIlcInitFile` Silently Truncates on Non-Numeric / `NaN` / `Inf` Tokens and Mis-Parses Multi-Key `#` Headers
- **Severity:** `LOW`
- **File / Function / Lines:**
  - `include/control/datatypes.hpp`: `LoadIlcInitFile` (lines `93–122`; cf. `ReadRow` lines `65–69`)
- **Root Cause:**
  1. `while (is >> v) scale.push_back(v);` (line `118`) exits silently at the first non-numeric token or text `"NaN"` / `"Inf"` (`libstdc++` `operator>>(double&)` sets `failbit` on `"NaN"`/`"Inf"`, making the `std::isfinite(v)` check at line `120` dead for text tokens), silently dropping trailing values on that line while returning `true` if `scale` is non-empty.
  2. Header parsing (`line[0] == '#'`, lines `103–114`) fails to skip leading whitespace before `#`, captures `racing_line=` to end-of-line (breaking if `track_length=` or a comment follows on the same `#` line), and accepts non-finite `track_length=NaN`/`Inf` from `std::stod`.
- **Reachable Failure Scenario:**
  A corrupted or manually edited ILC init file containing `"NaN"` or non-numeric text on a data line silently loses values from that line onward instead of returning `false`, either causing a misleading bin-count mismatch in `SetIlcInit()` or shifting bin multipliers if subsequent lines fill the count; `# racing_line=traj_filo5.csv track_length=5212.75` fails filename matching and `# track_length=NaN` bypasses length verification in `control_node.cpp:289`.
- **Minimal Fix Proposal:**
  Tokenize each non-comment line by whitespace after replacing `,`/`;` with spaces and validate every token with `std::strtod` + end-pointer + `std::isfinite(v)` (matching `ReadRow`, lines `65–69`), returning `false` on any invalid token; trim leading whitespace, parse `racing_line=` up to whitespace, and check `std::isfinite(track_length)`.

---

### Sub-Areas Verified Clean (No Genuine Criticalities Found)
- **`Wrap` & `Interp`** (`racing_controller.cpp:201–217`): Closed-form `std::fmod` + negative adjustment + `std::isfinite(s)` guard handle negative, wrapped, and `NaN`/`Inf` queries cleanly without `size_t` cast UB or `s = length_` discontinuity.
- **Physics Envelope Helpers (`AyMax`, `AxBrakeMax`, `AxBrakeTrailMax`, `AxDriveMax`)** (`racing_controller.cpp:97–196`): Monotonic bisection/fixed-point loops, valid friction-ellipse clamping (`rf < 0.96`, `rr < 0.94`), consistent `Fz0r` denominator (`mur_exact`), and continuous `w_lat` blend (`AxBrakeTrailMax`). (Unused local `mur` + `(void)mur;` at lines `104–105` is benign dead code.)
- **`ComputeProfileBuffers` / `SetIlcInit` / `ResetStates` / Async Worker Lifecycle** (`racing_controller.cpp:276–318`, `457–587`, `807–816`): Under `ControlNode`'s single-timer-thread caller model, `params_snap_`/`veh_snap_`/`ilc_snap_buf_` are written only after `!profile_busy_` and `profile_worker_.join()`, `profile_ready_` (`release`/`acq_rel`) strictly orders `v_prof_next_`/`a_prof_next_` publication before the O(1) swap in `Step()`, queued rebuilds (`rebuild_pending_`) and `std::thread` exceptions are handled without stuck `profile_busy_`, `LoadTrack`/`BuildSpeedProfile`/`~RacingController` join `profile_worker_`, and `ResetStates()` resets `ilc_scale_` to `ilc_init_` and triggers a rebuild when learned multipliers differ from baseline.


---

## 5. Risoluzione Orchestrator — Modifiche Apportate e Validazione (`v4.4.4`)

Tutti i **26 finding** individuati dai 4 agenti Neon (`MPC-1..6`, `PROF-1..5`, `LON-1..9`, `ROS-1..6`) sono stati esaminati dall'orchestrator e risolti nei sorgenti di `base_software_control/`, preservando le scelte progettuali intenzionali validate sul simulatore (modello single-track `kCmono = 1.32` in `lateral_mpc.cpp` vs Pacejka a due assi nel feedforward longitudinale, unità `bar` ai comandi freno vs `Pa` in telemetria, path `$HOME/sim_challenge/...` in `constants.param.yaml`, e tuning CMA-ES `v4.4.3`).

### Tabella di Risoluzione delle Criticità

| ID | Stato | File Modificati | Intervento Applicato |
|---|---|---|---|
| **MPC-1** | FIXED | `src/lateral_mpc.cpp` | Proiezione sequenziale *rate-reachable* forward/backward (`[u_k - du_max, u_k + du_max]`) su `u_bar` tra iterazioni RTI e sui box bound di `alpha_f` lungo l'orizzonte (`k = 0..N-1`) per mantenere `alpha_f` sempre fisicamente raggiungibile e coerente con il vincolo di sterzata. |
| **MPC-2** | FIXED | `src/lateral_mpc.cpp` | Corretto lo shift warm-start del blocco 1 ADMM (`z_admm(N + k)` e `y_admm(N + k)`): per `k = 0`, `z_admm(N + 0)` ora riceve `z_admm_prev_[sh]` (il comando di sterzo `u_0` all'orizzonte traslato) con duale resettato a `0.0`, anziché leggere erroneamente il blocco 2 (`e_y`). |
| **MPC-3** | FIXED | `src/lateral_mpc.cpp` | Sostituito il criterio d'arresto duale non scalato con il vero residuo KKT duale `\|\|rho * C_admm^T * (z_admm - z_old)\|\|_inf < 5e-3`. |
| **MPC-4** | FIXED | `src/lateral_mpc.cpp` | Nel ramo `low_speed_mode_`, il peso `w_em_hold_` decresce esponenzialmente (`std::exp(-dt_eff / 0.15)`) verso `0.0` invece di restare congelato al valore pre-arresto durante soste o ripartenze. |
| **MPC-5** | FIXED | `src/lateral_mpc.cpp` | Rilassato il clamp di `dt_hist_` nel Smith predictor a `[1e-4, 0.15]` s e di `dt_eff` a `[0.001, 0.100]` s; integrato il residuo temporale `rem > 1e-5` s con `u_hist_[0]` quando la finestra storica è più corta del ritardo configurato. |
| **MPC-6** | FIXED | `src/lateral_mpc.cpp` | Aggiunta guardia esplicita `dt_ctrl <= 1e-4` s in `LateralMpc::Step()` per mantenere l'ultimo comando/predittore senza aggiornare i filtri né sprecare un'iterazione RTI a passo nullo. |
| **PROF-1** | FIXED | `src/racing_controller.cpp` | In `UpdateIlcOnLapComplete()`, l'incremento positivo (`+ilc_step_up`) richiede che entrambi i bin adiacenti (`ilc_visited_[b] != 0 && ilc_visited_[b1] != 0`) siano stati effettivamente visitati durante il giro. |
| **PROF-2** | FIXED | `src/racing_controller.cpp` | In `LoadTrackBorders()`, scrittura in buffer temporanei `bl`/`br`, ricerca globale `[0, nb)` di fallback se la finestra locale supera `30 m`, e rifiuto atomico (`return false`, preservando i bordi correnti) se distanza > `50 m`, valori non finiti o semilarghezza < `2.0 m`. |
| **PROF-3** | FIXED | `src/racing_controller.cpp` | Normalizzazione robusta `s in [0, length_)` in `Project()`, bounds `|x|, |y| < 1e9` in `SanitizeInput()`, e clamping difensivo dell'indice bin ILC con guardia su `std::isfinite(s)` e `length_ > 0`. |
| **PROF-4** | FIXED | `src/racing_controller.cpp` | In `LoadTrack()`, uso della costante nominale `kNominalDs = 0.5` m per validazione e dimensionamento griglia prima di aggiornare `length_` e `ds_`. |
| **PROF-5** | FIXED | `include/control/datatypes.hpp` | `LoadIlcInitFile()` ora salta whitespace iniziale prima di `#`, estrae `racing_line=` fino al primo delimitatore di spazio/controllo, verifica `# track_length=` finito > `0`, e analizza tutti i token numerici con `std::strtod` + `std::isfinite` rifiutando `"NaN"`/`"Inf"`/testo corrotto invece di troncare la riga silenziosamente. |
| **LON-1** | FIXED | `include/control/racing_controller.hpp`, `src/racing_controller.cpp` | Aggiunti `has_front_wheels` e `has_rear_wheels` in `VehicleState` impostati da `SanitizeInput()` prima dell'azzeramento dei sensori mancanti: il bloccaggio al 100% (`omega == 0`) con sensori validi non disattiva più ABS e `bias_adapt_`; velocità ruota clampate a `omega >= 0`. |
| **LON-2** | FIXED | `include/control/racing_controller.hpp`, `src/racing_controller.cpp` | `SelectGear()` ora riceve `vx`, calcola `rpm_ground = max(vx, 0) * G / Rw * 30 / pi` per impedire downshift in fuorigiri e preservare il blocco a centro curva (`ay > 8.5`) anche durante bloccaggi posteriori, e riallinea `gear_cmd_ = fb` dopo timeout di cambiata `> 0.6 s`. |
| **LON-3** | FIXED | `src/racing_controller.cpp` | L'anti-windup di `int_lon_` viene eseguito post-allocazione tenendo conto di saturazione pedale/TC/ESP (`drive_saturated`) e saturazione idraulica/ABS (`brake_saturated`). |
| **LON-4** | FIXED | `src/racing_controller.cpp` | I limiti idraulici massimi (`Ff_hw_max`, `Fr_hw_max`) entrano in `Ff_cap` e `Fr_max` prima dell'allocazione della forza frenante (recuperando coppie sull'asse non saturo), inibito lo spostamento negativo di `bias_adapt_` con posteriore vicino al tetto `brake_rear_max`, e coperta la banda `ay in [5, 8] m/s^2` dalla protezione anti-bloccaggio `sr_live > 0.075`. |
| **LON-5** | FIXED | `src/racing_controller.cpp` | Introdotta guardia `reverse_hold = (vx < -0.5)`: in retromarcia involontaria forza `gear = 1`, `pedal = 0`, congelamento `int_lon_` e frenata simmetrica di arresto (`0.25 * b_max`). |
| **LON-6** | FIXED | `src/racing_controller.cpp` | Calibrazione `rw_f_est_` filtrata fin dal primo campione valido intorno a `veh.Rw_f` con clamp simmetrico `[0.92 * Rw_f, 1.08 * Rw_f]` e guardia `st.has_front_wheels`. |
| **LON-7** | FIXED | `src/racing_controller.cpp` | Trasferimento di carico `a_lt` nella TC calcolato tramite 2 iterazioni a punto fisso autoconsistenti (inizializzato da `st.ax` clampato a `[0, AxDriveMax]`) ed effettiva capacità `F_x_max` dell'asse posteriore. |
| **LON-8** | FIXED | `src/racing_controller.cpp` | In `Step()`, il reset su riavvio simulazione (`t_sim < prev_t_sim_ - 0.5`) viene eseguito prima di `SanitizeInput()`; `ResetStates()` azzera anche `rw_f_est_`, `rw_f_init_`, `rw_r_est_`, `rw_r_init_`, `last_pedal_cmd_`, `last_valid_steer_`, `last_valid_vx_`, `last_valid_rpm_`, `last_valid_gear_`. |
| **LON-9** | FIXED | `include/control/racing_controller.hpp`, `src/racing_controller.cpp` | Pairing sinistro/destro e clamp `>= 0` sulle pressioni freno in `SanitizeInput()`; esclusione dell'osservatore `brake_eff_` nei passi in cui `ax` o le pressioni freno hanno subito sostituzione (`ax_bad || bp_bad`). |
| **ROS-1** | FIXED | `include/control/racing_controller.hpp`, `include/control/lateral_mpc.hpp` | Allineati tutti i default struct C++ (`ControllerParams`, `VehicleModel`, `MpcConfig`) con `param/parameters.param.yaml` e `param/constants.param.yaml` (`grip_scale = 0.795`, `brake_grip_scale = 0.928`, `mpc_w_ey = 5.18`, `mpc_w_course = 14.58`, `mpc_w_yaw = 20.0`, `mpc_w_du = 61.0`, `mpc_alpha_r_limit = 0.0945`, `use_csv_speed = true`, `c2 = 0.731325`, `Iz = 1326.0`). |
| **ROS-2** | FIXED | `src/control_node.cpp`, `include/control/datatypes.hpp` | Gestione cross-platform di `line_name` via `find_last_of("/\\")`; rifiuto esplicito dell'ILC init se manca `# racing_line=` (`ilc_line.empty()`) o se `# track_length=` non è finito/coerente. |
| **ROS-3** | FIXED | `include/control/control_node.hpp`, `src/control_node.cpp` | `params_dirty_` processato anche senza nuovi `/sim_out`; versione base salvata in `rebuild_base_version_` prima di `RequestProfileRebuild()` e logging spostato dopo `Step()` (quando avviene lo swap effettivo). |
| **ROS-4** | FIXED | `include/control/control_node.hpp`, `src/control_node.cpp` | Aggiunto contatore monotonico `sim_out_seq_` / `last_seq_processed_` per deduplicare correttamente anche messaggi con timestamp nullo (`stamp == 0`). |
| **ROS-5** | FIXED | `src/control_node.cpp` | Irrigiditi `kParamRanges` (`brake_front_max >= 5.0`, `upshift_rpm in [3000, 8000]`, `sim_out_timeout_s >= 0.02`), vincoli di avvio `vehicle.*` (`h/CdA/ClfA/ClrA >= 0`, `Cf/Cr >= 0.85`), e controlli incrociati in `ValidateParameters()` (`beta_cut < beta_cut_full`, `sim_out_timeout_s >= max(0.02, 1.5 / rate)`, downshift target `>= 1500` RPM). |
| **ROS-6** | FIXED | `src/control_node.cpp`, `CMakeLists.txt`, `package.xml` | Nome nodo allineato a `"base_software_control"`; creazione di `/sim_out` sub e `/sim_in` pub posticipata al termine dell'inizializzazione completa; aggiunto `#include <fstream>`; rimosso blocco morto `CAR_NAME` in `CMakeLists.txt`; aggiunte dipendenze `rcl_interfaces`, `launch`, `launch_ros`, `ament_index_python` in `package.xml`. |

---

### Verifica Sperimentale Post-Fix (`sim_challenge_container`)

Eseguita su copia isolata di `Sim_challenge-Cars-4-\Sim_Challenge\base_software_control` in `/tmp/cars4_ws`:

1. **Coerenza YAML / Default C++**: tutte le **97 chiavi** di `parameters.param.yaml` e `constants.param.yaml` dichiarate in `ControlNode`, **0 discrepanze** tra YAML, `ControllerParams`, `VehicleModel` e `MpcConfig`.
2. **Compilazione rigorosa standalone**: `g++ -std=c++20 -O3 -DNDEBUG -Wall -Wextra -Wpedantic -Werror` su `lateral_mpc.cpp` e `racing_controller.cpp` → **0 warning, 0 errori**.
3. **Build completo ROS 2 Jazzy**: `colcon build` su `/tmp/cars4_ws/src/base_software_control` con `-DCMAKE_CXX_FLAGS="-Werror"` → completato con successo (`28.9 s`, exit code `0`).
4. **Regressione chiusa 500 Hz (4 scenari, 6 giri su `traj_filo5.csv` + `ilc_init_traj_filo5.csv`, `REAL_GEARBOX=1`)**:
   - `nom` (`Iz=780, grip=1.00`): giri `[108.278, 105.460, 105.462, 105.456, 105.456, 105.458]` s — **`spins=0`**, **`touch=0`**, `max_ey=0.304 m`, `max_ar=4.379°`, `rms4hz=1.173 mrad`.
   - `izb` (`Iz=700, sf=0.50, sr=0.05`): giri `[108.288, 105.470, 105.454, 105.460, 105.456, 105.462]` s — **`spins=0`**, **`touch=0`**, `max_ey=0.299 m`, `max_ar=4.249°`, `rms4hz=1.241 mrad`.
   - `izh` (`Iz=900, sf=0.70, sr=0.20`): giri `[108.292, 105.460, 105.462, 105.464, 105.466, 105.456]` s — **`spins=0`**, **`touch=0`**, `max_ey=0.309 m`, `max_ar=4.589°`, `rms4hz=1.168 mrad`.
   - `g97` (`rear_grip=0.97`): giri `[108.510, 105.638, 105.626, 105.632, 105.624, 105.636]` s — **`spins=0`**, **`touch=0`**, `max_ey=0.351 m`, `max_ar=5.047°`, `rms4hz=1.366 mrad`.

---

## 6. Revisione dei fix e A/B sul testbed (`v4.4.5`)

Ogni fix della v4.4.4 è stato confrontato con la v4.4.3 sul testbed con la pianta identificata: `traj_filo5`, `REAL_GEARBOX`, 4 scenari, con ILC iniziale e con ILC da 1.0. La v4.4.4 è altrettanto stabile (0 testacoda, 0 contatti), ma **più lenta di 0.23 s/giro** (105.22 → 105.45 s nello scenario nominale con ILC iniziale). Testando un fix alla volta:

| Fix | Effetto sul giro | Decisione v4.4.5 |
|---|---|---|
| `LON-3` lato trazione (integrale bloccato a pedale ≥ 0.999 / con taglio TC / ESP) | **−0.19 s** | **Ripristinata la condizione v4.4.3.** Il bias d'uscita è limitato a +2 m/s² (`lon_int_limit`) e validato in pista (18 giri, 0 testacoda). |
| `LON-3` lato frenata (integrale bloccato con ABS o tetti di frenata saturi) | 0 | Adottato |
| `LON-7` (carico posteriore TC calcolato a punto fisso) | **−0.06 s** | **Ripristinata la formula v4.4.3** (`a_cmd`): `tc_grip_scale` / `tc_grip_corner` sono tarati su di essa. Da rivalutare con una ritaratura del TC. |
| `MPC-1..6` | 0 (ADMM ~33 → ~56 iterazioni, < 1 ms/passo) | Adottati |
| Tutti gli altri (`PROF-*`, `LON-1,2,4,5,6,8,9`, `ROS-*`) | 0 | Adottati |

**v4.4.5 sul testbed (ILC iniziale)**: 105.222 / 105.222 / 105.218 / 105.382 s (nom / Iz700 / Iz900 / grip −3%), identici alla v4.4.3, 0 testacoda. **In pista**: secondo giro **1:45.42**. Dettagli in `PATCH_LOG.md` (v4.4.5).
