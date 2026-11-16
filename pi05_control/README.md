# RPent pi0.5-DROID Franka control

This directory contains the Unix-socket bridge used to execute RPent's
pi0.5-DROID low-level policy. It extends the complete RPent toolkit and runtime;
it does not replace RPent's planner or remove its RLinf/Franky integration.
The original RLinf configuration remains in `robots/franka/config/example.yaml`.
The DROID execution configuration is in
`robots/franka/config/pi05_droid.example.yaml` or the site-owned `robot3.yaml`.
Only one low-level execution backend may own a physical arm at a time:

- one C++ process exclusively owns the Franka FCI connection;
- the imported RoboLab torque controller runs in the libfranka callback;
- Robotiq 2F-85 communicates through the pinned Robotiq SDK in the same process;
- RPent owns the bridge session through `pi05_control.python.BridgeClient`;
- RPent's Cartesian, gripper, Flash, and VLA tools all converge on that same
  bridge command stream when this backend is selected; RLinf/Franky must not
  run concurrently against the same arm;
- external RGB and wrist RGB remain distinct views; the current station uses
  D435i external and D405 wrist cameras.

The bridge starts unclaimed. After claim, RPent sends hold heartbeats first and
does not resume tracking until a tool requests a target and both arm and gripper
confirm the initial hold. Once a session receives its first command, missing
heartbeats stop the bridge and a new process is required before motion can
resume.

## Build

```bash
cmake -S pi05_control -B build/pi05_control \
  -DPI05_WITH_FRANKA=ON \
  -DPI05_FETCH_DEPS=OFF
cmake --build build/pi05_control -j2
ctest --test-dir build/pi05_control --output-on-failure
```

This builds the imported RoboLab torque bridge and SDK-linked Robotiq driver.
`robolab_pi05_franka_bridge` is the sole RPent C++ bridge target, and
`robolab_bridge_core_test` checks its controller and protocol core. No separate
legacy libmodbus backend is built. Ruckig 0.15.3 and nlohmann-json 3.11.3 are
vendored for the imported bridge core, as is the Robotiq SDK. A real build still requires a compatible libfranka development
package. For an offline bridge/core build, use `-DPI05_WITH_FRANKA=OFF`.

## Configure

The RoboLab deployment uses `config/bridge.robolab.example.json`, imported from
the profile selected by heinrich's `robolab-pi05-rlt-rtc` launcher. The import
source and SHA-256 are recorded in that JSON and in
`vendor/robolab_bridge_src/IMPORT.md`. Its torque gains, filtering and velocity
feedforward follow that source. It retains RPent's conservative collision
thresholds rather than the remote thresholds that were not physically re-tested.
The original `config/bridge.real.example.json` remains available.

The selected RoboLab profile reuses the remote position endpoints: open `3`,
closed `227`, for the nominal `0.085` m width range. Its serial device is the
locally detected `/dev/serial/by-id/usb-FTDI_USB_TO_RS-485_DAASNELD-if00-port0`,
not the remote machine's USB adapter. `_source.gripper_endpoints` records the
import and explicitly distinguishes it from a local physical measurement.
A serial connection or matching `gPO` alone does not establish readiness:
the original driver requires `gACT=1`, `gSTA=3`, and `gFLT=0` before control.

Copy the selected example to a site-owned JSON file. Fill every
`null` calibration field, including `expected_desk_tool` with the installed
Franka Desk profile readback. Validate payload, Robotiq endpoints, collision
limits, and emergency-stop behavior before setting `hardware_verified` to
`true`. The profile is specific to the local Panda and gripper; reference
tool/payload values from the RoboLab host are not proof of local physical
acceptance. Reference
the reviewed file from `robots/franka/config/robot3.yaml`.

No automatic recovery or homing executable is shipped. After a fault, stop and
reap the bridge, use the robot control box for operator recovery, then start a
new bridge process.

## Bridge diagnostics and adapter boundary

The RPent client checks the original RoboLab command/hold ACK sequence. A
missing or mismatched ACK makes the command sequence uncertain and blocks
further control requests; stop and start a new session instead of resending.
Live runtime feedback must be ready, not stopping/stopped or faulted, and have
finite nonnegative ages of at most 50 ms for arm state and 500 ms for gripper
state. These thresholds match the original `pi05_demo.transport.Bridge`.
Startup may wait for feedback, but motion cannot use stale feedback.


Each backend launch stores stdout/stderr in an owner-only session directory
under `logs/franka_bridge/` (override with `native_control.pi05_bridge.log_dir`).
`env.control_status` reports `log_path`, `fault_log_path`, and the last
acknowledged command's measured joints, absolute joint target, gripper width,
state sequence and bridge reply. The existing C++ `--fault-log` mechanism writes
libfranka exception history only after control exits; diagnostics add no file
I/O inside its real-time callback. Concurrent stop requests share one cleanup
operation, joining the command owner before sending the final stop transaction.

Bridge state also exposes `q_reference`, `tau_command`, `tau_J_d`, and
`tau_ext_hat_filtered`. `tau_command` is the controller's current callback
output; `tau_J_d` is robot feedback for an earlier command cycle, so they need
not match sample-for-sample. The joint-position backend has no user torque
output and reports zero for `tau_command`. These fields use fixed-size queue
messages; JSON serialization happens outside the real-time callback.

Cartesian primitives stop if their normalized pose error makes no measurable
progress for `native_control.cartesian_progress_timeout_s` (default `1.0` s).
A reduction of `0.1` in the maximum of translation/tolerance and rotation/tolerance
resets that progress window. This is distinct from the total primitive timeout;
no controller gain, torque limit, payload, or motion amplitude is increased.

## RoboLab Cartesian planning

`move_delta` and `rotate_delta` reuse the unchanged C++ `CartesianController`
and `JacobianCalculator` from `heinrich-150:/home/heinrich/roboLab/src/cartesian_control`,
not the separate `robolab-pi05-rlt-rtc` bridge repository. Source hashes, the
observed source HEAD, and licensing limitations are recorded in
`vendor/robolab_cartesian/IMPORT.md`. No ROS or Zenoh runtime is required.

`robolab_cartesian_plan` seeds once from fresh joints, evaluates the original
DH Jacobian at its latched target, and integrates model-space increments until
the requested pose is reached in the model. It aligns the original terminal
frame with the observed active TCP, then compares its seed Jacobian to FCI
(maximum element mismatch `1e-5`). A mismatch rejects planning. This runtime
alignment does not update Desk, payload or saved hand-eye calibration.

The existing `native_control.cartesian_damping` (default `0.08`) and bridge
joint-step caps remain in effect; the original source's `0.05` damping and
`0.107` m tool-offset example are not silently substituted for local settings.
Per planning iteration Cartesian deltas are capped at 1 mm and 0.01 rad; total
joint displacement is bounded to 0.05 rad per joint from the seed. Planning
failure or a joint-envelope violation rejects the target before transmission.
When TCP bounds are enabled, model waypoints are also checked against the
configured workspace. This is not a collision-free or synchronized
physical-path guarantee.

RPent sends the final absolute joint goal over the same existing BridgeClient
and holds it unchanged while monitoring measured pose convergence and progress.
It does not re-seed from lagging measurements or repeatedly integrate the same
measured Cartesian error. Existing Cartesian/Jacobian helper methods remain
available, and DROID chunks and gripper tools keep their own unchanged paths.
The planner executable can be overridden with `native_control.cartesian_planner`.
Build it with the normal CMake commands above (Eigen3 is required).

Finite-difference, latched-target, workspace and recorded-pose replay tests are
offline evidence only. Holding a fixed goal does not guarantee equal physical
axis response or resolve the previous hardware tracking error. Do not weaken
the existing displacement or watchdog checks based on model convergence.

## TCP workspace selection

The local `robot3.yaml` sets `workspace.enforce_tcp_limits: false` to follow
RoboLab's control configuration, which specifies joint bounds without a TCP
XYZ/RPY box. The native Env then skips TCP range comparisons for Cartesian
command targets and model path poses, while still validating finite poses,
joint targets, primitive step sizes, progress and controller feedback.
`env.get_env_meta` reports `tcp_workspace_limits_enabled: false`. Single-arm
Flash replay uses the same switch for grounded target bounds, while preserving
its grounding and maximum-translation checks. Dual-arm bounds are unaffected.

Other site configurations default to `workspace.enforce_tcp_limits: true` and
continue to apply their `ee_pose_limit_min` / `ee_pose_limit_max` values.
Restart the Env to load a changed setting; editing YAML does not retarget or
reconfigure a running controller. DROID joint actions are unaffected by this
Cartesian workspace switch. Joint limits and collision thresholds do not
provide table or obstacle exclusion zones, and this setting makes no claim
that other protections cover every possible collision.

## FTDI serial latency (local station)

The SDK requests a 1 ms FTDI receive latency timer. Its sysfs parameter is
root-owned; membership in `dialout` grants serial access, not sysfs write access.
Install the station-specific rule and apply it to the connected adapter with:

```bash
sudo bash /home/chiangkaishek/RPent/pi05_control/scripts/setup_robotiq_latency.sh
cat /sys/class/tty/ttyUSB0/device/latency_timer
```

The readback must be `1`. The installer checks VID `0403`, PID `6015`, and serial
`DAASNELD`, installs `99-rpent-robotiq-latency.rules` in `/etc/udev/rules.d`,
reloads rules and triggers only that usb-serial port. The rule reapplies the
setting after reconnection, including when the ttyUSB index changes. It does
not change serial permissions, baud rate, controller timing, robot configuration,
or issue gripper commands. No root controller process is needed.

The timer is not an end-to-end control-loop guarantee. Measure status-request
round trips before and after the change. Do not reduce Modbus timeouts or move
serial transactions into the Franka real-time callback to mask latency.

To undo, remove `/etc/udev/rules.d/99-rpent-robotiq-latency.rules`, reload udev
rules, and restore the previous timer (this station used `16`) as root. If the
installer backed up an existing rule, restore that backup instead of deleting
an unrelated prior configuration. Changing adapters requires reviewing the
rule's identity match; do not apply it to every USB device.

## Start with a runtime robot address

`robot3.yaml` has `robot.ip: null`; pass `--robot-ip` when starting the service.
The override is process-local and never rewrites YAML. The same flag is
supported by RPent's CLI, Env server, and Dashboard. Attaching to an existing
native Env checks the requested IP against its metadata instead of retargeting
an active controller.

```bash
# Resolve the target and profile without opening hardware.
/home/chiangkaishek/RPent/robots/franka/start_native.sh \
  --robot-ip 172.16.0.40 --print-config

# Start loopback RPC disarmed; this alone does not open the hardware bridge.
/home/chiangkaishek/RPent/robots/franka/start_native.sh \
  --robot-ip 172.16.0.40 --port 8770
```

After reviewing the local hardware profile, add `--enable-motion` to enter the hardware hold
loop. This also initializes the gripper and is not a read-only probe. It does
not bypass `hardware_verified`, the configured tool checks, or live bridge
feedback validation, and it does not send a motion chunk. Change the launch
address for another robot only with a matching site profile.

`native_control.cpu` becomes `PI05_CONTROL_CPU` in the child bridge environment.
The original RoboLab helper pins only the control thread after non-real-time
workers have been created; the launcher does not pin the entire process.

## RPent integration

RPent's existing Franka runtime starts `robots.franka.env_server`, which selects
the configured execution backend. A configured `vla.model_path` (or
`--vla-model-path`) lets RPent manage the pi0.5-DROID inference process through
its existing VLA component; separate `--env-endpoint` and `--vla-endpoint`
arguments are optional deployment overrides, not required application boundaries.

The planner calls `vla_grasp` through the unchanged RPent toolkit. That tool
collects the two RGB views and joint/gripper state, invokes the low-level
pi0.5-DROID policy, and executes its chunks through the same Env/bridge as the
Cartesian and gripper tools. Model inference and the 1 kHz hardware controller
remain different internal responsibilities of this one RPent workflow.


## Remote 3090 pi0.5-DROID policy

The local station can borrow the existing HTTP inference service on SSH host
`3090`, remote loopback port `8220`. `start_vla_tunnel.sh` forwards it to local
loopback port `8220` and checks `healthz` and `vla.status` (15 actions per chunk).
It does not start, restart, or stop the remote model process. The SSH alias must
already authenticate non-interactively; local port `8220` must be available.

```bash
cd /home/chiangkaishek/RPent
robots/franka/start_vla_tunnel.sh --start
robots/franka/start_vla_tunnel.sh --status
# Terminal 1: Env RPC only, disarmed; no hardware bridge is opened.
robots/franka/start_native.sh --robot-ip 172.16.0.40 --port 8770
# Terminal 2: attach the Dashboard to the Env and remote DROID policy.
robots/franka/start_dashboard.sh --robot-ip 172.16.0.40
```

Open `http://127.0.0.1:8771/`. The Dashboard launcher uses the existing RPent
CLI with `--vla-endpoint http://127.0.0.1:8220` and does not enable motion.
The remote checkpoint path belongs to the remote process; leave local
`vla.model_path` unset. Stop the dedicated tunnel with
`robots/franka/start_vla_tunnel.sh --stop`; this does not stop the remote model.

A synthetic observation inference checks serialization, model response, and
finite `[15, 8]` actions only. It does not validate camera roles, calibration,
action semantics on hardware, or task completion. Before real execution,
confirm the actual wrist and fixed external cameras against `robot3.yaml`,
start their services, and validate fresh RGB and joint/gripper observations.
Do not substitute missing camera feeds with zeros or duplicate views. Hardware
control still requires the separate explicit motion opt-in described above.


## DROID normalized velocity adapter

The local contract `droid_normalized_joint_velocity_local_limits_v1` interprets
seven arm channels as bounded normalized joint velocities. At 15 Hz it computes
`v = clip(action, -1, 1) * min(3.0, max_velocity)` and
`q_target = clip(q_measured + v / 15, joint_lower, joint_upper)` per joint.
`3.0 rad/s` is the reference scale `0.2 rad/step * 15 Hz`. The current station
limits are 0.3 rad/s for J1–J4 and 0.4 rad/s for J5–J7, giving 0.02 and
0.0266667 rad maximum target increments. Each step reads fresh joint feedback;
it never integrates an earlier target. This changes target conversion, not the
RoboLab torque law, reference slew limiter, or physical tracking guarantee.

`native_control.droid_actions` owns `contract_id`, `frequency_hz: 15.0`, and
`execution_horizon: 8` (integer 1–8). The adapter derives velocity from the
selected bridge JSON's `max_velocity`; Cartesian `joint_delta_scale` is unchanged.
The eighth channel remains continuous gripper position: 0=open, 1=closed,
`width=(1-clip(action,0,1))*gripper_max_width`; there is no halfway threshold.

The DROID client checks status chunk length, any advertised embodiment, and
finite numeric `[1,15,8]` RPC output before returning `[15,8]`. Legacy services
advertising only chunk length remain usable, but that does not verify remote
identity or action semantics. A newly started server also advertises its DROID
embodiment. The remote server is not automatically restarted by this change.
The Env executes at most the first eight actions, discards the tail, and returns
a new observation. `vla_grasp` predicts again from that observation: 15 predicted,
at most 8 executed, with nominal 8/15 s execution plus observation/inference time.

Replay recorded real observations and actions through the exact adapter without
opening FCI or sending control commands:

```bash
.venv/bin/python -m robots.franka.droid_shadow \
  --robot-config robots/franka/config/robot3.yaml --robot-ip 172.16.0.60 \
  --observation observation.npz --actions prediction.npy \
  --prompt "pick the block" --output logs/droid_shadow/report.json
```

The NPZ must contain `main_images` (external RGB), `wrist_images` (wrist RGB),
and `states` (7 joint angles plus measured normalized gripper position).
`prediction.npy` must be finite `[15,8]`. Use a fresh output path for every run.
Replacing `--actions` with `--vla-endpoint` explicitly requests actual inference;
neither mode sends robot actions. Reported targets all use the same recorded
joint state, so they are a mapping check, not a simulated or validated trajectory.
Offline tests and shadow mapping must precede separately authorized physical
validation. RPC readiness alone does not verify the checkpoint's action semantics.


## Calibration gripper helper

`pi05_gripper_tool` builds from the existing RoboLab diagnostic endpoint and
Robotiq SDK adapter when `PI05_WITH_FRANKA=ON`. It owns only the gripper serial
port; it does not start the arm bridge or a libfranka control loop. The fixed-board
collector uses its JSON-line status/move/stop protocol to close once and monitor
closure while waiting for manual touches. The endpoint requires fresh ready
feedback before movement and stops on its 250 ms command watchdog or client exit.
The diagnostic endpoint now supports bounded, watchdog-protected activation for
calibration startup. It requires fresh fault-free feedback and never resets a
hardware fault; an already-ready gripper is preserved. Fault recovery remains
unexposed. See
[the touch calibration guide](../calibration_tools/D435I_TOUCH_CALIBRATION.md).
