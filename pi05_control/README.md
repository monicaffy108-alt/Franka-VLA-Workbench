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

The bridge starts unclaimed. NativeBackend claims `execution_mode: tasks`,
requests one initial hold, and submits each goal, home, or DROID block once.
C++ owns block timing, measured-state target conversion, settling, progress and
execution deadlines, and final arm/gripper hold. `task.sequence` identifies the
request; `task.status` is `running`, `holding`, `succeeded`, `cancelled`, or `failed`.
A cancelled task permits another task only after both arm and gripper are held.
Controller faults stop the session irreversibly; explicit re-enable starts a new
bridge. The legacy `stream` protocol remains for external RoboLab clients only;
RPent never falls back to it if the bridge lacks `task_control_version: 1`.

Health is separate from motion. NativeBackend reads status at 10 Hz and sends
owner heartbeats at 5 Hz, without repeating goals or holds. Only external,
owner-authenticated, monotonically sequenced heartbeats renew the C++ lease;
state reads, accepted tasks, and control callbacks never renew it. The bridge
JSON's `session_timeout_s` defaults to 1 second (supported range 0.6–5 seconds).
Loss of this lease **stops**, rather than indefinitely holding or re-arming.
`command_timeout_s` still rejects stale queued requests; it is not task duration.

Each remote RPent motion RPC acquires a separate task-owner lease. The caller
renews it every 0.4 seconds; the native server stops if it expires after 2 seconds,
even while its own bridge-health thread is alive. Heartbeats and cancellation
bypass the motion RPC lock, but only the matching owner may renew/cancel.
Normal completion releases the remote lease after C++ confirms hold; the enabled
local backend then owns idle hold. Faulted leases cannot be revived by delayed
heartbeats. A lost task ACK is ambiguous: stop/restart, never blindly retry.
Operator Dashboard homing uses this same remote lease. Local Quest targets are
bounded, replaceable 0.2-second tasks; no new target means C++ transitions to hold.

These changes remove Python action timing from the execution loop; they do not
establish a hardware communication-fault fix. RT scheduling, FCI networking,
payload calibration, and operator-controlled validation remain required.

## Build

```bash
cmake -S pi05_control -B build/pi05_control \
  -DPI05_WITH_FRANKA=ON \
  -DPI05_FETCH_DEPS=OFF
cmake --build build/pi05_control -j2
ctest --test-dir build/pi05_control --output-on-failure
```

Verify the exact executable selected by the station YAML before enabling motion:

```bash
.venv/bin/python -m robots.franka.native_server \
  --robot-config robots/franka/config/robot3.yaml \
  --robot-ip 172.16.0.60 --check-bridge
```

This runs the binary's offline `--capabilities` query without opening a socket,
FCI connection, or gripper. It must report `task_control_version: 1` and, for
hardware configurations, `hardware_backend: true`. `start_all.sh` performs this
check before starting components. Building a different directory does not update
the executable configured in the YAML. Its health probe accepts native task
execution, not the legacy 100 Hz command-refresh contract.

This builds the imported RoboLab torque bridge and SDK-linked Robotiq driver.
`robolab_pi05_franka_bridge` is the sole RPent C++ bridge target, and
`robolab_bridge_core_test` checks its controller and protocol core. No separate
legacy libmodbus backend is built. Ruckig 0.15.3 and nlohmann-json 3.11.3 are
vendored for the imported bridge core, as is the Robotiq SDK. A real build still requires a compatible libfranka development
package. For an offline bridge/core build, use `-DPI05_WITH_FRANKA=OFF`.

## Real-time authorization and priorities

Authorization follows RoboLab: an administrator prepares kernel network threads
with a separate sudo script, then the ordinary operator starts the Bridge.
**Do not grant capabilities to the Bridge or run the whole launcher as root.**
The requested priority remains maximum `SCHED_FIFO` (normally 99), unlike the
upstream station's FIFO 50 network experiment.

The normal entry point integrates preparation:

```bash
robots/franka/start_all.sh --enable-motion
```

It checks realtime limits and the configured Bridge, then checks network
priorities before starting new components. If preparation is missing, it invokes
only `fix_fci_network_priority.py --apply` through sudo, forwarding the actual
robot IP and configured Bridge path, and verifies readiness again. Sudo may
prompt in an interactive terminal; without an interactive stdin it uses `sudo -n`
and fails promptly if credentials are unavailable. A denied setup or failed
verification stops startup. No sudo call occurs for disarmed startup, `--status`,
`--stop`, an already-enabled compatible Env, or already-ready network settings.
An existing disarmed Env still receives the preparation check before enabling.
Run the launcher as the ordinary operator, never with sudo; the helper retains
its active-control lock and refuses to modify an existing control session.

For manual preparation, stop existing control sessions and inspect first without sudo:

```bash
/usr/bin/python3 robots/franka/fix_fci_network_priority.py --robot-ip 172.16.0.60
sudo /usr/bin/python3 robots/franka/fix_fci_network_priority.py --robot-ip 172.16.0.60 --apply
```

Use the actual robot IP. For a non-default binary pass `--bridge /absolute/path`.
The helper uses the Bridge's read-only `--network-status` discovery. When called
with sudo it drops to the invoking user's UID/GID before executing that binary,
then independently validates the route, NIC IRQs and kernel-thread identities
before privileged scheduler operations. It sets the NIC IRQ threads (when
present) and corresponding `ksoftirqd` threads, reads back their priorities, and
saves original settings under a root-owned `/var/backups/rpent-fci-priority-*`
directory. An already-prepared setup is a no-op; partial failures roll back.
Unknown scheduling states are refused instead of overwritten.

Then launch normally, with the existing explicit motion opt-in. The launcher
checks/prepares network readiness before starting components when motion is requested.
The Bridge always verifies it again before opening FCI. Missing preparation
causes the launcher to request sudo setup; the Bridge **never changes kernel network
priorities**, including on exit. The common root-owned
`/run/lock/rpent-fci-network.lock` prevents preparation/rollback during control.
Older running bridges are also rejected by the helper. Never use the original
station's helper simultaneously: it uses a different lock.

The control thread still requires the operator's PAM/limits authorization
(`rtprio >= 99`, appropriate memlock, `nice=0`). It sets and verifies its own
maximum FIFO priority before realtime preflight and control; ordinary workers
are created before promotion. Cameras, Python, gripper, and the Unix JSON
listener are not promoted. `priority` (nice) and `rtprio` are different PAM keys;
do not set ordinary `priority` to 99. The helper does not rewrite PAM settings.

### Restore priorities automatically after reboot

Install the reviewed helper and a systemd oneshot service once:

```bash
sudo /usr/bin/python3 /home/chiangkaishek/RPent/robots/franka/install_network_priority_service.py \
  --robot-ip 172.16.0.60
```

The installer copies the standalone helper to root-owned
`/usr/local/libexec/rpent-fci-network.py`, writes the robot IP to
`/etc/rpent/fci-network.json`, and enables `rpent-fci-network.service` for future
boots. It does **not** start the service, change current priorities, or start
robot control. The boot service never executes source from a user-writable
checkout or a workspace Bridge binary. Reinstall explicitly after helper updates
or a robot-IP change; ordinary repository edits do not alter installed root code.

After the network-online target, the service waits up to 60 seconds for the
actual route, NIC IRQ placement, and kernel threads. It discovers new PIDs on
each boot and uses the existing lock, validation, backup and rollback rules to
prepare FIFO 99. Permission/configuration failures leave the service failed and
the Bridge still refuses unprepared networking. It is not a recurring watchdog:
it does not reapply during control or react automatically to later IRQ migration.
Existing current priorities are unchanged by installation. For an unprepared
current boot, stop control and use the existing sudo `--apply` command.

Check after reboot:

```bash
systemctl status rpent-fci-network.service
journalctl -b -u rpent-fci-network.service
```

The kernel resets scheduling on reboot; persistence is provided by this automatic
reapplication. Readiness still requires the Bridge's live checks, not merely an
`active (exited)` unit status. The service never enables motion. A robot service
started independently at boot must be ordered after this preparation service;
otherwise its normal fail-closed network checks may reject startup.

To stop future reapplication, run
`sudo systemctl disable rpent-fci-network.service`. This does not lower current
priorities. Then, with control stopped, explicitly roll back using the backup
from the **current boot**:


```bash
sudo /usr/bin/python3 robots/franka/fix_fci_network_priority.py \
  --rollback /var/backups/rpent-fci-priority-<actual-backup-directory>
```

Rollback validates the boot, thread identity, and current scheduling before
restoring. It refuses to overwrite subsequent operator changes. If an earlier
manual `setcap` grant exists, an administrator should remove it with
`sudo setcap -r /absolute/path/to/robolab_pi05_franka_bridge` (check `getcap` first).
No capability grant is performed. Only the dedicated preparation helper is invoked with sudo, and only when explicitly enabling motion requires it.

No IRQ affinity, governor, driver, or RPS configuration is rewritten. Each IRQ
must have one effective CPU and RPS must be disabled on the dedicated NIC;
prevent IRQ migration during a session. Highest priority does not guarantee
communication reliability; verify on hardware under reviewed load conditions.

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

State replies include `q`, `dq` (rad/s), `q_reference`, and the hold components
`holding`, `arm_held`, `grip_hold`, `grip_stop_epoch`, `grip_stop_ack`, and
`applied_sequence`. The reported `hold_ready` is the conjunction of those sampled
hold flags and `grip_stop_ack >= grip_stop_epoch`. For the RoboLab torque
controller, arm hold readiness also requires every measured joint speed to be
at most 0.01 rad/s in magnitude. These cross-thread flags and the queued joint
sample are not a single atomic snapshot; retain `state_sequence` and feedback
age when diagnosing transient changes. The Env fault record preserves these
fields before cleanup. This instrumentation does not enable control or change
hold, timeout, or safety thresholds.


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
Per planning iteration Cartesian deltas are capped at 1 mm and 0.01 rad.
The controller applies its per-iteration joint-step caps and absolute joint
limits; the adapter does not impose a cumulative joint-distance cap from the
planning seed. Invalid planner output and non-convergence reject the target
before transmission. Runtime faults and stale feedback still stop the bridge.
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

For the native backend, `native_control.droid_actions` selects
`droid_measured_anchor_binary_gripper_v4` at 15 Hz. This is an RPent
execution adaptation for the official DROID policy, not the RoboLab Stage-1
0.05-rad training codec. DROID decoding remains `delta_q=0.2*clip(action,-1,1)`.
Each new policy row samples the current measured joints and forms
`raw_target = measured_q + delta_q` once. Neither a previous target nor the
chunk's initial measurement is reused as the next row's anchor. The existing
`min(reference_lead_rad,max_tracking_error)` lead bound still applies;
`reference_lead_rad` defaults to 0.05 rad and must be in (0, 0.05]. Targets
outside the configured joint limits are still rejected. Between rows, feedback
may tighten the existing target bound, but must not reapply the row's delta.
Zero joint actions target that step's measured position, not an old residual;
they are not an immediate stop command. This is DROID measured anchoring with
local protections, not an exact replica of its original controller dynamics.

One `vla_grasp` owns the lease across observation, inference and all blocks.
Normal block completion holds the arm reference without stopping the gripper.
Each row in the next block samples fresh measured joints, independently of the
previous block's reference. Final completion, cancellation or faults stop
arm/gripper motion and clear reference ownership; separate primitive calls
cannot inherit it. Python checks cancellation
after inference as well as before it. The independent policy wait deadline is
`policy_wait_timeout_s` (default 5 s, allowed (0, 30]); camera/observation latency
counts toward it. Owner heartbeats do not extend this deadline. A late prediction
cannot resume expired motion. Failure is fail-closed, not an automatic retry.
The C++ block-end deadline also operates if the Python owner hangs.

The DROID gripper action is binary: values greater than 0.5 request closed,
otherwise open. Measured gripper observations stay continuous (0=open, 1=closed).
Repeated identical targets do not produce new gripper commands. Predictions
alternating across 0.5 can still change targets; no unvalidated hysteresis is
silently applied. Neither a completed block nor a closed command proves grasp
success. Existing controller gains, velocity feedforward, slew/torque bounds,
collision limits and Robotiq force settings remain unchanged.

`execution_horizon` defaults to 8 (integer 1–15), matching the OpenPI
DROID example's `open_loop_horizon`. The model still predicts 15 actions;
the default executes only the first 8, discards the remaining 7, and re-observes
before predicting again. Eight actions take approximately 0.53 s at 15 Hz,
plus settling, observation and inference. `vla_grasp(max_chunks=8)` keeps its current default
(range 1–20). This version remains synchronous; it does not add asynchronous RTC
or a queue that repeats stale actions. Reports retain the last-step summary and add `execution.policy_trace`:
one record per attempted policy row, including monotonic time, raw action,
measured joints/velocities, decoded delta, unbounded and bounded targets, the
low-level reference immediately before that row, and per-joint limiting/rejection
flags. The trace has its own task sequence and retains the last policy block
through final hold. `dropped_total` reports diagnostic queue overflow;
telemetry loss does not gate motion. The RT callback only pushes fixed-size
records; the server serializes them outside the RT loop. These policy-rate
samples are not a full 1 kHz tracking trace or the final settled measurement.

Rebuild the configured bridge, then restart Native Env and RPent/Dashboard while
idle to activate this contract. Old bridge/Env contracts are rejected; the launcher
will not reuse them as compatible. This is an intentional breaking action-contract
change; custom configurations naming v2 or v3 must be explicitly updated. Do not change
the underlying bridge calibration to match a policy codec. No model-server reload
is needed. Offline tests do not validate real grasp performance or establish safe
physical settings; first validate saved observations/actions and operator-supervised
small motions in a clear workspace.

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
