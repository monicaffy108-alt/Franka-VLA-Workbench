# Standalone Dual Franka + Dual GELLO Teleoperation

This directory is a standalone, ROS-free controller for two vertically mounted
Franka Panda arms, two Franka Hands, and two GELLO leaders. It does not import
RPent or RLinf and it does not launch or connect to the existing RPent bridge.

## MuJoCo collision monitoring during hardware teleoperation

`start.sh` starts independent FIFO50 collision-computation and display processes
before the two existing arm daemons. Install the `[simulation]` Python extra for
this hardware entry point as well; the offline runtime already includes it.
The monitor checks measured Panda/Hand
poses against the other arm and the table/mounting scene; **same-arm collisions
are excluded**. The default 45 mm geometric margin is configurable in
`config/collision.json` or with `--collision-margin-mm`. Use
`--collision-headless` to keep checks without a window.

Checks are driven by new state snapshots, following FR3 Duo's event-driven
monitoring and 0.5 s feedback timeout. A violation or missing feedback invokes
the existing paired HOLD and leaves teleoperation paused. Clear feedback does
not resume motion automatically; Enter still requires each leader joint to be
within 30 degrees. Home/Hand opening and quit-home paths are also monitored.
The C++ daemons, hardware collision thresholds and FIFO99 control/receive
settings are unchanged. Monitoring is assigned outside those CPUs and their
SMT siblings. Compute and display also use different physical cores, both at
FIFO50. If a second eligible core is unavailable, use `--collision-headless`.
Model/FIFO/display startup failures occur before arm startup.

Collision snapshot timestamps use each state request's start time minus the
daemon-reported age. This conservative estimate includes transport and pairing
delays; later publication never makes a sample younger. Both teleop entry points
route console prints and logging through a bounded output queue, so a blocked
terminal cannot stop HOLD heartbeats. Full queues drop diagnostic output and
report the drop count when output resumes; they do not block robot control.
The monitoring/display loops use the same bounded output path, including error
tracebacks, with an ordinary-priority log writer rather than inherited FIFO50.
An unsent collision result is retained ahead of the latest result and retried
even without new snapshots. Invalid feedback pauses the coordinator instead of
escaping the parser and stopping the session. Startup cancellation and partial
resource setup close the owned monitor processes, sockets and logs.

This version checks current measured geometry, not predicted stopping paths.
Existing HOLD may continue toward its frozen reference; 45 mm is not a validated
braking distance. Cameras, mounts attached to the wrist and held objects are not
modeled. Confirm the modeled base spacing and table pose against the real setup.
Use the full `start.sh` entry point: invoking the coordinator directly does not
create monitoring. The separate simulation-only `start_mujoco.sh` is unchanged.
See [configuration, behavior and diagnostics](docs/COLLISION_MONITOR_ZH.md).

## Runtime architecture

Run one `dual_franka_arm_daemon` per Panda. Each process exclusively owns one
FCI connection and one Franka Hand connection. A Python coordinator reads the
two GELLO serial devices, sends paired commands to both daemons, and applies a
cross-arm fault interlock.

The 1 kHz loop is C++ only. Python normally sends fresh paired targets at 100 Hz;
the daemon advances its reference every libfranka callback using the same
bounded joint-space torque-following structure as RoboLab. No Python, JSON,
socket, allocation, gripper call, log formatting or disk I/O runs inside the RT callback.
The optional callback history writes only preallocated memory there.

Franka Hand feedback publication runs separately from command dispatch, so a
blocking `stop()` acknowledgement does not prevent fresh reader samples from
reaching the coordinator. `gripper_age_s` uses the reader's original timestamp;
publishing cached feedback never resets its age. The 0.5 s feedback expiry still
stops both arms when actual samples stop arriving. Stale-feedback errors include
the sample age, the configured limit, and `gripper_dispatch_age_s` (time since
the intent dispatcher last completed a cycle). Dispatcher age is diagnostic only;
blocking Hand action and stop timings are recorded separately in daemon logs.

Franka Hand target updates only publish the latest requested width. A separate
scheduler wakes on intent changes, action completion, HOLD, shutdown and reader
failure, with a 10 ms periodic fallback. The 1 mm command deadband is measured
against the last dispatched target. The blocking move/grasp executor runs
independently; it never sends a new motion operation before the old operation
and any pending stop have completed.

Same-direction extensions are coalesced until the current action finishes.
For a retracted move endpoint, `hand.retarget_tolerance` (default 0.002 m)
permits the old action to finish only if the endpoint retreat is within that
budget and the new target is still ahead of the measured position. The estimated
position uncertainty `hand.speed * feedback_age` must fit within the budget and
be smaller than the distance to the new target. This uses configured speed as
an estimate, not a guaranteed physical bound. A permitted retreat is latched for
that exact latest intent, so the action may pass it on the way to its original
endpoint; any changed intent is evaluated again. The budget is always relative
to the active endpoint and cannot accumulate across many target updates.

This intentionally allows up to the configured endpoint discrepancy while
finishing an action. It is a tracking tradeoff, not a guaranteed physical overrun
limit and not a takeover gate. Setting `retarget_tolerance` to 0 disables this
optimization. True reversals, larger retreats, unreliable feedback when a new
retreat is evaluated, or move/grasp mode changes still cancel the old action.
HOLD, shutdown and fault cancellation always take priority.

Selected actions can be withdrawn before their executor commits to calling the
device API; an updated queued target is replaced without moving to its old
endpoint. Once the API has been entered, cancellation still requires a device
stop and the old action's return. `stop` logs distinguish `action_returned` from
`awaiting_return`. New target heartbeats cannot trigger immediate retries of an
acknowledged stop, and a returned action is not stopped again while awaiting
local bookkeeping. The 10 ms retry fallback is retained while the call has not
returned: the public Hand API does not expose actual wire-send order, so removing
all retries could leave a move that started after the stop running. Updates
received during cancellation remain available as the latest intent.

HOLD heartbeats do not create new stop tasks. `hold_ready` requires both the stop
acknowledgement and completion of the old action; resuming forces a fresh target
dispatch. With grasp mode enabled, requests at or below
`hand.close_width + hand.command_deadband` are normalized to `hand.close_width`.
With the supplied settings, 0–1 mm means the same closed grasp target; small
positive readings near zero cannot switch back to move mode. Requests above
that region enter move mode, even if the change from the last requested width
is below the deadband. Closed heartbeats do not repeat grasp. A false grasp result is
logged without an implicit fallback move; a later opening or HOLD/resume can
initiate another action. Unexpected command/network exceptions still fault the
backend. Speed, force, and grasp tolerances come from each arm's Hand configuration.

The feedback reader waits for device updates without an additional 50 ms sleep.
Daemon logs record each action's target-to-start delay, device-call duration,
completion-bookkeeping wait, result and feedback width/age, plus each stop's
reason, count, duration and acknowledgement. `stop_acknowledged` means a local
stop succeeded; only `locally_aborted` confirms that the operation reported
`Command aborted!` after that stop. A successful stop never suppresses
`Command failed!` or a network exception. These timings
include host scheduling and blocking Hand operations; the 10 ms fallback interval
is not a guaranteed device response time. Consecutive same-direction actions may
still pause between blocking moves and require hardware evaluation.

### Joint boundary slowdown

The supplied left/right/example arm configurations enable
`control.boundary_margin_rad: 0.05`. This reserves an inner stop point 0.05 rad
(about 2.9 degrees) inside each configured physical joint limit. Zero disables
this adaptation and retains the original RoboLab torque-controller behavior.
The margin is a standalone commissioning choice, **not** a RoboLab default.

The local RoboLab `cpp/bridge/robolab_motion.hpp` supplies the absolute-target,
IIR, per-callback reference step and torque-PD structure. It does not implement
this boundary slowdown. The standalone adaptation uses each axis's existing
`max_acceleration` as the nominal braking parameter `a`. For remaining distance
`d` to the inner stop, the outward speed envelope is `sqrt(2*a*max(d, 0))`:

- Clip the pursuit target to the inner stop interval. Bound positive and negative
  reference steps separately, using the nearer of measured and reference
  positions to the respective boundary. Ordinary cruise/home speed caps still
  apply; inward travel is not trapped by a nearby outer boundary.
- Cap velocity feedforward after its existing acceleration ramp so a retained
  outward feedforward cannot continue driving after stopping room shrinks.
- Bound the combined PD position-error/feedforward drive. Expressing PD as
  `kd * (effective_desired_velocity - measured_velocity)` allows the same
  directional envelope to limit that effective desired velocity. This prevents
  accumulated reference error from defeating the slowdown; it can engage earlier
  than the reference-step cap when tracking error is large. The envelope grows
  continuously with distance (no new fixed global PD velocity cap). Torque
  saturation remains the final limit. Home/HOLD/stop retain their existing
  feedforward behavior and also use this directional torque bound.

At 0.5 rad/s and 1 rad/s², the reference speed starts decreasing about 0.125 rad
before the inner stop, or 0.175 rad (about 10 degrees) before the physical bound.
For J7's configured upper bound 2.8973 rad, the inner target stop is 2.8473 rad.
An arm already inside the reserved margin keeps its existing reference on
startup/HOLD; active motion slews inward rather than resetting the reference.
Configured home targets must lie within the inner stop interval; the supplied
home poses do. No new takeover rejection is introduced. Joint gains, collision thresholds,
load settings and the 30-degree takeover condition are independent of this feature.

The braking acceleration is a planning parameter, not a guaranteed physical
Panda deceleration. The 0.05 rad margin accommodates some tracking overshoot;
software torque bounds cannot guarantee position containment under every payload,
external force, saturation or communication failure. Tests cover upper/lower
approaches, reversal, stored reference errors, and simplified inertia plants
with feedback delay (1 ms for the lowest-inertia plant; up to 4 ms for the
larger-inertia plants whose unchanged PD loop supports that delay). They do not
certify real-arm stopping distance. Commission
at moderate motion near boundaries and inspect the saved callback history.
The existing Python MuJoCo position-actuator preview is not the C++ torque
controller and does not validate this boundary adaptation.

### Arm communication diagnostics

Each daemon emits `control session summary` when its control thread exits,
including normal keyboard shutdown. `max_callback_gap_s` uses the period
reported by libfranka; `max_host_callback_gap_s` measures host callback-entry
intervals, while `max_callback_work_s` measures time spent inside the callback.
The callback only updates timestamps/counters; formatting and log writes happen
outside it. Mock mode does not measure real FCI communication or host callback timing.

On a libfranka `ControlException`, `control exception records` preserves the
exception's recent robot timestamps, raw success rates, modes/errors, joint
positions/velocities and associated torque commands (the constructor's default
buffer holds up to 50 records). Robot timestamps are not host monotonic timestamps.
The raw success rate describes the last 100 control commands and becomes zero
outside active control. A normal session summary contains the last callback's
rate, not a session average. `control_exception_mono_s` records when the exception
reaches this application, after libfranka's internal error handling; it is not
the exact instant the robot triggered reflex. These records locate symptoms but
cannot alone distinguish host scheduling delays from physical network loss.

`start.sh` additionally enables bounded diagnostic histories by default:

- `left.timing.jsonl` / `right.timing.jsonl`: the last 4096 callbacks per arm
  (about 4 seconds at 1 kHz). Each entry pairs host `CLOCK_MONOTONIC` entry/exit
  timestamps with robot time, reported period, raw success rate, CPU and command,
  pair and Hand sequence numbers. Schema 2 also saves measured `q`/`dq`, raw
  `q_target`, `q_reference`, `dq_reference`, `dq_feedforward`, and `tau_command`,
  with joint bounds, margin, gains and speed/acceleration settings in metadata.
  Metadata includes the PID, control TID, mode
  mapping, total/retained sample counts and whether the run used mock hardware.
  `exit_mono_s` precedes the final ring write; the existing maximum callback-work
  measurement also includes that write. The fixed ring is allocated before
  control starts and serialized by the ordinary-priority joining thread after
  control exits. A SIGKILL/crash can prevent export. Direct daemon users opt in
  with `--timing-log FILE` (the file is truncated at startup).
- `host.jsonl`: a baseline and the last 240 host samples at 250 ms intervals.
  It records thread IDs/names, CPU/scheduling policy, `/proc/.../schedstat`,
  wait channel, NIC counters, IRQ/softirq counts, softnet counters and CPU pressure.
  Sampling runs in the launcher, outside both control processes. Each sample has
  begin/end monotonic timestamps because the proc reads are not simultaneous.
  Missing fields are `null`, not zero. `schedstat` fields are CPU runtime (ns),
  runqueue wait (ns), and timeslices; when metadata `sched_schedstats` is `0`,
  zero wait counters do **not** establish absence of scheduling delay. The probe
  does not enable this system-wide setting.

For exact kernel scheduling/IRQ timing, opt in before a diagnostic run:

```bash
/home/chiangkaishek/RPent/standalone/dual_franka_gello/start.sh \
  --trace-kernel --stop-after-s 60
```

The launcher requests `sudo` credentials before starting either daemon. Only a
small tracing helper runs privileged; robot control and the coordinator retain
normal user identity. It creates a uniquely named ftrace **instance**, uses the
`mono` clock and a 2048 KiB overwrite buffer per CPU, and records scheduling
switches, control-thread wakeups, NIC MSI IRQs, network softirqs and available
net-device tracepoints filtered to the discovered FCI interfaces. All CPUs are
included so wakeups on other CPUs are visible. No packet payload is recorded;
net-device events are not a per-robot UDP sequence capture and cannot by
themselves prove packets reached the robot.

`kernel.trace` and `kernel.metadata.json` are saved in the same session directory.
The launcher requests a freeze when it observes a child exit or enters cleanup;
it does not wait for trace export before stopping its owned arm processes. EOF
on the helper's input also triggers export if the launcher dies. The helper
removes only its own trace instance; killing the privileged helper with SIGKILL
can prevent that cleanup (its instance name is saved at startup). It never changes
the global tracer, IRQ
routing, scheduler priorities or network settings. Explicitly requested kernel
tracing must initialize successfully before hardware startup. Missing optional
tracepoints are listed in metadata; missing required scheduler events or rejected
filters fail startup. Export errors/nonzero helper exits are reported there.

Kernel tracing has additional overhead. Its history duration depends on event
volume, not a fixed number of seconds; per-CPU overrun statistics are exported.
The freeze is a host observation after failure/exit, not the exact robot reflex
instant. Compare callback host intervals with `sched_wakeup`/`sched_switch`,
IRQ/network events, and the existing Hand action timestamps. Host counters alone
cannot resolve a millisecond-scale stall. A comparative run with
`--no-diagnostics` and without `--trace-kernel` disables the added histories;
existing daemon/Hand diagnostics remain enabled. No control gains, collision
thresholds, timeouts or load parameters are changed by these switches.

### Hand grasp force and width tolerance

The shipped arm configs request **20 N** with `grasp()`; this is commanded force,
not measured force. RoboLab's `responsive_recording` profile uses Robotiq force
register value **64** (an integer in 0–255), not 64 N. Its worker sends that value
to `Robotiq2FGripper::move()`. The two 5 mm epsilon fields in that profile are
validated by its config parser but not used by its Robotiq worker. There is no
verified force conversion to Franka Hand in that code; do not copy 64 as newtons.

For unknown-width objects, these Hand configs use `close_width=0`,
`epsilon_inner=0.005 m`, and `epsilon_outer=0.08 m`. This is a Hand-specific
adaptation of closing toward an object, **not** RoboLab's numeric tolerance.
libfranka's width criterion is
`target - epsilon_inner < actual_width < target + epsilon_outer`; thus a
24.3 mm object can satisfy it rather than being rejected by a 5 mm outer bound.
The upper bound is strict: objects at the 80 mm maximum are not covered.
This broad tolerance does not identify an object or prove secure retention;
check the actual grasp result/feedback, including empty closures, before lifting.
For known-size objects, use an appropriate target width and narrower tolerances.

An unsuccessful grasp is logged and is not automatically retried while the
leader stays closed. Open and close the leader again for an intentional retry.
Config changes require restarting the daemons; they do not alter a running
session. Force remains 20 N until object-appropriate testing justifies an
increase. Arm collision thresholds are independent and unchanged.

### Hand timing probes

Timing probes are enabled in the real Hand backend. Each daemon writes its own
`left.log` or `right.log` in the launcher's printed `/tmp/dual-franka-gello-*`
directory. `Franka Hand dispatch` is emitted before entering a blocking action;
`Franka Hand action` is emitted after its result is classified. A withdrawn
queued dispatch instead ends with `Franka Hand withdrawn ... before_api=1`.
`stop_begin` and `stop` similarly bracket a stop attempt, including exceptions. An unfinished
pair identifies an operation that has not yet returned/classified; it is not by
itself proof of a network fault. These Hand probes run outside the arm's 1 kHz callback.

All `*_mono_s` values are host monotonic timestamps in seconds, printed to six
decimal places. Correlate an action using `generation`, its latest intent using
`request_generation`, and a stop attempt using `count`. Generation numbers are
local to each daemon and restart at process startup. Stop generation 0 means no
active action. `speed_m_s` records the effective speed for the action;
`deferred_retractions` counts changed intents accepted by the bounded retreat
policy during that action. The useful stages in an action line are:

- `intent_mono_s`: the latest changed/normalized intent received by the Hand
  backend, after the producer mutex is acquired. This is not the original GELLO
  sample or Python/socket send time. Intermediate targets may be coalesced.
- `selected_mono_s`: the scheduler selects this intent for execution.
  `intent_to_selected_s` includes polling and any wait for the previous action
  or cancellation; it measures the selected intent, not discarded older intents.
- `api_enter_mono_s`: the executor timestamp immediately before calling
  `move/grasp`. `selected_to_api_s` measures executor scheduling and dispatch
  logging; `target_to_start_s` is the sum of these first two waits.
- `api_return_mono_s`: the call returns or throws. `duration_s` is the blocking
  API duration, excluding completion bookkeeping.
- `classified_mono_s`: result classification is finished.
  `completion_wait_s` includes waiting for the stop ACK mutex, the command mutex
  and result classification after API return.
- `first_motion_mono_s`: first received feedback during this action showing at
  least 0.1 mm displacement from `baseline_width` toward the action target.
  `api_to_first_motion_s` is the observed delay from API entry. This is a
  diagnostic observation threshold, not a target deadband or takeover gate.
  `motion_observed=0`, timestamp 0 and delay -1 mean no such observation before
  API return; they never mean zero motion latency. The timestamp includes feedback
  transport and host scheduling and cannot establish the exact physical onset
  or prove this action caused the movement. `baseline_age_s` exposes baseline age.
- `feedback_samples`, `max_feedback_read_wait_s` and `max_feedback_gap_s` show
  how many samples were observed and the largest blocking read and arrival gap
  during the action. With no samples, the maxima remain 0 (not evidence of zero
  feedback latency).

For stop attempts, `cancel_requested_mono_s` records the first pending local
cancel/hold/shutdown intent (or scheduler detection for faults).
`cancel_to_stop_api_s` ends at `api_enter_mono_s`. Retries retain the initial
cancellation timestamp, so their wait includes earlier stop attempts.
`api_return_mono_s` and `duration_s` cover the stop API call itself.
`acknowledged` and `exception` describe its outcome.

These probes do **not** measure the internal libfranka TCP mutex wait, actual
packet send timestamp or device-side processing separately. Those all remain
inside API duration; do not label a long API call as pure mechanical motion or
network delay. The installed libfranka library is unchanged.

### Hand speed experiments

`start.sh --hand-speed M_PER_S` overrides the move/grasp speed of both real Hands
for that run only. The daemon also accepts `--hand-speed` directly when testing
one side. Without the option, each arm uses its JSON `hand.speed` (currently
0.08 m/s); the launcher does not rewrite configuration files. Speed is logged at
startup and on every completed real Hand action. Force and grasp tolerances are
independent and remain in the arm configuration.

```bash
# Baseline: same speed as the supplied configuration, with a timed pause.
/home/chiangkaishek/RPent/standalone/dual_franka_gello/start.sh --hand-speed 0.08 --stop-after-s 60
# A slower comparison run, keeping the same stop and tracking policy.
/home/chiangkaishek/RPent/standalone/dual_franka_gello/start.sh --hand-speed 0.06 --stop-after-s 60
```

The override must be finite and positive. This parser check does not establish
that a particular speed is supported by the connected Hand; use its supported
range. The option affects both move and grasp; it does not change arm joint
speeds. It is not offered for MuJoCo's position-actuated fingers, which do not
simulate the Hand's blocking motion/network timing. Compare actions of similar
travel and mode, and separate `api_to_first_motion_s` from `duration_s`; increasing
speed cannot be assumed to remove startup or feedback latency.

### FCI receive-thread scheduling

The supplied left/right arm configurations use FIFO priority **99** for their
real-time control threads, pinned to CPU4/CPU6. The launcher does not promote
socket, logging, Python coordination, or Hand workers to FIFO99.

Before starting either real daemon, `start.sh` verifies the receive-side kernel
threads for **both robot IP routes**. It discovers the NIC's current effective
IRQ CPU, checks the corresponding `ksoftirqd/<cpu>` and any existing IRQ threads,
and prepares FIFO99 with sudo only when needed. A shared NIC is prepared once.
RPS must be disabled and each IRQ must have one effective CPU. No IRQ affinity,
network offload, robot gains, or collision thresholds are changed.

This uses the repository's OS-only administrative helper
`robots/franka/fix_fci_network_priority.py --local-discovery`; it never executes
or connects to a bridge, RPent runtime, ROS, or a robot. The helper saves original
scheduling in a root-owned `/var/backups/rpent-fci-priority-*` directory and
refuses changes while a real bridge or standalone daemon is running. The
launcher holds the shared administrative lock through child cleanup, then
releases it without undoing network priority. After reboot, the next `start.sh`
prepares the newly discovered threads again; this does not install a boot service.
Failed authentication, discovery, or verification prevents arm startup.
`--dry-run` and MuJoCo startup do not perform these privileged operations.
Directly launching the C++ daemon bypasses this launcher preflight.

Read-only verification (does not connect to the robot):

```bash
/usr/bin/python3 /home/chiangkaishek/RPent/robots/franka/fix_fci_network_priority.py --local-discovery --robot-ip 172.16.0.10 --check
/usr/bin/python3 /home/chiangkaishek/RPent/robots/franka/fix_fci_network_priority.py --local-discovery --robot-ip 172.16.0.30 --check
```

### Timed debugging sessions

Use an optional duration in seconds with either launcher:

```bash
/home/chiangkaishek/RPent/standalone/dual_franka_gello/start.sh --stop-after-s 60
/home/chiangkaishek/RPent/standalone/dual_franka_gello/start_mujoco.sh --stop-after-s 60
```

`run_dual_teleop.py` and `run_dual_mujoco.py` also accept `--stop-after-s` directly.
The duration must be finite and greater than zero; omitting it leaves the session
unlimited. The timer starts when the ready control loop begins (after device
setup and, for MuJoCo, viewer creation). `AUTO PAUSE armed` prints its monotonic
start and deadline. Time spent homing, waiting for alignment, previewing or held
counts toward the initial deadline; the first enable does not reset it. Normal
`e` (home/open) and Enter/alignment requirements still apply.

On the first loop iteration at/after the deadline, the timer requests the same
pause as `p`. Both arms and Hands hold, and `AUTO PAUSE` reports elapsed time,
lateness and mode. The coordinator, GELLO readers and daemons remain running.
Press Enter to resume through the existing strict 30° per-joint alignment check;
if the pause interrupted home, finish home with `e` first. After a manual pause (`p`/`h`) or timed pause, an accepted Enter request arms a
new interval of the same configured duration, including alignment time. Time
spent paused before Enter is not deducted. Repeated Enter presses while aligning
or active do not extend the deadline. A refused Enter (for example, incomplete
home) does not arm it. This repeats until explicit quit.

An already requested `q` return/open/exit takes priority over the timer. Press
`q` to return home, open both Hands and exit normally. Diagnostic rings continue
recording while paused and are exported on actual shutdown. This is a cooperative
control-loop deadline: a blocked operation can delay the pause. Paused arms still
use FCI HOLD; faults retain their existing stop/cleanup behavior.

Important safety behavior:

- Hardware startup is held. The first `e` starts the configured arm home paths.
  Both arms then hold at home while the operator positions the GELLOs. A second
  `e` requests takeover: both followers remain held until both GELLOs align.
- A socket ACK means that a paired command was enqueued. The coordinator keeps
  sending at 100 Hz while asynchronously checking that both RT loops advance
  through the paired sequence before the 0.2 s application timeout. HOLD
  settling is separate: send heartbeats each tick and allow up to 10 s for
  both arms and Hands to report `hold_ready`. Settling does not block the
  operator input loop. Takeover waits until the first HOLD command has been
  applied and both sides are ready.
- A normal `hold` is resumable. A command timeout, transport-uncertain ACK,
  FCI exception, stale state, or unexpected Franka Hand exception permanently
  stops both sessions; restart both daemons before continuing. An interrupted
  Hand move/grasp is treated as expected only when this process received a
  successful stop acknowledgement for that command generation and libfranka
  reports `Command aborted!`. The latest target can then run; other command
  errors and feedback failures still stop both sessions. If stop reaches the
  device before an already selected move starts, the scheduler retries
  cancellation without requiring target heartbeats. Shutdown also waits for
  that generation to finish before joining the command worker.
- Franka Hand `homing()` calibration is never automatic; opening after arm return uses `move()`. Use the explicit admin command only
  after checking the physical workspace.
- GELLO serial failure is fatal. The upstream driver's fake-device fallback is
  disabled.
- A physical emergency stop and an operator-controlled enabling device remain
  mandatory. Enter requests software arming; it does not replace a certified
  safety device.

## Source references

The implementation was derived from behavior verified in these local sources:

- RoboLab FCI callback, watchdog, hold, SPSC queue, and torque follower:
  `third_party/robolab-collecting-pipeline/cpp/bridge/`
- GELLO reader, fixed encoder calibration, filtering, J7 reference mapping,
  continuous unwrapping, clipping, and stale-cache policy:
  `third_party/robolab-collecting-pipeline/pi05_demo/collect.py`,
  `pi05_demo/teleop_reference.py`, `vendor/gello/robots/dynamixel.py`, and
  `vendor/gello_publish_zenoh.py`
- Franka Hand API: the installed official `libfranka 0.9.1` headers. The API
  explicitly marks `franka::Gripper` methods thread-safe, allowing a blocking
  `move`/`grasp` to be cancelled by `stop` from another non-RT thread.

Those trees are references or dependencies only. No ROS package is linked or
required at runtime.

## RoboLab baseline and retained differences

The local reference checkout is `third_party/robolab-collecting-pipeline` at
`ff8d0c4`. RoboLab has several parameter profiles; algorithm compatibility does
not mean that this controller uses every value from `configs/bridge.robolab.json`
or `configs/latency/responsive*/`.

- Encoder offset/sign mapping, 0.99 GELLO filtering, J7 reference conversion,
  continuous angle unwrapping, clipping, and cache timestamp handling follow
  the collecting code. This workstation retains its two calibrated GELLO
  configurations and Panda J7 = GELLO J7 + pi/4.
- Torque control preserves the held reference on resume and advances one
  bounded reference step per callback. HOLD/Home freeze the Hand; repeated
  heartbeats preserve the first stop epoch. A stop acknowledgement applies
  only to the epoch dispatched to the Hand worker.
- The daemon checks unsigned command/state/pair sequences, seven target joints,
  state sequence lag and 0.05 s feedback age. Like RoboLab, Track/Home entry
  from HOLD requires completed HOLD, and Track-to-Home requires an intervening
  completed HOLD. Python takeover also uses the prealignment conditions below.
- `arm.left.json`, `arm.right.json` and `arm.example.json` use 0.5 rad/s
  reference velocity limits on all seven joints and teleop J7 proportional
  gain 90. `max_reference_lead_rad: 0.0` disables measurement-relative pursuit clamping, matching
  RoboLab's zero-value semantics. Per-callback reference step limits remain
  active. RoboLab's responsive profile limits its first four joints to
  0.3 rad/s; this workstation uses the operator-requested 0.5 rad/s throughout.
- `boundary_margin_rad: 0.05` adds the standalone directional boundary slowdown
  described above. This is not present in RoboLab; it bounds the inner target,
  reference advance, velocity feedforward and combined outward PD drive.
- HomePath uses 0.5 rad/s reference velocity, 0.8 rad/s² acceleration and
  3.0 rad/s³ jerk. Acceleration/jerk follow RoboLab `collection.robolab.json`;
  its 0.7 rad/s velocity is capped here at the requested 0.5 rad/s. The C++
  home cap is 0.5 rad/s or the configured joint limit, whichever is lower. Short moves may not reach the velocity cap because of the
  acceleration and jerk bounds. Home retains RoboLab's original PD gains
  (including J7 gain 60) and disables velocity feedforward. Completion
  requires 0.05 rad position and 0.01 rad/s velocity tolerance.
- Franka Hand uses blocking `move/grasp/stop`, unlike RoboLab's Robotiq serial
  register commands. Independent feedback publication and cancellation
  bookkeeping are Hand-specific. Hands stay frozen while the arms return; after
  both arms settle, `home_open` keeps the arm home profile and opens both Hands.
  Opening uses each Hand's configured maximum width and command deadband, then
  completes a paired HOLD before reporting home complete.
- The launch scripts set BLAS/OpenMP worker counts to one, as RoboLab's latency
  launcher does. Both interactive entry points set the Python GIL switch
  interval to 1 ms, as the responsive profiles do. CPU affinities remain
  workstation-specific; RoboLab's CPU numbers are not copied. The launchers
  resolve both configured GELLO ports and check their FTDI latency timers before
  starting the session. If either is not 1 ms, the USB setup helper runs
  through sudo; both values are checked again before proceeding. FCI network
  scheduling still requires host verification.

The local RoboLab source and its bundled Ruckig headers enable an optional
`dual_franka_robolab_parity_test` CTest target. It compares the actual upstream
controller with this follower for 6,000 interior callbacks, including resume, hold,
home, callback gaps and stop, plus 1,500 boundary callbacks with the adaptation
disabled. It normalizes tuning values before comparing;
it does not assert equivalence of the deployed profiles. Other tests use fake
Hand drivers, mock daemons and offline MuJoCo. MuJoCo's position actuators do
not reproduce real FCI torque control, Hand networking or communication
constraints; successful offline tests cannot establish real-machine timing.

## GELLO USB latency at startup

`start.sh` checks both GELLO ports from the selected `--config` before starting
any arm daemon. `start_mujoco.sh` uses the same check before opening GELLOs or
creating the simulation, including `--left-port` / `--right-port` overrides.
Device paths are resolved from the configuration, so changing `ttyUSB` numbers
does not swap the two configured `by-id` identities. Both devices must be
present and distinct, with readable FTDI `latency_timer` attributes.

When both timers already read 1 ms, startup does not invoke sudo. Otherwise,
the launcher runs `set_gello_usb_latency.py --apply` using `sudo /usr/bin/python3
-I`, and the terminal may ask for your sudo password. Only this standard-library
USB helper runs as root. The robot processes continue under your normal user.
If setup or verification fails, startup exits before launching robot control.
If a write fails, the helper attempts to restore the original values it changed.

To inspect or apply the settings separately, without opening a serial port or
connecting to a robot:

```bash
/usr/bin/python3 /home/chiangkaishek/RPent/standalone/dual_franka_gello/python/set_gello_usb_latency.py --check
sudo /usr/bin/python3 -I /home/chiangkaishek/RPent/standalone/dual_franka_gello/python/set_gello_usb_latency.py --apply
```

Both commands default to `config/teleop.calibrated.json`; use `--config /path/to/teleop.json`
for another configuration. `--check` returns 0 when both timers are 1 ms, 1 when
adjustment is needed, and 2 when discovery fails. It never calls sudo or writes
settings. `--apply` needs root and always verifies the resulting values.

These are per-connection settings, not a persistent udev rule. Each normal
launcher start checks and reapplies them as needed after reboot or reconnection;
a running session does not monitor or recover hot-unplugged GELLOs. `--dry-run`
does not inspect devices, call sudo, or write USB settings. Directly invoking
`run_dual_teleop.py` bypasses the launcher check; use `start.sh` for the complete
startup procedure.

## Build

Required host packages are a C++17 compiler, CMake, `nlohmann-json3-dev`, and
the official `libfranka 0.9.1` installation that matches Panda System Image
4.2.2.

```bash
cmake -S standalone/dual_franka_gello \
  -B build/dual_franka_gello \
  -DCMAKE_BUILD_TYPE=Release
cmake --build build/dual_franka_gello -j2
ctest --test-dir build/dual_franka_gello --output-on-failure
```

Install the coordinator into an isolated Python environment. It uses
`dynamixel-sdk` directly and does not import the upstream GELLO package at
runtime:

```bash
python3 -m venv standalone/dual_franka_gello/.venv
standalone/dual_franka_gello/.venv/bin/pip install \
  -e 'standalone/dual_franka_gello[simulation]' \
  pytest
```

## Configure hardware

Create separate arm configurations. Do not run both arms with the same control
CPU.

```bash
cp standalone/dual_franka_gello/config/arm.example.json left-arm.json
cp standalone/dual_franka_gello/config/arm.example.json right-arm.json
```

For each robot:

1. Set a distinct `realtime.control_cpu`.
2. Verify joint limits, collision thresholds, gains, maximum torque, and the
   additional payload configured through `setLoad`.
3. Read the active Desk end-effector model:

   ```bash
   build/dual_franka_gello/dual_franka_arm_daemon \
     --robot LEFT_ROBOT_IP --print-tool
   ```

4. Copy the reported `expected_tool` object into `robot.expected_tool`.
5. Set `hardware_verified` to `true` only after the values are physically
   checked. Real mode refuses to start otherwise.
6. If fingers were changed and the Franka Hand genuinely requires homing, run:

   ```bash
   build/dual_franka_gello/dual_franka_arm_daemon \
     --robot LEFT_ROBOT_IP --home-hand
   ```

The two Pandas need distinct reachable IP addresses. Use independent Ethernet
interfaces or an explicitly engineered network layout; do not place two robots
with conflicting addresses on one interface.

Copy `config/teleop.example.json` and replace every GELLO port. The included
offsets, signs, and gripper angles are the values from RoboLab's one known Panda
GELLO, not universal calibration values. Verify them independently for each
leader; a second GELLO may be assembled on different encoder branches.

The two reference arrays implement the fixed J7 frame relationship without
changing the GELLO encoder calibration. Starting from the `pi/2` neutral
relationship, the required compensation is in the negative direction by
`pi/4`. When the processed GELLO J7 value is `0 rad`, Panda J7 is therefore
`pi/4 rad`. The resulting command is:

```text
Panda J7 target = GELLO J7 + pi/4
```

Positive and negative J7 motion remain one-to-one and in the same direction.
The `pi/4` offset is the requested `pi/2` neutral relationship with a `-pi/4`
mounting-direction correction. Do not treat GELLO J7 zero as Panda J7 zero.

## Realtime permissions

The daemon fails closed unless `mlockall` and the configured `SCHED_FIFO`
priority succeed. Configure the account that launches the daemons with an
appropriate realtime priority and unlimited memlock, then log out and back in.
Do not run the full teleoperation stack as root merely to bypass these checks.

The two control threads should use isolated physical CPU cores. Keep USB,
camera, logging, Python, and network IRQ work off those cores. Validate the
actual 1 kHz callback gaps under the intended load before operating near people
or fixtures.

## Run

For the configured pair (left `172.16.0.10`, right `172.16.0.30`), start both
daemons and the coordinator with one command, from any working directory:

```bash
/home/chiangkaishek/RPent/standalone/dual_franka_gello/start.sh
```

The launcher uses the repository `.venv/bin/python`, the compiled
`build/dual_franka_gello/dual_franka_arm_daemon`, `arm.left.json`,
`arm.right.json`, and `teleop.calibrated.json`. Connect both GELLOs and enable
FCI on both robots before running it. It waits for fresh arm and hand feedback
from both daemons, then runs the coordinator in the current terminal. The
coordinator starts at `INIT HOLD`; the first `e` starts home and the second `e`
after `HOME REACHED` requests alignment and automatic takeover.

Each launch prints its log directory (`/tmp/dual-franka-gello-…`) containing
`left.log` and `right.log`. On failure, the launcher also prints the last
15 lines of each daemon log after cleanup, including when the coordinator exits
with an error. `q`, Ctrl-C, or a startup/runtime failure cleans up
only the processes created by that launch. An occupied socket is reported
before launching either daemon; exit the existing owner normally and retry.
The launcher does not clear Reflex, change CPU/network settings, or enable
teleoperation automatically. FCI communication faults still need to be resolved.

Use `start.sh --dry-run` to print all three commands without starting processes
or accessing the hardware. `--help` lists configuration and IP overrides.

Alternatively, start the two daemons manually in separate terminals:

```bash
build/dual_franka_gello/dual_franka_arm_daemon \
  --config left-arm.json \
  --socket /tmp/dual-franka-left.sock \
  --robot LEFT_ROBOT_IP
```

```bash
build/dual_franka_gello/dual_franka_arm_daemon \
  --config right-arm.json \
  --socket /tmp/dual-franka-right.sock \
  --robot RIGHT_ROBOT_IP
```

Then run the coordinator in a third terminal:

```bash
PYTHONPATH=standalone/dual_franka_gello/python \
standalone/dual_franka_gello/.venv/bin/python \
  standalone/dual_franka_gello/python/run_dual_teleop.py \
  --config dual-teleop.json
```

Operator commands are single keys: `e` returns home, Enter requests tracking,
`p` pauses, `s` shows status, and `q` returns home/opens both Hands before exiting.
`h` remains an alias for pause. The daemon initially holds its measured pose.
Press `e` to return both arms to `left.arm_home` and `right.arm_home`; the supplied
poses are `[0, -36, 0, -144, 0, 108, 45]` degrees. Clear both return paths before
using `e` or `q`. Return begins after paired HOLD readiness, uses
RoboLab HomePath (0.5 rad/s, 0.8 rad/s², 3.0 rad/s³), and holds the Hands
at their current openings during arm motion. After both arms settle within
0.05 rad and 0.01 rad/s, both Hands open, followed by a final acknowledged HOLD.
Opening must finish within 10 seconds or the pair stops with an error.

After `HOME REACHED; both Hands open`, press Enter to request takeover. If either GELLO is
not aligned, the terminal shows `WAITING FOR ALIGNMENT`; both arm references
and Franka Hands remain held while you move the leaders. The coordinator sends
HOLD heartbeats and checks both sides each tick. It enters `ACTIVE` automatically
when all of the following are true at the same check:

- All seven mapped joint angles on each GELLO are strictly less than 30° (pi/6 rad) away from
  that follower's measured joints, including the calibrated J7 offset.
- Neither leader has clipped joints, both samples are fresh, and both daemons
  report completed `hold_ready`.

The joint threshold is the operator-selected strict 30° limit; exactly 30°
continues waiting. Gripper opening mismatch does not prevent takeover; once
active, each Hand follows its GELLO opening target. RoboLab's original
`scripts/prepare_gello.py` checks 0.03 rad joint and 5 mm opening tolerances;
this workstation uses the requested joint-only alignment policy. There is no
extra dwell-time requirement.
Errors are displayed once per second: signed `joint_error_deg` means leader
minus follower, and `gripper_error_mm` means target opening minus measured
opening. `blocking_reasons` lists unmet conditions; `blocked_joints_1based`
uses J1–J7 numbering. `gripper_target_mm` and `gripper_actual_mm` show the mapped
leader opening and measured follower opening for diagnostics only.
`daemon_hold_not_ready` means follower settling
is incomplete; `hold_settle_pending` means the initial paired HOLD has not
finished acknowledgement/settling. Both arms start together; one aligned side
does not begin tracking on its own.

While aligning or tracking, `p` pauses both arms and Hands. Press Enter to
request takeover again against the current measured follower poses; the same
strict 30° joint checks apply each time. `e` requests a fresh return from either
held or active control. `p` also cancels an unfinished return; an incomplete home
must be restarted with `e` before tracking. The timer pauses like `p`. `q` requests return/open
and exit, without reading GELLO targets or requiring leader alignment. A second
quit request during return does not restart the path. Faults, Ctrl+C, and closing
the simulator viewer stop directly instead of commanding recovery motion.

Rebuild and restart both daemons after C++ updates: startup home checks their
`home_profile_version` and `home_open_supported` before sending targets. Home does not recover a Reflex
or remedy FCI communication failures; even stationary HOLD uses FCI control.
Mapped targets remain clipped to the Panda hard joint limits during active
operation; the C++ follower then applies its configured inner boundary slowdown.
Prealignment is checked at takeover, not on every tracking target.

## Mock verification

The complete socket protocol and coordinator can run without robots:

```bash
build/dual_franka_gello/dual_franka_arm_daemon \
  --config standalone/dual_franka_gello/config/arm.example.json \
  --socket /tmp/dual-franka-left.sock --mock
```

Start a second instance with the right socket, then use fake leaders in a test or
run the unit suite:

```bash
PYTHONPATH=standalone/dual_franka_gello/python \
pytest standalone/dual_franka_gello/tests -q
```

Mock success verifies sequencing and interlocks. It does not validate Desk tool
configuration, Panda network timing, realtime scheduling, GELLO calibration,
collision thresholds, hand force, or the physical dual-arm workspace.

## Dual-Panda MuJoCo commissioning

The GELLO mapping and dual-arm coordinator can drive two simulated upright
Pandas before any FCI connection is made. This path remains ROS-free and never
opens a robot network connection. It uses the same fixed encoder calibration,
50 ms GELLO stale-sample rejection, J7 reference mapping, 100 Hz paired command
sequence, hold gate, and cross-arm stop behavior as the hardware coordinator.

Install the simulation extra and make both GELLO serial devices accessible to
the current account:

```bash
python3 -m venv standalone/dual_franka_gello/.venv
standalone/dual_franka_gello/.venv/bin/pip install \
  -e 'standalone/dual_franka_gello[simulation]'
```

On this workstation, use the existing repository `.venv` and calibrated GELLO
configuration with one command, from any working directory:

```bash
/home/chiangkaishek/RPent/standalone/dual_franka_gello/start_mujoco.sh
```

This launches `run_dual_mujoco.py` with `mujoco.calibrated.json` and holds the
initial poses. The upright arms are 0.8 m apart, both bases are rotated clockwise
by 90 degrees, and both arms include Franka Hands. Use the same terminal keys as
hardware: `e` returns to the simulation's `initial_q` and opens the Hands, Enter
requests aligned tracking, `p` pauses, `s` shows status, and `q` returns/opens then
exits. The letter keys do not need Enter. Closing the viewer stops directly.

`start_mujoco.sh --dry-run` prints the command without opening the viewer or
GELLO ports. Other arguments are forwarded to the simulator, for example
`--model-root /path/to/franka_emika_panda` or `--left-port /dev/serial/by-id/…`.
The launcher starts only the simulation and does not launch the hardware daemons.

For a manual launch using an example configuration, run:

```bash
PYTHONPATH=standalone/dual_franka_gello/python \
standalone/dual_franka_gello/.venv/bin/python \
  standalone/dual_franka_gello/python/run_dual_mujoco.py \
  --config standalone/dual_franka_gello/config/mujoco.example.json \
  --left-port /dev/serial/by-id/LEFT_GELLO \
  --right-port /dev/serial/by-id/RIGHT_GELLO \
  --preview-before-enable
```

With `--preview-before-enable`, the simulated Pandas immediately follow the
mapped, limit-clipped GELLO targets while the coordinator remains unarmed. The
terminal continuously shows, for each GELLO joint, how many degrees remain to
reach the initial reference. This display is guidance rather than an enable
gate. This explicit calibration preview ends on an operator control key;
`e` returns home before Enter can request tracking. Takeover uses the same strict
30° joint alignment conditions as hardware, without an opening-error gate.
Without the flag, the viewer starts in `HOLDING` at the
fixed Panda initial pose. Startup never redefines encoder offsets from an
arbitrary physical pose. The example offsets are the single known RoboLab
calibration and must be verified independently for each new GELLO.
