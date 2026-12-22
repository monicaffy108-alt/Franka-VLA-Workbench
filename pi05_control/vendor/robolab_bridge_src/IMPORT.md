# Imported RoboLab Controller Sources

These controller and bridge sources were copied on 2026-11-01 from
`/home/heinrich/robolab-pi05-rlt-rtc/vendor/robolab-collecting-pipeline/cpp/bridge`
on host `heinrich-150` (`172.16.0.150`). The remote checkout was an exported
working directory without Git metadata, so its controller-source commit could
not be verified. Its `provenance/robolab_dependency.json` records the collecting
pipeline dependency at `eb9a6c5855a26025841204c715880f4ea3182709`; this does not
identify the revision of the imported bridge files themselves.

RPent's Python tools use the imported RoboLab bridge and Robotiq adapter.
The `robolab_pi05_franka_bridge` target links these sources against RPent's
existing pinned Ruckig and JSON dependencies and the Robotiq SDK 1.2.0 pinned at
`068bc7b5192ea54f7c58b6577f499ce65e0b7644`. The SDK license is in the adjacent
`../robotiq_grippers/LICENSE`; source notices are retained here. The imported
bridge was minimally extended to return the Franka transform and Jacobian
required by RPent's existing Cartesian primitives.

The active remote launcher `scripts/start_franka_bridge.sh` selects
`vendor/robolab-collecting-pipeline/configs/latency/responsive_recording/bridge.trial.json`.
`pi05_control/config/bridge.robolab.example.json` imports that profile's torque
controller settings and records its SHA-256 in `_source`. Its Desk tool and
zero additional payload are references to verify against the installed hardware,
not local hardware-validation evidence. RPent retains its more conservative collision
thresholds: the remote profile notes that its increased thresholds were not
physically re-tested. The local serial device was identified with CRC-checked,
read-only Modbus status requests as
`usb-FTDI_USB_TO_RS-485_DAASNELD-if00-port0`. On 2026-11-02, the Robotiq position
endpoints were imported from the same hash-identified remote profile at the
operator's request: open `3`, closed `227`, corresponding to a nominal width
range of `0.085` to `0` m. They are reused reference values, not a local physical
measurement. The remote machine's serial device and software enable flag are
not copied; the local operator controls motion enable through RPent.

On 2026-11-01 the imported `robolab_motion.hpp`, `thread_placement.hpp`, and
`tool_configuration.hpp` were compared directly with the remote files and were
byte-identical. The bridge/core differences expose the transform and Jacobian
needed by RPent tools; they do not replace the torque control law. The remote
working directory still has no Git metadata, so no upstream commit or freshness
claim is made.

Robot identity is passed by RPent as `--robot-ip` and forwarded to the RoboLab
binary's `--robot` argument. `PI05_CONTROL_CPU` is passed to the original
thread-placement helper; no process-wide CPU pinning is added. No controller
code or parameters from `franka_ws` or `ros_ws` are used by this path.

On 2026-11-02, after SSH connectivity was restored, the source and active
profile were fetched again and compared. The torque-control header and active
remote profile hashes still matched their earlier recorded values. Original
`pi05_demo.transport.Bridge` checks command/hold ACK sequences and feedback
freshness; RPent's client/runtime now preserve those checks. Both that
unmodified reference Python transport and the RPent transport were tested
against the local bridge in explicit mock mode. This is protocol evidence,
not hardware Cartesian tracking validation. Source snapshots and mock
results are in `logs/robolab_reconnect_20261102_105818/`.

The 2026-11-02 diagnostic extension adds fixed-size `q_reference`, `tau_command`,
`tau_J_d`, and `tau_ext_hat_filtered` state fields. For torque control, the state
is queued after computing the unchanged torque law so its current reference and
output can be inspected. `tau_J_d` is the robot's prior-cycle feedback, not an
acknowledgement of the same callback's output. `robolab_motion.hpp` is unchanged.
A separately compiled pristine upstream bridge was compared with the extended
bridge under the same local configuration; both failed the 0.003 rad J1 baseline.
Evidence is recorded in `logs/upstream_cpp_ab_20261102_111400/`. This does not
establish mechanical friction or a libfranka version difference as the cause.


RPent task-execution extension (2026-11-17)
------------------------------------------

`task_executor.hpp` is RPent-owned logic, not an upstream RoboLab snapshot.
`bridge.cpp` and `core.hpp` now carry bounded task messages, native DROID block
scheduling, measured-state settling/progress checks, terminal status, and
independent owner-heartbeat expiry. The existing controller laws and physical
limits remain in their owning motion implementations. Legacy stream clients
retain their ordered command watchdog; NativeBackend explicitly claims task
mode and requires version 1. These changes require rebuilding the bridge and
do not establish hardware communication reliability.


RPent realtime-priority startup extension (2026-11-17)
----------------------------------------------------

`network_priority.hpp` is RPent-owned discovery and verification logic. It
adapts RoboLab's IRQ/softirq discovery to the local robot route. Authorization
follows RoboLab's separate sudo preconfiguration model: the Python helper saves
original scheduling in root-owned backups, applies maximum FIFO priority, and
supports explicit rollback. The unprivileged Bridge holds a shared coordination
lock and verifies settings before FCI; it neither changes nor restores network
priorities. The requested maximum priority differs from upstream's FIFO 50
network experiment. The control thread still requests maximum FIFO through
its own user realtime permission. Controller gains and watchdog limits are
unchanged. No system-level authorization is applied by repository editing.

RPent adds an optional root-owned systemd boot helper for priority persistence.
It rediscovers the current route and threads rather than replaying stored PIDs.
This boot reapplication is an RPent extension, not upstream RoboLab behavior.
Installation enables only future boots and does not start robot control.


RPent DROID measured-anchor adaptation (2026-11-18)
--------------------------------------------------

The v4 task action contract samples measured joints once per new policy row and
forms `measured_q + 0.2*clip(action,-1,1)`. It retains the existing lead and joint
bounds, binary gripper threshold (>0.5), session ownership, and wait deadlines.
It does not carry the v3 persistent target forward as the next row's anchor.

The earlier v3 adaptation borrowed persistent-reference mechanics from
`robolab-pi05-rlt-rtc` commit `adb5acbae0d65264f4c1dde80321020a6e73cb99`,
`pi05_rlt_rtc/adapters/policy_reference.py` and `deployment/control_owner.py`.
That custom Stage-1 codec and target accumulation are not the official DROID
measured-position target semantics. V4 does not change the model output scale,
RoboLab motion laws, gains, velocity feedforward, physical limits or deadlines.
Per-policy-row diagnostics use fixed-size RT messages and non-RT serialization.
This remains a locally protected execution adaptation, requiring separate
physical validation; it is not a claim of identical upstream control dynamics.
