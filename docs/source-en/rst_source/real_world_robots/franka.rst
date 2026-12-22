Single-Arm Franka
=================

.. Product image: https://store.clearpathrobotics.com/products/franka-research-3

.. figure:: https://cdn.shopify.com/s/files/1/1750/5061/products/FR3_image3_x700.png?v=1663341441
   :alt: Full view of a Franka Research 3 arm and gripper
   :figclass: rpent-robot-figure
   :align: center

   Franka arm for real-world experiments.

RPent can control one physical Franka arm through an RLinf ``RealWorldEnv``
worker.

For Meta Quest 3 teleoperation and paired Kinect/D405 RGB-D demonstrations,
follow :doc:`franka_quest_collection` after completing this page's native
controller and calibration setup.


pi0.5-DROID low-level policy
----------------------------------------

pi0.5-DROID is a low-level policy inside RPent, not a replacement for the
planner, tools, memory, Flash, or evaluation. The RLinf ``RealWorldEnv`` worker,
Franky controller, installation dependencies, and original ``example.yaml``
remain available. ``pi05_control/`` adds execution support for the DROID policy;
RPent's existing ``robots.franka.env_server`` selects the execution implementation
from ``robot.backend``. Do not run RLinf/Franky and the native bridge against the
same physical arm at the same time.

For the native execution path, copy
``robots/franka/config/pi05_droid.example.yaml`` or use a reviewed site YAML
such as ``robots/franka/config/robot3.yaml``. Keep ``robot.backend: pi05_droid``
and set ``vla.model_path`` to the actual pi0.5-DROID checkpoint. RPent then
manages both its Env and policy components; separate service endpoints are
optional deployment overrides, not a requirement to assemble another application.
``--vla-model-path`` overrides the YAML checkpoint.

The complete runtime path is::

   RPent planner / memory / tools
     -> vla_grasp -> pi0.5-DROID policy -> Env.chunk_step
     -> NativeBackend -> BridgeClient -> robolab_pi05_franka_bridge
     -> libfranka + Robotiq 2F-85

``move_delta``, ``rotate_delta``, ``open_gripper`` and ``close_gripper`` use the
same configured Env execution backend. Observation, camera metadata, geometric
tools, Flash, and run recording remain registered. DROID inference uses only
two RGB views (RealSense wrist and Kinect fixed exterior) plus joint/gripper
state; it does not require camera extrinsic or hand-eye calibration. Geometric
back-projection and geometry-based Flash still need suitable depth and calibration.

Build the added bridge before enabling native execution::

   cmake -S pi05_control -B build/pi05_control \
     -DPI05_WITH_FRANKA=ON
   cmake --build build/pi05_control -j2
   ctest --test-dir build/pi05_control --output-on-failure

The RoboLab torque bridge and Robotiq SDK are built with the vendored SDK and
Ruckig/JSON dependencies. A real build requires a compatible libfranka
development package. ``robolab_pi05_franka_bridge`` is the sole RPent C++
bridge target; no separate legacy libmodbus backend is built.
``-DPI05_WITH_FRANKA=OFF`` builds the offline mock/core.
After supplying the real checkpoint and reviewing the site configuration, RPent
can own the runtime without manually launching its Env or policy servers::

   rpent --robot franka --planner codex --task-id 0 \
     --robot-config robots/franka/config/robot3.yaml \
     --robot-ip 172.16.0.40 \
     --vla-model-path /path/to/pi05-droid-checkpoint

``robot3.yaml`` requires a launch-time ``--robot-ip``; the override never
rewrites YAML. The standalone ``robots/franka/start_native.sh`` accepts the
same flag. Use ``--print-config`` for configuration-only checks; normal startup
is disarmed, and ``--enable-motion`` enters hardware hold after validating the
hardware profile and live bridge feedback. This opt-in also initializes the gripper. The RoboLab
profile is ``pi05_control/config/bridge.robolab.example.json``; its source hash
is recorded in ``_source``. Local Robotiq calibration and hardware validation
remain required. CPU placement follows RoboLab's ``PI05_CONTROL_CPU`` control-thread
helper, not process-wide pinning.

Cartesian primitives use the original ``CartesianController`` from the separate
``heinrich-150:/home/heinrich/roboLab/src/cartesian_control`` repository.
Build ``robolab_cartesian_plan`` with the normal CMake command (Eigen3 required).
It plans from a latched joint target and checks the seed Jacobian against FCI;
the final absolute joint goal remains fixed while the arm converges. Measured
lag no longer regenerates that goal. Joint, watchdog and progress checks
remain active. TCP XYZ/RPY range checks follow ``workspace.enforce_tcp_limits``
(default ``true``). The local ``robot3.yaml`` sets it to ``false`` to match
RoboLab's joint-bounded control; command targets and model path poses are still
validated, but no TCP box is enforced. Single-arm Flash uses the same switch;
dual-arm workspace checks are unaffected. Restart the Env after changing this
setting. Joint limits and collision thresholds do not define table or obstacle
exclusion zones. Offline model convergence does not establish physical
trajectory accuracy or synchronized joint tracking.

A feedback age above 50 ms stops the bridge; do not increase this limit to
hide communication faults. A ``communication_constraints_violation`` in the
bridge log identifies an FCI communication fault, not a camera or planner timeout.
Inspect the referenced bridge log and fault history before enabling motion again.
``control.last_fault`` preserves the most recent command-loop fault and its
feedback age, callback gaps, and command success rate when available.
After a successful operator enable, ``last_result`` and the current bridge error
are cleared, while ``last_fault`` remains explicitly historical for that Env
process. Fault diagnostics are also written to the Env log. Fault records also retain
``q``, ``dq``, ``q_reference``, ``holding``, ``hold_ready``, ``arm_held``,
``grip_hold``, ``grip_stop_epoch``, ``grip_stop_ack``, and ``applied_sequence``.
The RoboLab torque hold checks measured joint speeds against 0.01 rad/s;
``hold_ready`` is not simply a command acknowledgement. Hold flags and queued
joint data are sampled across threads, not captured as one atomic snapshot.

``move_delta`` and ``rotate_delta`` do not warn, reject, or clip targets based
on the teleoperation step caps. The ``max_translation_step_m`` and
``max_rotation_step_rad`` settings apply to stream control only. Motion enable,
finite inputs, configured workspace checks, planning convergence, joint limits,
progress/time limits, and controller protections still apply.

Cartesian planning uses RoboLab's per-iteration joint-step caps and absolute
joint limits, without an additional cumulative 0.05 rad bound from the seed.
Invalid planner output and non-convergence reject the target before
transmission. This does not enable motion or suppress runtime fault stops.

Bridge feedback includes joint reference and torque diagnostics
(``q_reference``, ``tau_command``, ``tau_J_d``, ``tau_ext_hat_filtered``).
Cartesian primitives stop after ``native_control.cartesian_progress_timeout_s``
(default 1.0 s) without measurable pose-error improvement. This progress guard
is separate from the total timeout and does not increase gains or motion limits.

The native Env starts disarmed. Keep bridge ``hardware_verified: false`` until
payload, inertia, joint/workspace
limits, Robotiq endpoint, watchdog, and emergency-stop behavior are verified on
site. The imported RoboLab profile reuses open/closed Robotiq position values
``3`` and ``227`` with the locally connected USB adapter. These are reference
values, not locally remeasured calibration. Validate the installed Desk tool,
payload, and gripper behavior before enabling control; the original driver requires
``gACT=1``, ``gSTA=3``, and ``gFLT=0`` before control. After claim, the bridge holds arm and gripper until a tool requests a
target and the initial hold is acknowledged. The planner cannot change the hardware profile or
enable motion. Without a configured checkpoint, RPent retains primitive and
observation tools, but ``vla_grasp`` reports that the policy is unavailable.
No automatic recovery or homing is added.
The existing operator Dashboard can attach to a separately managed native Env;
its explicit motion controls remain separate from planner tools.
Once enabled by the operator, motion stays enabled between Dashboard tasks;
finishing a task does not stop the shared bridge. Use **Stop & disarm** before
leaving the station. Closing the browser is not a stop command. Non-Dashboard
CLI cleanup still disarms the native Env, and fault-triggered stops remain active.

Use **Return home** in the Franka panel to move to ``native_control.home_q``.
Finish the active task, enable motion, then confirm that the workspace is clear.
Homing moves the arm to the configured joints, then opens the gripper to its
configured maximum width, verifies joint error against the configured
tolerance, and stops the bridge on failure. It is not an automatic collision-free
path planner; the operator must check the return path.


Install
-------

Install libfranka 0.19.0 first by following the `official quick-install guide
<https://docs.ros.org/en/humble/p/libfranka/__README.html#quick-install>`_.

Clone RPent and install its Python dependencies. If you already have the
checkout, enter it and run ``uv sync``:

.. code-block:: bash

   git clone https://github.com/RLinf/RPent.git
   cd RPent
   uv sync --extra franka

This installs RLinf ``release/v0.4``, ``rpent-openpi``, and Franka camera,
gripper, and teleoperation dependencies into ``.venv``. The included
``franky-control`` wheel bundles libfranka 0.19.0.

Calibration
-----------

Hand-eye calibration is performed with ROS
`easy_handeye <https://github.com/IFL-CAMP/easy_handeye>`_. It produces one YAML
per camera (eye-on-base for the external camera, eye-on-hand for the wrist
camera) and saves them under ``~/.ros/easy_handeye/`` by default.

RPent loads those YAMLs directly: list them under ``perception.calibration`` in
the robot config, mapping each camera to its easy_handeye YAML (the checked-in
``robots/franka/config/example.yaml`` already does this):

.. code-block:: yaml

   perception:
     calibration:
       external: ~/.ros/easy_handeye/fr3_external_apriltag_eye_on_base.yaml
       wrist: ~/.ros/easy_handeye/fr3_wrist_apriltag_ee_eye_on_hand.yaml

Paths may be absolute, ``~``-prefixed, or relative; relative paths resolve
against the working directory RPent is launched from.

Development Configuration
-------------------------

The checked-in values are development defaults and must be reviewed before
enabling motion:

* ``robots/franka/config/example.yaml`` contains the machine identity (robot IP,
	camera serials, gripper), workspace geometry (target/reset poses and safety
	limits), and the easy_handeye YAML mapping (see Calibration). It sets
	``backend: franky`` and ``realtime_config: ignore``. On a PREEMPT_RT kernel,
	change ``realtime_config`` to ``enforce`` to refuse startup when real-time
	guarantees are unavailable.

RPent translates this robot-focused schema into the internal RLinf cluster and
environment objects. To use a different file, pass
``--robot-config /path/to/robot_config.yaml``.

Start Ray
---------

Set the node rank before starting Ray, because Ray captures the environment at
startup:

.. code-block:: bash

   export RLINF_NODE_RANK=0
   ray stop --force
   ray start --head

Run a Smoke Test
----------------

Configure the planner and model service using :doc:`../guides/configure_planner` first.

The smoke test verifies that basic analytic motion and gripper primitives work
correctly. To run it, launch RPent with task ``0``:

.. code-block:: bash

   # replace --robot-config with your own config
   uv run --extra franka rpent --robot franka --task-id 0 \
     --planner claude_code --model claude-opus-4-8 \
     --robot-config robots/franka/config/example.yaml

RPent starts ``robots/franka/env_server.py`` with the current interpreter,
loads the RPent robot config, generates the internal RLinf adapter config,
connects to Ray, waits for ``healthz``, and records the initial state as step
``0``.

VLA Grasp Demo
--------------

RPent provides a demo that uses a VLA to grasp objects. Task ``1`` exposes
``vla_grasp``. Single Franka currently requires a compatible external VLA
service whose observation layout, action layout, checkpoint, and normalization
statistics match the current Franka training configuration:

.. code-block:: bash

   uv run --extra franka rpent --robot franka --task-id 1 \
     --vla-endpoint http://VLA_HOST:PORT \
     --planner claude_code --model claude-opus-4-8 \
     --robot-config robots/franka/config/example.yaml

Use ``--vla-endpoint`` for an existing inference service, or configure
``vla.model_path`` / ``--vla-model-path`` for a policy managed by RPent.
Without either, analytic motion and gripper tools remain available, but
``vla_grasp`` raises a runtime error.

Tools and Artifacts
-------------------

The extension exposes ``view_env_state``, ``view_camera_meta``, ``move_delta``,
``rotate_delta``, ``open_gripper``, ``close_gripper``, and ``vla_grasp``.
Mutating tools capture robot state, wrist and external RGB images, optional
aligned depth arrays, and camera metadata in RPent's central ``EnvState``.

Safety
------

Keep an operator at the emergency stop. Validate task ``0`` with very small
motions before attempting a grasp. Stop when camera/state results disagree,
when the requested motion is not reached, or when any calibration is uncertain.

.. _franka-flash:

Franka Flash plans (task cards)
--------------------------------

Single and dual Franka support ``--planner flash`` using a reviewed version-1
JSON plan. A plan records primitive order and motion intent; Molmo selects a
pixel in a fresh camera image for each translation. Existing calibrated depth
projection converts it into robot coordinates. No planning model is called.

The stored translation offset is the demonstrated **actual TCP endpoint**
minus the demonstrated anchor position. Replay adds this offset to the newly
localized anchor and subtracts the current TCP position to obtain the move.
Action order is fixed; interpolation remains the existing controller's responsibility.

First configure the robot and ``perception.calibration`` using the setup above,
start a Molmo service, and record a successful run. Review ``states.json`` and
write ``annotations.json`` keyed by the source step number::

   {
     "1": {"intent": "approach the cup rim", "phrase": "visible cup rim", "camera": "third_person"},
     "2": {"intent": "align the gripper", "rotation_mode": "relative"}
   }

Every translation needs a semantic anchor; every rotation needs an intent and
``relative`` or ``fixed`` rotation mode. Single Franka uses ``third_person`` or
``wrist``; dual Franka uses ``base``, ``d455``, ``left_wrist`` or ``right_wrist``.
The selected view must have depth and valid calibration. Keep each recorded
translation within 0.20 m and each rotation within 0.35 rad.

Generate a plan offline from the reviewed recording (Molmo must be reachable)::

   python -m robots.franka.flash.generate \
     --robot franka --task franka_t0 \
     --robot-config /path/to/robot.yaml \
     --run-dir /path/to/successful-run --annotations annotations.json \
     --molmo-endpoint http://localhost:9000 --destination plan.json

Confirm the source success when prompted. The generator rejects unsupported
commands and does not overwrite an existing destination. It stores hashes of
the robot configuration and calibration files. New recordings save
``recording_fingerprint.json``; generation rejects missing fingerprints or
configuration/calibration changes since recording before localizing anchors.
Re-record after such changes; older recordings without provenance cannot be used.
Replay also checks the plan against the current files. Known observation/verdict
records and an initial confirmed scene reset are excluded from the plan; resets
after task actions are rejected to prevent combining attempts. Dual Franka uses ``--robot dual_franka --task dual_franka_t0``.

Replay from a dedicated operator terminal::

   rpent --robot franka --planner flash --task-id 0 \
     --robot-config /path/to/robot.yaml --flash-plan plan.json \
     --molmo-endpoint http://localhost:9000

For dual Franka, use ``--robot dual_franka`` and the corresponding plan/config.
Configure the runtime as in the robot setup guide; single-arm plans with
``vla_grasp`` require a configured checkpoint or ``--vla-endpoint``.
Replay asks before driver initialization
(which may reset the robot), before execution, and for the final task verdict.
Do not use ``--interactive``, ``--dashboard`` or ``--explore`` with this mode.

Invalid pixels/depth, violations of enabled workspace bounds, excessive
motions, and primitive errors stop replay. Left-arm workspace bounds are checked in the left-base
frame. A successful RPC does not certify task success: the final operator
verdict determines the result. ``flash_outcome.json`` and
``flash_recipe.jsonl`` record the outcome and issued actions.

Only reviewed v1 plans are supported. Experimental supervised v2 plans,
stage splicing, reference-image selection and historical-point reuse are not
part of this interface. These commands require robot-specific installation and
operator validation; offline unit tests do not establish real-robot success.

.. _optional-agent-grounding-fallback:

Large model agent assistance for point selection in Flash mode
--------------------------------------------------------------

In Flash mode, an agent can retry point selection when Molmo cannot find the
target, selects a pixel with invalid coordinates or depth, or its request fails.

When enabled, RPent first captures a fresh observation, then asks the agent to
retry once on the same object part. If that attempt also fails, replay stops
without executing that motion. The next translation starts with Molmo again.

This feature is disabled by default and only applies to live replay in Flash
mode, not offline plan generation.

To enable it, add ``--grounding-agent-model`` to the replay command:

.. code-block:: bash

   rpent --robot franka --planner flash --task-id 0 \
     --robot-config /path/to/robot.yaml --flash-plan plan.json \
     --molmo-endpoint http://localhost:9000 \
     --grounding-agent-model codex:YOUR_MODEL

You can use Astra or another large model already supported by RPent to improve
the point-selection success rate. Replace ``YOUR_MODEL`` with the model name;
the model must support images and structured output.
For dual Franka, use ``--robot dual_franka`` with its plan and robot configuration.

See :doc:`../guides/configure_planner` for model login and API setup.
Use ``codex:model`` for Codex CLI or ``provider:model`` for an API model.
Add ``--grounding-agent-base-url`` if you need to override the model endpoint.

Codex reuses your model/provider settings and file-based login to run the
fallback agent. It does not load your MCP servers or plugins. If an enabled MCP
server is detected, the request stops before sending the image. If your login
is stored only in the OS keyring, use file-based login or set ``CODEX_API_KEY``.

Each attempt is saved in the step's ``flash_grounding.json``. Agent requests
may incur model costs. The current request timeout is 90 seconds; tokens from
agent point-selection requests are not included in the Flash planner's counts.

Remote pi0.5-DROID policy on the local Panda station
----------------------------------------------------

For the native Panda/Robotiq site profile, the existing inference service on
SSH host ``3090`` can be attached without loading its checkpoint locally.
The host must accept non-interactive SSH authentication and serve the DROID
HTTP RPC on remote loopback port ``8220``. Local port ``8220`` must be free.

.. code-block:: bash

   cd /home/chiangkaishek/RPent
   robots/franka/start_vla_tunnel.sh --start
   robots/franka/start_vla_tunnel.sh --status
   # Terminal 1: disarmed Env, without opening the hardware bridge.
   robots/franka/start_native.sh --robot-ip 172.16.0.40 --port 8770
   # Terminal 2: attach the Dashboard to the existing Env and policy.
   robots/franka/start_dashboard.sh --robot-ip 172.16.0.40

Before starting the Dashboard, copy
``robots/franka/config/planner.local.example.yaml`` to ``planner.local.yaml``,
fill in the relay ``provider``, ``model``, ``base_url``, and ``api_key``, and run
``chmod 600``. Git ignores this local file. The launcher passes the key to the
API planner only through ``OPENAI_API_KEY``, not the command line. The launcher
uses the ``openai`` provider for the OpenAI Responses API and sets reasoning
effort to ``xhigh``.

Open ``http://127.0.0.1:8771/``. The launcher passes
``--vla-endpoint http://127.0.0.1:8220``; local ``vla.model_path`` stays unset.
It does not enable motion. Confirm the actual wrist and fixed external camera
roles, start their feeds, and validate fresh observations before real execution.
A synthetic inference returning finite ``[15, 8]`` actions establishes only the
model interface, not hardware execution, calibration accuracy, or task success.
Missing views must not be replaced with zeros or duplicate feeds.

The camera area shares one viewer between live feeds and captured images/playback.
Use the left/right arrows to switch pages; selecting a historical action opens
the captured-image page. Motion controls remain available below the viewer. Use the left conversation
composer for instructions; ``/rpent-task 0 <instruction>`` starts a new task.
Tool returns have a separate, initially collapsed disclosure inside each tool
call group; expanding all tool calls does not expand their return values.

The Franka panel's **Reconnect Franka** action records the current motion state,
stops control, restarts the fixed ``rpent-native.service``, and waits for the Env
to recover. Motion is restored when it was enabled before reconnection; it stays
disabled when it was disabled or the previous state was unavailable. The normal
hardware-profile and live-feedback checks still apply. The action requires the native Env to run as
that user systemd unit.

Use ``robots/franka/start_vla_tunnel.sh --stop`` to stop only this dedicated
tunnel. The launcher never starts, restarts, or stops the remote model process.

DROID action conversion and observation horizon
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

For the native backend, ``native_control.droid_actions`` selects
``droid_measured_anchor_binary_gripper_v4`` at 15 Hz. This is an RPent
execution adaptation for the official DROID policy, not the RoboLab Stage-1
0.05-rad training codec. DROID decoding remains ``delta_q=0.2*clip(action,-1,1)``.
Each new policy row samples the current measured joints and forms
``raw_target = measured_q + delta_q`` once. Neither a previous target nor the
chunk's initial measurement is reused as the next row's anchor. The existing
``min(reference_lead_rad,max_tracking_error)`` lead bound still applies;
``reference_lead_rad`` defaults to 0.05 rad and must be in (0, 0.05]. Targets
outside the configured joint limits are still rejected. Between rows, feedback
may tighten the existing target bound, but must not reapply the row's delta.
Zero joint actions target that step's measured position, not an old residual;
they are not an immediate stop command. This is DROID measured anchoring with
local protections, not an exact replica of its original controller dynamics.

One ``vla_grasp`` owns the lease across observation, inference and all blocks.
Normal block completion holds the arm reference without stopping the gripper.
Each row in the next block samples fresh measured joints, independently of the
previous block's reference. Final completion, cancellation or faults stop
arm/gripper motion and clear reference ownership; separate primitive calls
cannot inherit it. Python checks cancellation
after inference as well as before it. The independent policy wait deadline is
``policy_wait_timeout_s`` (default 5 s, allowed (0, 30]); camera/observation latency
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

``execution_horizon`` defaults to 8 (integer 1–15), matching the OpenPI
DROID example's ``open_loop_horizon``. The model still predicts 15 actions;
the default executes only the first 8, discards the remaining 7, and re-observes
before predicting again. Eight actions take approximately 0.53 s at 15 Hz,
plus settling, observation and inference. ``vla_grasp(max_chunks=8)`` keeps its current default
(range 1–20). This version remains synchronous; it does not add asynchronous RTC
or a queue that repeats stale actions. Reports retain the last-step summary and add ``execution.policy_trace``:
one record per attempted policy row, including monotonic time, raw action,
measured joints/velocities, decoded delta, unbounded and bounded targets, the
low-level reference immediately before that row, and per-joint limiting/rejection
flags. The trace has its own task sequence and retains the last policy block
through final hold. ``dropped_total`` reports diagnostic queue overflow;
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

``python -m robots.franka.droid_shadow --help`` describes observation/action
replay without hardware control. Recorded NPZ inputs carry external/wrist RGB
and measured joint/gripper state. ``--actions`` uses saved predictions;
``--vla-endpoint`` explicitly requests model inference. Both modes only write
hypothetical targets from one captured joint state. Run offline and real
observation shadow checks before physical action validation.

Stop the Run
------------

Press Ctrl+C in the terminal to request RPent shutdown; use the hardware emergency stop for an emergency. Check the arm and gripper before shutting down services through the controller’s shutdown procedure.


Task execution and session health
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Python submits each goal, home operation, or action block once. The C++ executor
owns the 15 Hz action schedule, measured-state reference updates, arrival checks,
progress/deadline enforcement, cancellation, and final arm/gripper hold. Python
reads status at 10 Hz; it does not replay a target to keep motion alive.

The native server sends independent 5 Hz owner heartbeats. The C++ lease uses
``session_timeout_s`` from the bridge JSON (default 1 second, range 0.6–5).
Missing heartbeats stop the session; state reads and C++ execution never renew
this lease. A separate remote task-owner lease is renewed by the RPent caller
every 0.4 seconds and expires after 2 seconds. Thus a surviving native-server
thread cannot hide a disconnected caller. Normal completion releases the remote
lease only after hold; the enabled local backend then owns idle hold.

``env.cancel`` requests cancellation for the matching owner; inspect
``env.control_status`` / ``executor_task`` for the terminal result. A fault or
lost acknowledgement requires stop and explicit re-enable, not automatic retry.
Dashboard homing uses the same lease. Local Quest samples are bounded,
replaceable 0.2-second targets; C++ holds when samples stop arriving.
Rebuild the bridge before using this protocol; NativeBackend requires
``task_control_version: 1``. These offline changes do not replace operator-led
hardware validation of communication reliability.

Authorization follows RoboLab: first run the separate
``robots/franka/fix_fci_network_priority.py --robot-ip <IP> --apply`` helper with
sudo while control is stopped; then start the Bridge as the ordinary operator.
Network priorities remain at maximum FIFO (normally 99) until explicit rollback
or reboot. The Bridge only verifies these settings and never changes them.
Do not grant capabilities to the Bridge. The control thread obtains its own
FIFO priority through the operator's ``rtprio >= 99`` permission; ordinary
``priority``/nice must remain 0. The helper saves root-owned rollback records,
validates thread identity, and shares a lock with the Bridge. See
``pi05_control/README.md`` for commands and limitations.
``start_all.sh --enable-motion`` now checks these settings before starting new
components and invokes only the preparation helper with sudo when needed, then
verifies again. Interactive sudo may request a password; non-interactive startup
uses ``sudo -n`` and fails if authorization is unavailable. Ready settings and
already-enabled compatible Envs are reused without sudo; an existing disarmed
Env is checked before enabling. Startup without ``--enable-motion`` does not
request sudo. Never run the whole launcher as root. Highest priority does not
establish a communication fix.

To restore network priorities automatically after reboot, install
``robots/franka/install_network_priority_service.py --robot-ip <IP>`` with sudo.
It installs a root-owned standalone helper and enables
``rpent-fci-network.service`` for the next boot, without changing current
priorities or starting motion. The service rediscovers current kernel threads
after the network is ready, then reuses the preparation/backup checks. It does
not execute workspace code as root. Check service logs after reboot; Bridge
startup still verifies live priorities. Disable the service to stop future
reapplication, then use a current-boot backup for explicit rollback. Reinstall
after changing the helper or robot IP; see ``pi05_control/README.md``.
