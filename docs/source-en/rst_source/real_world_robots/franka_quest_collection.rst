Franka Quest 3 Data Collection
==============================

This workflow uses the Open-Teach Meta Quest 3 application to command the
Franka at ``172.16.0.60`` while RPent records synchronized RGB-D observations
from the local Kinect V2 and wrist-mounted D405. The robot controller remains
RPent's native pi0.5/RoboLab bridge; Open-Teach supplies the Quest protocol and
RoboLab's collection package supplies the append-only HDF5 writer.

The two external repositories are pinned rather than copied into RPent. RPent
checks both commits and the Quest APK SHA-256 before every session. The RoboLab
repository does not publish a repository-wide source license, so its Python
writer is loaded from the pinned local checkout at runtime.

Prerequisites
-------------

Complete the native Franka setup in :doc:`franka` first. In particular:

* The workstation must reach the arm at ``172.16.0.60`` through the Franka
  control interface.
* ``robots/franka/config/robot3.yaml`` must identify the installed Robotiq,
  D405 serial ``262422273537``, Kinect V2 serial ``277805633947``, and reviewed
  calibration files for this station.
* The bridge hardware profile must match the physical arm. ``--enable-motion``
  does not bypass its tool, payload, or live-feedback checks.
* An operator must remain at the emergency stop. Remove people and obstacles
  from the reachable workspace for the first test.

Install the Franka extra, then fetch the exact external revisions:

.. code-block:: bash

   uv sync --extra franka
   scripts/fetch_vr_collection_sources.sh

The fetch script creates ignored checkouts under ``third_party/`` and verifies:

* RoboLab collection commit
  ``ff8d0c428b436413d22a69a3bd073dcff1c08ecd``;
* Open-Teach commit ``32a7d44b33953066ff27312a7b2b4c294f4f52c5``;
* ``VR/APK/SingleArmBot.apk`` SHA-256
  ``5a4547e24d4bd20b9b54ee19fdba6c858ab945bbb4730427d56a1c650ee93b98``.

Install the Quest application
-----------------------------

Enable Developer Mode and USB debugging for the Quest 3. Install Android
platform-tools (the package is commonly named ``adb``), connect one authorized
headset, and run:

.. code-block:: bash

   robots/franka/install_quest_apk.sh

The installer refuses to proceed unless the APK hash matches and exactly one
authorized Android device is present. SideQuest can install the same pinned APK
when ``adb`` cannot be installed from the workstation package manager.

Configure the Quest network
---------------------------

The headset connects to the **workstation**, not directly to the robot. Put the
Quest and the workstation's Wi-Fi/LAN interface on the same network. In the
Open-Teach application, open **Menu**, choose **Change IP**, and enter the
workstation address reachable from the Quest. Do not enter ``172.16.0.60``
unless the Quest is actually routed onto the Franka control subnet.

Find the workstation addresses with:

.. code-block:: bash

   ip -4 -brief address

Allow inbound TCP on the Quest-facing interface for these fixed APK ports:

.. list-table::
   :header-rows: 1

   * - Port
     - Direction
     - Data
   * - ``8087``
     - Quest to workstation
     - 24 right-hand keypoints
   * - ``8095``
     - Quest to workstation
     - High/low translation resolution
   * - ``8100``
     - Quest to workstation
     - Arm continue/pause state
   * - ``10505``
     - Workstation to Quest
     - 640 x 360 dual-camera JPEG preview

The local camera services remain loopback-only on ``127.0.0.1:8765`` (D405)
and ``127.0.0.1:8766`` (Kinect). Do not expose those HTTP endpoints to the
headset network.

Check sources and cameras without motion
----------------------------------------

Run the inspection before every first session after a camera, calibration, or
source change:

.. code-block:: bash

   robots/franka/start_vr_collection.sh \
     --task inspect \
     --collector operator \
     --inspect

This command does not connect to FCI or enable motion. It verifies source
provenance, camera identity, intrinsics, calibrated resolution, aligned depth,
freshness, and a Kinect/D405 pair. Healthy existing camera services are reused.
When a loopback endpoint refuses the connection, RPent starts the configured
service and stops only that owned process on exit.

Test the Quest stream without motion
------------------------------------

After installing the APK and configuring its workstation IP, validate the
headset protocol before opening FCI:

.. code-block:: bash

   robots/franka/start_vr_collection.sh \
     --task quest-smoke \
     --collector operator \
     --quest-smoke-test

Select **Stream** in the Quest application and confirm that its dual-camera
preview is live. The command waits up to 60 seconds for hand data, then requires
the keypoint sequence to keep advancing for 5 seconds. It never enables the
bridge or commands the arm. A successful JSON report has
``motion_enabled: false`` and includes ``quest_stream.new_frames``. This check
catches the supplied APK's possible first-frame stall before physical control
is considered.

Run a collection session
------------------------

Start the workstation process first:

.. code-block:: bash

   robots/franka/start_vr_collection.sh \
     --task "pick up the plug" \
     --task-id plug \
     --collector operator \
     --enable-motion

The process binds the Quest sockets on all workstation interfaces, starts the
dual-camera preview, explicitly enables the hardware bridge, and reserves
the single robot command stream. It initially holds the measured arm and
gripper state.

In the Quest application, enter the workstation IP and select **Stream**. Use
the left-hand gestures from Open-Teach:

.. list-table::
   :header-rows: 1

   * - Left-hand pinch
     - Border
     - RPent behavior
   * - Middle finger
     - Blue
     - Absolute arm mode. RPent latches the current hand and robot poses before
       allowing motion.
   * - Index finger
     - Green
     - Relative/hand-only mode. RPent holds the robot and invalidates the old
       pose baseline.
   * - Ring finger
     - Red
     - Pause. RPent holds the robot.
   * - Pinky finger
     - Black
     - Resolution selection. Choose High or Low; RPent holds until blue arm
       mode is entered again.

The right thumb-to-index distance continuously controls Robotiq aperture. A
fresh blue-mode baseline is required after every pause, relative mode, stale
Quest stream, or resolution menu. This prevents an old hand pose from causing
a jump when control resumes.

The terminal controls episode recording independently of teleoperation:

.. list-table::
   :header-rows: 1

   * - Key
     - Action
   * - ``r``
     - Start recording after blue arm mode is calibrated and both cameras are
       fresh.
   * - ``e``
     - End the trial, hold the arm, and enter review.
   * - ``s``
     - Save the reviewed trial as a successful episode. The arm remains held
       while asynchronous HDF5 storage drains.
   * - ``d``
     - Discard the reviewed trial.
   * - ``q``
     - Abort unsaved data, hold, stop the bridge session, and exit.

Start with the arm unloaded and use small hand motions. The checked-in station
limits each command step to 1 cm and 0.05 rad, limits the pose to 20 cm per axis
and 1 rad from the current blue-mode baseline, and preserves bridge joint
limits. These bounds do not define a collision-free workspace and do not
replace the emergency stop.

Recorded data
-------------

Successful episodes are written under ``data/franka_vr``. Discarded and
incomplete trials are not published. Each HDF5 file contains:

* ``images/main`` and ``images/wrist``: letterboxed 224 x 224 RGB ``uint8``;
* ``depth/main`` and ``depth/wrist``: native-resolution ``uint16`` millimeters;
* measured ``q`` and ``gripper_width`` plus the bridge-acknowledged
  ``q_target`` and ``gripper_command_width``;
* camera receive, ready, source-clock, and frame identifiers;
* ``quest/keypoints``, source sequence, host receive time, resolution mode, and
  thumb-index pinch distance;
* both upstream commits, the APK hash, robot IP, and serialized camera
  contracts as file attributes.

Only bridge-acknowledged commands are eligible for recording. Camera frames are
selected from history at the audited robot-state observation time, must be no
more than 200 ms old, and must be within 80 ms of each other. This is host-time
pairing, not hardware exposure synchronization.

Troubleshooting and validation boundary
---------------------------------------

If the Quest has no preview or keypoints, verify the workstation IP in the APK,
the four firewall ports, and that no other process owns them. If recording does
not start, first enter blue arm mode and wait for the calibration message. A
relative, paused, malformed, or older-than-250-ms Quest frame intentionally
holds the arm.

The pinned Open-Teach Unity source contains a legacy
``PushSocket.ReceiveFrameBytes()`` call immediately after sending a hand frame.
PUSH sockets do not receive replies. The supplied APK must therefore be tested
on the actual headset before motion is enabled. If streaming stops after its
first hand frame, rebuild ``SingleArmBot.apk`` from the pinned Unity project
with that receive call removed; do not change the workstation PULL socket into
an incompatible request/reply protocol.

Camera process logs are stored under the session's ``logs/cameras`` directory.
Run the fetch script again for a source revision or APK hash error. A bridge,
real-time scheduling, Robotiq, or FCI error must be resolved with the native
Franka procedure; do not bypass it in the VR adapter.

The inspection command validates the local software, both live camera streams,
and stored contracts. The Quest smoke test additionally validates sustained
keypoint delivery without motion and publishes the preview for operator
inspection on the headset. Neither check validates FCI control, physical
motion, collision clearance, calibration accuracy for a new scene, or task
success. Complete the first physical test with an operator, an empty workspace,
and the emergency stop immediately available.
