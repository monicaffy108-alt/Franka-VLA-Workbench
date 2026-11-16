# Robot .60 end-effector configuration backup

Created 2026-11-02 for robot 172.16.0.60, Desk 4.2.2.

- `franka_hand.desk.json`: original Mechanical Data DOWNLOAD JSON. Includes mass, flange center of mass, inertia, nominal TCP, and collision model. Original selected type: Franka Hand.
- `franka_hand_readback.json` / `fci_state_before.json`: independent configured-state readback before changes.
- `target_bridge_profile.json`: original RPent RoboLab bridge profile retained at change time.
- `fci_state_after.json` / `verification.json`: applied controller values and comparison to the original bridge tolerances.
- `desk_after.png`: page reloaded after APPLY, showing the persisted Other tool settings.

## Restore after the experiment

Restore only after the actual Franka Hand has been reinstalled and external controllers have stopped. No robot control process should own FCI during configuration changes.

1. Open .60 Desk Settings > END-EFFECTOR. Deactivate FCI for editing.
2. Select Franka Hand as the end-effector type. Expand Mechanical Data.
3. UPLOAD this directory's `franka_hand.desk.json`, then inspect mass 0.73 kg, flange CoM [-0.01, 0, 0.03] m, original inertia, 0.1034 m TCP with -45 degree rotation and original collision model.
4. APPLY. Reload the page and verify persistence.
5. Restore FCI when needed and read state without enabling control. Compare m_ee, F_x_Cee, I_ee, F_T_NE and F_T_EE with `fci_state_before.json`.
6. Select a matching local controller profile before any future hardware execution. The current RPent `bridge.robolab.example.json` expects Robotiq+D405 and will not match Franka Hand after restoration.

## Applied experimental configuration

The controller was switched to Other with the saved RoboLab Robotiq+D405 mass, CoM, inertia and TCP (1.0098550544536928 kg, [0, -0.005963192692566201, 0.060715106723257514] m, 0.174 m TCP, identity rotation).
The old Desk form fails on scientific-notation inertia values. Ixz/Izx were rounded from 1.0819434088880052e-7 kg*m^2 to zero; this is below the unchanged 1e-6 bridge tolerance. All other requested dynamic fields were retained. The exact original profile is in `target_bridge_profile.json` and `../../robot60_robotiq_d405.exact.desk.json`.
The existing Franka Hand collision geometry was retained, not newly validated for Robotiq or the camera. No collision thresholds or controller gains were changed, no gripper homing was requested, and no motion was executed.
After configuration: FCI enabled, robot mode Other/Joints locked, no active errors. This is configuration verification, not proof that hold drift is fixed.
