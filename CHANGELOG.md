# Changelog

## Unreleased

- **Left- or right-hand handle.** Settings, This arm, Handle (`set_hand`): a left-hand arm is the right one's mirror
  image, with the Gripper handle and the Gripper trigger printed mirrored (assembly manual, step 8). The firmware
  turns the trigger servo the other way round, uses the mirrored handle and trigger hinge in the gravity model and
  asks for the trigger's stop again; the 3D view draws them mirrored. Stored in a byte that was reserved before, so
  saved settings load as right-handed. Tested in the simulators, not yet on a left-hand arm.
- **New base, shoulder and upper arm in the models** (SolidWorks export of 2026-11-29). A housing under the old
  base plate holds the ESP32-POE2, so the arm stands on a face 47 mm below the base frame; the base's mass
  properties are the export's (216.90 g, solid density). The shoulder (47.30 g) and the upper arm (18.83 g) take the
  export's change on top of the PDF's figures; the kinematics are unchanged. The simulators' floor, the web UI's
  floor and shadow, the URDF viewer and the README pictures follow; robot_descriptions builds RAFT's packages from
  the same model. The print files still have the old parts.
- **Assembly manual and BOM for the new base.** Step 9a fixes the ESP32-POE2 under the Base with 4 × M3 × 8, its
  parts facing down; 9b adds the Housing under it (4 × M3 × 8 through the Base's floor); step 10 closes the Base lid
  with 4 × M3 × 8. Every picture is rendered again from the new model; `tools/render_assembly.py` takes the board
  from the Base's mesh and draws these screws at the holes in the CAD. BOM: 25 M3 × 8 (20 used), 33 M2 (the board's
  three M2 are gone), the ESP32-POE2's picture and its user manual in `datasheets/`.
- **Olimex ESP32-POE2.** The `main_poe2` build (and `main_poe2_ota`) sets the Ethernet up for the ESP32-POE2, whose
  WROVER-E module keeps GPIO16/17 for its PSRAM and clocks the PHY from GPIO0; it tells the board by its PSRAM, so
  it also runs on an ESP32-PoE. The `main` build stays as it was for the first arm's ESP32-PoE. The boot log and the
  web UI's hello name the board. Wiring on the EXT1 header, with the servos powered from the board's +5VP (5 V,
  1.5 A from PoE) and the power budget: bring-up step 2. Built, not yet run on an ESP32-POE2.

## 1.0.0 (2026-11-04)

The first release of RAFT with its software. Everything below has run on the first arm, except where it says
simulation.

- **Firmware for the Olimex ESP32-PoE.**
  - 250 Hz control loop on its own core, woken by a hardware timer, with a pipelined servo bus.
  - Gravity compensation, with friction compensation for holding and damping per joint.
  - Hold in the servos' own position mode, and moves to a pose. Rest parks the arm lying back, the way it rests limp,
    and turns the torque off.
  - Calibration at the mechanical stops; settings in flash.
  - A strict boot: torque stays off until all seven servos answer.
  - Short servo dropouts ridden through; 200 ms of silence goes limp.
  - A servo that answers again after its supply was off is read within half a turn of zero, as at power-up, so a
    joint turned by hand meanwhile is not a full turn off.
  - Updates over the network.
  - An arm name for several arms on one network: raft-*name*.local, and the name in the web UI's header and tab.
- **Teleoperation of PAR6** through its RCB runtime, tested in simulation only, not yet on a real PAR6.
  - Real RTI at 250 Hz or SOFT_RTI, with a filter on the targets sent.
  - Hold PAR6 (a clutch), realign, precision, joint locks and guides.
  - Haptic walls at the joint limits, and optional contact force feedback.
- **Web UI served by the arm.**
  - A 3D view of the real arm in the model's colours (printed parts, servos, horns, screws), with a joints table,
    a live plot and a console under it.
  - Pages: Drive, Teleop, Calibrate, Servos, Settings, a 250 Hz capture (Plots) and loop and bus health.
  - Search with Ctrl K.
  - The status is sent when it changes, plus a binary health message once a second.
- **Robot models in [robot_descriptions](https://github.com/Source-Robotics/robot_descriptions)**, like PAR6's and PAROL6's
  ([model guide](raft_description/README.md)).
  - A MuJoCo and a URDF / ROS 2 package with PAR6's joint names, built there from
    `firmware/tools/sim/model/raft_reference.json`, which the firmware's model generator writes.
  - Coloured printed parts, servos, horns and screws from the shared palette; joint ranges from the measured stops
    and a sweep of the CAD; `home` and `parked` (the rest pose) keyframes. CC BY 4.0.
- **PC tools:** a MuJoCo simulator of the arm, an emulated PAR6, the web UI against the simulator, unit tests and
  browser tests.
- **Hardware:** STEP and print files, the BOM, and an assembly manual with a picture for every step.
