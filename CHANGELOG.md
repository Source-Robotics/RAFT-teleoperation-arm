# Changelog

## Unreleased

- **BOM: the connector for the splitter boards and the small parts.** The 5264-type 3-pin connector has its shop link and a
  picture: the one with straight pins. New rows: three loose servo cables, cable ties, cloth tape, spiral wrap and
  double-sided tape.
- **No switch in the servo power.** The guides, the BOM and the safety page no longer ask for a switch in the + lead to
  the TTLinker: +5VP (EXT1 pin 3) goes straight to VIN, and pulling the network cable is the only hard stop. On the
  table, for the servo IDs, USB is unplugged before a servo is plugged in or out; the firmware is flashed with no servo
  connected. Over PoE the board and the servos start together.
- **Assembly drawings.** Step 1b shows the four printed ESP32-POE2 spacers (`STEP files/Spacer.STEP`). Step 2a shows the Shoulder open,
  and step 2b shows the lid going on after the J2 servo and horn.
- **Assembly order.** Screw each servo into its housing first, then fit its horn with the supplied centre screw. J2 is
  the exception: its horn goes on the loose servo.
  The ESP32-POE2 and Base go into the case immediately after the J1 servo. The assembly drawings and BOM identify
  the supplied mounting screws and the M2 screws of each horn: four supplied ones, three at the Gripper handle, and
  4 × M2 × 10 (not supplied) at the Gripper trigger. Step 1a adds the J1 stop screw.
- **The guides describe RAFT as a PoE device only.** USB is needed once, on the table, for the servo IDs and the first
  firmware: there EXT1 pin 5 (+5V) feeds one servo at a time (tried with one servo, 2026-12-29).
  Everything after that runs on PoE: the test of all seven servos on the web UI's Servos page, the bus timing on the
  Health page, calibration, first torque and updates. The separate servo supply is gone from the BOM, with its picture,
  and from the bring-up guide, the assembly manual and the safety page. The J2 spring is no longer optional and goes on before the first
  start of the built arm.
- **The side of J1's zero.** The bring-up guide (step 8) and the calibration guide (section 1) say which of J1's two
  stops to use: the one it reaches turning clockwise seen from above, -97.49 deg.
- **Left- or right-hand handle.** Settings, This arm, Handle (`set_hand`): a left-hand arm is the right one's mirror
  image, with the Gripper handle printed mirrored; the Gripper trigger is the same on both sides and fits both hands
  (assembly manual, step 8). The firmware
  turns the trigger servo the other way round, uses the mirrored handle and trigger hinge in the gravity model and
  asks for the trigger's stop again; the 3D view draws them mirrored. Stored in a byte that was reserved before, so
  saved settings load as right-handed. Tested in the simulators, not yet on a left-hand arm.
- **New base, shoulder and upper arm in the models** (SolidWorks export of 2026-11-29). A housing under the old
  base plate holds the ESP32-POE2, so the arm stands on a face 47 mm below the base frame; the base's mass
  properties are the export's (216.90 g, solid density). The shoulder (47.30 g) and the upper arm (18.83 g) take the
  export's change on top of the PDF's figures; the kinematics are unchanged. The simulators' floor, the web UI's
  floor and shadow, the URDF viewer and the README pictures follow; robot_descriptions builds RAFT's packages from
  the same model.
- **STEP files of 2026-12-02** for every part, the same parts as the models. The base's three printed parts are
  named as in the files: the Electronics case holds J1's servo with the ESP32-POE2 under it, the Base under the case
  is what the arm stands on, and the Electronics lid closes the case (`Base_lid.STEP` is gone; `Elbow_llid.STEP` is
  now `Elbow_lid.STEP`). The Shoulder lid has a small change inside that the models do not have; it moves only with
  J1, whose axis is vertical, so the gravity model does not change. The print table holds for the new parts (it still
  calls the Electronics case and its lid Base and Base lid). The two 3MF bundles, which held older parts, are removed:
  print from the STEP files.
- **Assembly manual and BOM for the new base.** Step 1b fixes the ESP32-POE2 under the Electronics case with
  4 × M3 × 8, its parts facing down. Step 1c adds the Base under it (4 × M3 × 8 through the case's floor). Step 9 closes
  the Electronics lid with 4 × M3 × 8. Every picture is rendered again from the new model;
  `tools/render_assembly.py` takes the board from the base's mesh and draws these screws at the holes in the CAD. BOM: 25 M3 × 8 (22 used, five of them stop screws with a socket head), 23 supplied M2 and
  4 × M2 × 10 (the board's three M2 are gone), an M3 brass insert for the J2 spring's eye screw, the ESP32-POE2's picture and its user manual in `datasheets/`.
- **Olimex ESP32-POE2.** The `main_poe2` build (and `main_poe2_ota`, `test_ethernet_poe2`) sets the Ethernet up for
  the ESP32-POE2, whose WROVER-E module keeps GPIO16/17 for its PSRAM and clocks the PHY from GPIO0. The `main` build
  stays as it was for the first arm's ESP32-PoE. The boot log and the web UI's hello name the board. Wiring on the
  EXT1 header, with the servos powered from the board's +5VP (5 V, 1.5 A from PoE) and the power budget: bring-up
  step 2. Runs on the rebuilt arm (2026-12-01): all seven servos on +5VP at 5.3 to 5.5 V, no missed reads. Telling
  the boards apart by the PSRAM, as first written, failed on that board and left its Ethernet down.
- **The Calibrate page shows each joint's way to its stop.** While "Zero at the stops" is open, an amber see-through
  copy of the parts the chosen joint moves swings from standby to the stop and back in the 3D view (the trigger from
  open onto the handle's face), hanging on the arm as drawn. "Show only the amber arm" hides the real arm and draws
  the whole arm faintly at standby with the moving part bright; the real arm comes back while a capture runs.
- **A network update that breaks off no longer blocks torque** until a restart: the arm is set limp and torque can go
  on again. It waits 5 s instead of 1 for each piece of an update (several updates broke off at 5-49 % on 2026-12-01).
- **Silent servos no longer starve the board.** With a servo silent (its supply off or a dead
  lead) every control tick waited for its reply and then retried it, longer than the 4 ms tick, so the control task
  never slept: the serial console stopped mid-line and the network could not come up at boot. A servo that misses
  25 reads in a row now counts as gone: the tick neither waits for nor retries it, and every 100 ms it waits for all
  seven again to see a servo come back. The Arduino network events run on core 0 (`-DARDUINO_EVENT_RUNNING_CORE=0`),
  and the control task pauses 1 ms if it has not slept for 25 ticks. Tested in the simulators, not yet on the arm.
- **J1's range is -97..134 deg** (was +-180): Move, its slider and replays could drive it into its stop screw at full
  current. J1 stops at both sides of that screw's head, at -97.49 deg and at about +136.5 deg in the CAD. The same range
  places J1's haptic barriers in teleoperation, and PAR6's J1 outside it is reported before anything moves. J1 is still
  zeroed at its stop. Saved settings need no change; a range measured with `calib_range` stays. Tested in the
  simulators, not yet on an arm.
- **The trigger's move range is -90..0 deg** (was -90..+90): Move, its slider and replays could drive it into the
  handle's face at full current. Settings saved with the old trigger placeholders (open 0, closed 60 deg) load with
  the new ones (open -40, closed 0).
- **Fixes from a review of the firmware and the web UI:**
  - The LIMP button works while a confirmation or the search box is open (the first click only closed the box).
  - `scope_read` with a negative `n` crashed the board.
  - A running servo position test now blocks every command that switches torque on (move, rest, teleop_start,
    replay_start, calib_torque, calib_spring), not only `mode`; stopping the test later left that joint limp under a
    running move. `mode` is refused while a calibration runs.
  - `clear_fault` no longer resets the missed-read counts, so a servo that is still silent keeps torque refused.
  - The leader frame's time (`tUs`) wraps every 71.6 min like `micros()`; it stuck at its maximum after 71.6 min.
  - Console shorthand: `teleop_start 192.168.1.20`, `stream <host>` and `set_name <name>` take the argument as text
    (an IP went out as a number), on the serial console and in the web UI's Console. A command line too long for the
    buffer (serial 299 characters, TCP 511) is refused instead of cut and run.
  - Web UI: after a reconnect the spring list showed "No spring" (Apply then removed the spring) and the Move sliders
    jumped to 0; both follow the arm again. A dropped connection dims the panels and says the values are the last
    ones received. A failed Plots capture frees its buffer on the arm. A tab opened in the background no longer
    streams at full rate. The Drive page names the new damping defaults.
  - The web server's handshake no longer reads past its buffer on an over-long WebSocket key.
  - The web UI's system figures (`sys.heap`) include `largest`, the largest free internal block (measured at most
    every 10 s), to tell a fragmented heap from a full one.
  - CI builds `main_poe2` too.
- **Published joint ranges** (`firmware/tools/sim/model/raft_reference.json`, which robot_descriptions builds RAFT's
  packages from): J1 runs from its stop, -97.49 deg, to +134. It stops on both sides at the head of its stop screw;
  the other side is at about +136.5 deg in the CAD, and the range ends 0.5 mm before it. The trigger runs from -90 deg (the
  firmware's move range; nothing in the CAD stops it opening that far) to its stop, 0.4. They were -136.28..+136.28
  (a mirrored guess) and -39.63..0. The web UI's demo mode shows the same ranges. robot_descriptions takes them in
  its next release.
- **J1's stop is at -97.49 deg** (was -136.28): the stop screw on the new base, from the CAD. Catch J1 at its stop again
  after this update. The stop angles and their pictures: `firmware/docs/stops/`.
- **The trigger's stop is the handle's face.** Squeeze it flush against the face to capture it; it reads 0.4 deg there
  (the CAD's contact) and opens toward negative angles, as in the model. It was 39.63 deg, measured from the trigger
  standing upright, so the 3D view drew a trigger captured at the face 39 deg inside the handle. Catch the trigger at
  its stop again after this update. The teleoperation placeholders follow: open -40 deg, closed 0.
- **New damping defaults in Gravity mode**, tuned on the rebuilt arm with the J2 spring: J1 0.015, J3 0.08, J5 0.04,
  J6 0.03 and the trigger 0.055 Nm s/rad (were J5 0.03, J6 0.02, trigger 0.035); J2 and J4 none.
- **BOM, J2 counterbalance:** the line is a 0.5 mm braided Kevlar (aramid) line, 80 lb (AliExpress), tied to
  an M3 eye screw (Amazon.de, pack of 50) in the Shoulder's post, with a rendered picture (`BOM reference
  images/eye_screw.png`). It runs through the printed eyelet on the Upper arm; the ceramic thread guide and the PTFE
  slice stay as alternatives there.
- **BOM and assembly manual: chaining the servos.** Three of the breakout (splitter) boards from the servos' boxes
  chain the servos; each needs one more 5264-type 3-pin connector soldered on (a new BOM row: 3 connectors).
- **The BOM's AliExpress springs in the Calibrate page's spring list** (0.8 x 6 x 35 mm first, 790 N/m estimated;
  `calib_spring` corrects the rate on the arm).
- **The boot no longer halts when a servo is missing.** After 10 s it goes on with torque off and the fault "servo J4
  not answering at boot", so the network, the web UI and network updates work and show what is missing, also on PoE
  without a console. Torque and teleoperation stay refused until every servo answers and the fault is cleared.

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
