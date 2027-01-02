# Assembling RAFT

From printed parts to a wired arm, in order. The parts list is in [`BOM.md`](../BOM.md). The
[bring-up guide](../firmware/docs/bringup.md) has the servo IDs and the firmware, which come first, on the table. After
the last step it takes over again: calibration at the stops, first torque.

![The parts of RAFT](images/00_arm.png)

## Before you start

- **Print the 12 parts** with the settings in the [print table](../3D%20print%20files/RAFT%20Teleop%20Arm%20Print%20Table%20-%20Sheet1.pdf),
  and remove all support material: Electronics case and its lid, Base, Shoulder and its lid, Upper arm, Elbow and its
  lid, Lower arm, Wrist, Gripper handle, Gripper trigger. The firmware's gravity model expects the masses in that
  table, and they hold for the parts of 2026-12-02. The table still calls the Electronics case "Base" and its lid
  "Base lid"; the Base under the case is not in it: print it with the same settings (it does not move, so its mass
  does not matter). Print from the [STEP files](../STEP%20files): PrusaSlicer, Bambu Studio and OrcaSlicer open them
  directly.
- **Print four ESP32-POE2 mounting spacers:** [`Spacer.STEP`](../STEP%20files/Spacer.STEP), 3 mm high.
- **Number the servos first.** All seven servos share one bus, so each needs its own ID, 0 to 6. Set them on the table,
  before they go into the arm: follow [bring-up step 3](../firmware/docs/bringup.md#3-check-the-servo-ids), one servo at
  a time, and put a label with its joint on each servo's lead. Then
  [load the firmware](../firmware/docs/bringup.md#4-flash-and-watch-the-boot) and
  [test all seven over PoE](../firmware/docs/bringup.md#6-open-the-web-ui-and-read-the-servos). USB is needed only for
  the IDs and the firmware; the arm itself runs on PoE.

  | Joint | J1 base | J2 shoulder | J3 elbow | J4 | J5 | J6 | J7 trigger |
  |---|---|---|---|---|---|---|---|
  | Servo ID | 0 | 1 | 2 | 3 | 4 | 5 | 6 |

- **Tools.** Screwdrivers for the M2 and M3 screws and for the screws that come with the servos, and a 2.5 mm hex key
  for the stop screws.

## How it goes together

Use this order at each joint.

1. Fit the servo into the printed housing. Use the four mounting screws supplied with the servo to secure its body. The
   horn is not on yet, so the screwdriver stands straight.
2. Attach the horn to the servo with the supplied centre screw.
3. Fasten the next printed part to the horn with the four supplied M2 screws (4 or 5 mm). The Gripper handle takes three.
   The Gripper trigger takes 4 × M2 × 10, which are not supplied with the servos.

J2 is the exception: its horn goes on first, while the servo is still loose, because in the Shoulder the centre screw is
out of reach.

| Joint | Servo ID | Servo sits in | Its horn carries |
|---|---|---|---|
| J1 | 0 | Electronics case | Shoulder |
| J2 | 1 | Shoulder | Upper arm (lower end) |
| J3 | 2 | Elbow | Upper arm (upper end): the elbow turns about it |
| J4 | 3 | Elbow | Lower arm |
| J5 | 4 | Lower arm | Wrist |
| J6 | 5 | Wrist | Gripper handle |
| J7 | 6 | Gripper handle | Gripper trigger |

**Stop screws.** Each joint has a mechanical stop at the end of its range. J1 stops on both sides at its stop
screw: the Shoulder runs into the screw's head either way. The calibration uses the side reached turning clockwise
seen from above. The trigger stops against the handle's face; the other joints stop where a part runs into its neighbour
or into a stop screw. There are five M3 × 8 stop screws with a socket head (steps 1a, 2b, 4a, 5b and 6b). Where each stop is:
[`firmware/docs/stops/`](../firmware/docs/stops/README.md).
The firmware knows the angle of every stop (`firmware/src/main/arm_design.h`), and the calibration captures each
joint's zero against it. So:
- Screw every stop screw fully home before the calibration, and leave it that way.
- A stop screw that sits differently moves that joint's zero. If you replace or loosen one, capture that joint's zero
  again.

**Any horn angle works:** the calibration at the stops finds each joint's zero after assembly. Assemble in or near
the **standby pose**, as in the picture above: upper arm vertical, forearm level and pointing forward, wrist
straight, trigger flush against the handle's face.

**In the pictures:**

| Colour | Means |
|---|---|
| Green | The printed part you fit in that step |
| Dark | Servos |
| Light blue | Horns |
| Purple | Screws |
| Grey | Parts already fitted |
| Red | The ESP32-POE2, in its own colours |

A see-through part has a servo going into it. A part drawn away from the arm goes where its arrow points.

## Steps

### 1. J1 servo, ESP32-POE2 and Base

**1a.** Fit the J1 servo (ID 0) into the Electronics case using its four supplied mounting screws. Then attach its horn
with the supplied centre screw. Screw the M3 × 8 stop screw into the small round post beside the horn, as
far as it goes; the picture does not show this screw. Route the servo cable down into the controller space.

![Step 1a. J1 servo with the horn fitted in the Electronics case](images/01_base.png)

**1b.** Turn the Electronics case over to reach its underside. Put one printed spacer between the ESP32-POE2 and
the case at each mounting hole. Fit the board with its components facing down in the finished arm and its Ethernet
jack towards the rear. Use 4 × M3 × 8. Each screw goes through the board and spacer and cuts its thread in the case.

![Step 1b. Put four printed spacers between the ESP32-POE2 and the Electronics case](images/01b_esp32.png)

With power disconnected, wire EXT1 to the TTLinker while the underside is accessible.
Connect the J1 lead to the servo bus. See [Wiring](#wiring).

**1c.** Put the Base under the Electronics case. Fit 4 × M3 × 8 through the four corner holes in the case floor
into the Base's walls. The arm stands on the Base. The Ethernet jack remains accessible from the rear. Leave the
Electronics lid off until the servo chain is connected and the cable routing has been checked.

![Step 1c. Fasten the Base under the Electronics case](images/01c_housing.png)

### 2. Shoulder

**2a.** Leave the Shoulder lid off. Fix the Shoulder to J1's horn with the four M2 screws supplied with the J1 servo.

![Step 2a. Attach the open Shoulder to J1's horn](images/02a_shoulder.png)

**2b.** First attach the J2 horn to the loose J2 servo (ID 1) with its supplied centre screw. Then place the servo
with the horn fitted into the Shoulder. Use its four supplied mounting screws to secure the servo body. Screw in
the M3 × 8 stop screw. Fit the Shoulder lid last with 2 × M3 × 8.

![Step 2b. Fit the J2 servo with its horn attached, then fit the Shoulder lid](images/02b_j2_servo.png)

### 3. Upper arm onto J2's horn

Hold the Upper arm upright. Fix its lower end to J2's horn with the four M2 screws supplied with the J2 servo.

![Step 3](images/03_upper_arm.png)

### 4. Elbow

**4a.** Install the J3 (ID 2) and J4 (ID 3) servos in the Elbow. Secure each servo with its four supplied mounting
screws. Then attach their horns with the supplied centre screws. Screw in the M3 × 8 stop screw. Close the Elbow with
its lid and 2 × M3 × 8.

![Step 4a](images/04a_elbow_servos.png)

**4b.** Fasten the Elbow to the upper end of the Upper arm through J3's horn. Use the four M2 screws supplied with
the J3 servo.

![Step 4b](images/04b_elbow_on.png)

### 5. Lower arm

**5a.** Fix the Lower arm to J4's horn with the four M2 screws supplied with the J4 servo.

![Step 5a](images/05a_lower_arm.png)

**5b.** Install the J5 servo (ID 4) in the Lower arm using the four supplied mounting screws. Then attach its horn with
the supplied centre screw. Screw in the M3 × 8 stop screw.

![Step 5b](images/05b_j5_servo.png)

### 6. Wrist

**6a.** Fix the Wrist to J5's horn with the four M2 screws supplied with the J5 servo.

![Step 6a](images/06a_wrist.png)

**6b.** Install the J6 servo (ID 5) in the Wrist using the four supplied mounting screws. Then attach its horn with the
supplied centre screw. Screw in the M3 × 8 stop screw.

![Step 6b](images/06b_j6_servo.png)

### 7. Gripper handle

**7a.** Fix the Gripper handle to J6's horn with three of the M2 screws supplied with the J6 servo.

![Step 7a](images/07a_handle.png)

**7b.** Install the trigger servo (ID 6) in the handle using the four supplied mounting screws. Then attach its horn with
the supplied centre screw.

![Step 7b](images/07b_j7_servo.png)

### 8. Gripper trigger onto its horn

Fix the Gripper trigger to the trigger servo's horn with 4 × M2 × 10, from below through the trigger into the horn. Any
head fits. They are not supplied with the servos: the supplied M2 screws are too short for the 6 mm of plastic here.

![Step 8](images/08_trigger.png)

**A left-hand arm.** The parts as drawn make a right-hand arm: at standby its grip points out to the arm's right.
For the left hand, print only the Gripper handle mirrored, so the grip points out to the left: the arm's mirror image.
Every other part stays as it is. The Gripper trigger is the same on both sides, so it fits both hands, and the J6 stop
screw (step 6b) lies in the mirror plane. The trigger servo then sits the other way round in its pocket. In the web UI,
set Settings, This arm, Handle to Left hand, then catch the trigger at its stop again (Calibrate).

### 9. Electronics lid

Finish connecting the servo chain and check the cable routing with power off.
Close the Electronics case with its lid and 4 × M3 × 8.

![Step 9. Close the Electronics case](images/09_base_lid.png)

**Check every joint.** With power off, move each joint gently by hand through its travel. Check that cables move
freely without rubbing or pulling.

## Wiring

The ESP32-POE2 powers the servos from PoE, all on its 26-pin EXT1 header. The full wiring, how one servo gets its power
on the table for its ID, and the power budget are in [bring-up step 2](../firmware/docs/bringup.md#2-wiring). In short:

```
  EXT1 pin 3  (+5VP, 5 V 1.5 A from PoE) ------------> TTLinker VIN
  EXT1 pin 2  (GND) ---------------------------------> TTLinker GND
  EXT1 pin 20 (GPIO32) ------------------------------> TTLinker TX1
  TTLinker RX0 --------------------------------------> EXT1 pin 18 (GPIO33)
  TTLinker servo port ---> J1 ---> J2 ---> J3 ---> J4 ---> J5 ---> J6 ---> J7 (trigger)
```

- **Power off.** Plug and unplug servo cables only with the power off: the network cable unplugged, and on the table
  the USB cable. The arm has no switch.
- **Servo plug.** 5264 3-pin: pin 1 GND, pin 2 Vcc, pin 3 signal.
- **Chaining the servos.** Each HLS3606M has a single lead. The servos are chained with three of the breakout
  (splitter) boards that come in the servos' boxes; each needs one more 5264-type 3-pin connector, with straight
  pins, soldered on before use (BOM). The wrong way round it swaps GND and the signal. Check it with two loose
  cables, one in the new connector and one in another socket: every wire must be joined to the wire of the same
  colour.
- **Slack at every joint.** Leave enough cable at each joint that it does not pull when the joint turns from stop to
  stop.
- **Connectors fully home.** Every connector must click fully home. A loose plug or a poor crimp on the signal wire
  does not stop the arm at once. It shows as missed reads on the web UI's Health page: if one servo keeps missing
  reads, check its plug and its lead first.

## After assembly

1. **Spring.** Mount the J2 counterbalance while the power is off. The arm needs it, because the servos run from PoE
   ([bring-up 2.6](../firmware/docs/bringup.md#26-power-budget-on-5vp)): [`firmware/docs/spring_mount.md`](../firmware/docs/spring_mount.md).
2. **Switch on and check the servos.** Switch the arm on over PoE
   ([bring-up step 14](../firmware/docs/bringup.md#14-running-on-its-own-poe)). All seven servos must answer on the web
   UI's Servos page, each with the ID of its joint ([bring-up step 6](../firmware/docs/bringup.md#6-open-the-web-ui-and-read-the-servos)).
3. **Zero at the stops.** Capture each joint at its mechanical stop once
   ([bring-up step 8](../firmware/docs/bringup.md#8-zero-at-the-stops)). Redo a joint only when its servo, its horn or
   its stop screw was taken off.
4. **First torque.** Go on with [bring-up step 9](../firmware/docs/bringup.md#9-first-torque-at-half-gravity).

The pictures are rendered from the arm's 3D model (the simulators' model in `firmware/tools/sim/model`) by
[`tools/render_assembly.py`](../tools/render_assembly.py). Run it again after a CAD change. The ESP32-POE2 is part of
the base's model. The model has no screws for the board, the Base or the Electronics lid: the tool draws their M3 × 8
at the holes in the CAD.
