# RAFT – Bill of Materials (BOM)

Everything needed to build **one** RAFT arm. How it goes together: [`Assembly manual/readme.md`](Assembly%20manual/readme.md).
The bench items the bring-up uses besides these are at the end.

> [!NOTE]
> If any product links are broken, unavailable, or no longer point to the correct item, please [open an issue](https://github.com/Source-Robotics/RAFT-teleoperation-arm/issues/new), send us a message on Discord, or contact us via email. You can also use the reference images to find the same or an equivalent part from another supplier. Where the pictures come from: [`BOM reference images/README.md`](BOM%20reference%20images/README.md).

---

## Servos

| Type | Quantity | Description | Link | Reference Image |
|------|----------|-------------|------|-----------------|
| FEETECH HLS3606M, 6 V, 6 kg·cm | 7 | J1 to J6 and the trigger, servo IDs 0 to 6. Each comes with its horn and screws. 20.6 g each, 25-tooth output, 15 cm lead with a 5264 3-pin plug (1 GND, 2 Vcc, 3 signal). Datasheet: [`datasheets/HL_3606_C001_datasheet.pdf`](datasheets/HL_3606_C001_datasheet.pdf) | [Link](https://www.aliexpress.com/item/1005010298067392.html)<br>[amazon.de](https://www.amazon.de/dp/B0G2S3MVMR?tag=sourcerobotic-20) | [Link](BOM%20reference%20images/HLS3606M_servo.jpg) |

---

## Screws

| Diameter / Type | Length | Quantity | Description | Link |
|-----------------|--------|----------|-------------|------|
| M2 | 4 or 5 mm | 23 used | Use the screws supplied with each servo to fasten the next printed part to its horn: 4 per horn, 3 for the Gripper handle. The Gripper trigger needs the longer ones below. Keep extra screws as spares. | |
| M2 | 10 mm | 4 | Fasten the Gripper trigger to its horn. Not supplied with the servos | |
| M3 | 8 mm | 25 | The ESP32-POE2 under the Electronics case (4), the Base under the Electronics case (4), the lids (4 on the Electronics lid, 2 each on the Shoulder and Elbow lids), the J2 spring (1, holds its hook on the Upper arm) and the 5 joint stops: a printed part stops against the screw at the joint's limit. The 5 stop screws need a socket head (DIN 912, 5.5 mm wide and 3 mm high, 2.5 mm hex key): with a lower head J6 does not stop at all and J1 stops too late. 22 used, plus 3 spare | |
| Servo mounting screws | | 4 supplied per servo | Secure the servo body in the printed housing. | |
| Horn centre screw | | 1 supplied per servo | Secures the horn to the servo, after the servo is screwed into its housing. J2 is the exception: its horn goes on first. | |

---

## Electronics

| Type | Quantity | Description | Link | Reference Image |
|------|----------|-------------|------|-----------------|
| ESP32-POE2 | 1 | Motor controller, and the servos' power from its PoE supply (+5VP: 5 V, 1.5 A; see the budget in [bring-up 2.6](firmware/docs/bringup.md#26-power-budget-on-5vp)). WROVER-E module: flash the `main_poe2` build. Not isolated: never connect USB while it runs on PoE. User manual: [`datasheets/ESP32-POE2-user-manual.pdf`](datasheets/ESP32-POE2-user-manual.pdf). (The first arm has the ESP32-PoE, WROOM-32: the `main` build) | [Link](https://www.olimex.com/Products/IoT/ESP32/ESP32-POE2/open-source-hardware) | [Link](BOM%20reference%20images/ESP32-POE2.jpg) |
| Printed ESP32-POE2 mounting spacers | 4 | One per M3 mounting screw, between the board and the Electronics case. 3 mm high: [`Spacer.STEP`](STEP%20files/Spacer.STEP). | [Assembly step 1b](Assembly%20manual/readme.md#1-j1-servo-esp32-poe2-and-base) | |
| 5264-type 3-pin connector, 2.5 mm pitch | 3 | The servos are chained with 3 breakout (splitter) boards from the servos' boxes; solder one connector on each as its missing one ([assembly manual, Wiring](Assembly%20manual/readme.md#wiring)). In the shop choose 3P and "Straight needle" (straight pins, as in the picture); the page opens with 2P. Sold in packs of 20 with plugs and crimp contacts, which you do not need here | [Link](https://s.click.aliexpress.com/e/_c2xSHIxw) | [Link](BOM%20reference%20images/5264_connector.png) |
| Loose servo cables, a 5264 3-pin plug on both ends | 3 | From the servos' boxes. TTLinker to splitter board 1, board 1 to board 2 (at least 20 cm long), board 2 to board 3 | | |
| TTLinker mini | 1 | Feetech FE-TTLinker-Mini, the half-duplex bus adapter for the servos (74HC126, 5 V logic). Datasheet: [`datasheets/TTLINKER.pdf`](datasheets/TTLINKER.pdf) | [Link](https://s.click.aliexpress.com/e/_c4Ei0eDP) | [Link](BOM%20reference%20images/TTLinker_mini.jpg) |
| Power leads | 2 | 0.5 mm² (20 AWG) or thicker, with sockets for the header pins: one from +5VP (EXT1 pin 3) to TTLinker VIN, one from GND (EXT1 pin 2) to TTLinker GND |  |  |
| PoE+ switch or injector (802.3at) | 1 | Powers the ESP32-POE2 and, through it, the servos over the network cable. The ESP32-POE2 is a class 4 device: its 25 W need PoE+ (802.3af gives 12.95 W). Olimex strongly recommends isolated PoE equipment |  | [Link](BOM%20reference%20images/PoE_injector.jpg) |

---

## Cable fixing

| Type | Quantity | Description | Link | Reference Image |
|------|----------|-------------|------|-----------------|
| Cable ties, 2.5 mm wide, about 150 mm long | 3 | One per splitter board. Not wider: the slots in the Electronics case are 3 mm wide | | |
| Cloth tape | 1 roll | Holds splitter boards 2 and 3 on the Upper arm and the Lower arm | | |
| Spiral wrap, 6 mm | about 1 m | Around the servo cables at the joints | | |
| Double-sided tape | 1 piece | Holds the TTLinker mini in the Electronics case | | |

---

## J2 counterbalance

Needed: the servos run from the ESP32-POE2's +5VP (PoE), which gives 1.5 A. Holding the arm takes up to 1.93 A without
the spring and 1.24 A with it ([bring-up 2.6](firmware/docs/bringup.md#26-power-budget-on-5vp)).

| Type | Quantity | Description | Link | Reference Image |
|------|----------|-------------|------|-----------------|
| Extension spring | 1 | 0.8 mm stainless wire, 6 mm outside, 35 mm long: pick that variant (sold in packs of 5). The 40 mm one is the softer option. The listing gives no rate: about 0.79 N/mm, measure it before fitting ([`firmware/docs/spring_mount.md`](firmware/docs/spring_mount.md)) | [Link](https://www.aliexpress.com/item/1005004052186320.html?cn=%7B%22c%22%3A%22NgewdvyPA4UybATE1782475394%22%2C%22e%22%3A%221020%22%7D&aff_fcid=0a03354edfdb4792a4dc2c3c1de7bb6d-1793893871132-05974-6mia6uv&aff_fsk=6mia6uv&aff_platform=aaf&sk=6mia6uv&aff_trace_key=0a03354edfdb4792a4dc2c3c1de7bb6d-1793893871132-05974-6mia6uv&terminal_id=6f6a07bafed64133a81ef5a35dd2a6fa&afSmartRedirect=y) | [Link](BOM%20reference%20images/extension_spring.jpg) |
| Kevlar line 0.5 mm | 0.3 m | Braided aramid (Kevlar) line, 0.5 mm, 80 lb: pick the "80LB 0.5mm" variant (15 m spool). Runs from the spring over the eyelet to the anchor | [Link](https://s.click.aliexpress.com/e/_c3DjfEWp) | [Link](BOM%20reference%20images/braided_line.jpg) |
| Eye screw | 1 | M3 × 0.5 eye screw, carbon steel, 4 mm thread (pack of 50), screwed into the brass insert in the Shoulder's post. It is the anchor: the line is tied to its ring. Keep the ring smooth: a burr frays the line. The eyelet the line runs through is not this screw but the printed hole on the Upper arm: make its edges round and smooth. A ceramic thread-guide ring or a 2–3 mm slice of 2 × 4 mm PTFE tube works there too, in a wider hole ([picture](BOM%20reference%20images/eyelet.png)) | [amazon.de](https://www.amazon.de/dp/B0CMZTY2QL?tag=sourcerobotic-20) | [Link](BOM%20reference%20images/eye_screw.png) |
| Brass insert | 1 | M3, 5 mm long, 4.5 mm outside. Melted into the hole in the top of the Shoulder's curved post, level with it; the eye screw goes into it | [Link](https://s.click.aliexpress.com/e/_c2RX6lzp) | |

---

## For the bench (not part of the arm)

What the [bring-up guide](firmware/docs/bringup.md) uses besides the parts above.

| Type | Quantity | Description | Link | Reference Image |
|------|----------|-------------|------|-----------------|
| Jumper wires, female to female | 1 set | For the EXT1 header pins (bring-up 2.3) | | |
| USB-C cable | 1 | With data lines. Only for the servo IDs (the `set_id` tool) and the first firmware, on the table: there it also powers the ESP32-POE2 and one servo at a time (bring-up 2.2). Never together with PoE | | |
| Ethernet cable | 2 | One from your router to the PoE+ switch or injector, one from there to the arm. The router (DHCP) gives the arm its address; the PC is on the same network | | |
| Multimeter | 1 | For the checks before the first power-up (bring-up 2.5) | | |
| Resistors, 1 kOhm and 2 kOhm (optional) | 1 each | A divider that brings the TTLinker's RX0 line down to 3.3 V for GPIO33 (bring-up 2.1) | | |
| 74AHCT125 buffer (optional) | 1 | Only if the servos do not answer 5 of 5 pings: it lifts GPIO32's 3.3 V signal to the TTLinker's 5 V (bring-up 2.1) | | |

---

> **Note:** Equivalent parts from other suppliers may be used as long as specifications match.
