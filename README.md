<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="Photos/render_hero_dark.png">
    <img src="Photos/render_hero_light.png" alt="RAFT teleoperation arm with the handle held in front, as for teleoperation" width="100%">
  </picture>
</p>

<h1 align="center">RAFT</h1>

<p align="center">
  <b>Open-source haptic teleoperation arm: steer the robot and feel what it touches.</b><br>
  A scaled-down PAR6 on seven serial servos, run by an ESP32 on one PoE cable, with its own web GUI.
</p>

<p align="center">
  <a href="Assembly%20manual/readme.md"><b>Build guide</b></a>&nbsp;&nbsp;·&nbsp;&nbsp;
  <a href="BOM.md"><b>BOM</b></a>&nbsp;&nbsp;·&nbsp;&nbsp;
  <a href="firmware/docs/bringup.md"><b>Bring-up</b></a>&nbsp;&nbsp;·&nbsp;&nbsp;
  <a href="firmware/docs/web_ui.md"><b>Web GUI</b></a>&nbsp;&nbsp;·&nbsp;&nbsp;
  <a href="https://discord.com/invite/prjUvjmGpZ"><b>Discord</b></a>
</p>

<p align="center">
  <a href="CHANGELOG.md"><img src="https://img.shields.io/badge/status-beta-143952?style=flat-square" alt="Status: beta"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/hardware-CERN--OHL--S--2.0-143952?style=flat-square" alt="Hardware licence"></a>
  <a href="LICENSE-GPL-3.0"><img src="https://img.shields.io/badge/software-GPL--3.0-143952?style=flat-square" alt="Software licence"></a>
  <a href="https://discord.com/invite/prjUvjmGpZ"><img src="https://img.shields.io/discord/1072498136284667955?style=flat-square&logo=discord&logoColor=white&label=discord&color=292B37" alt="Discord"></a>
</p>

<div align="center">

| **6 + trigger** | **289 mm** | **505 g** | **250 Hz** | **1 cable** |
|:-:|:-:|:-:|:-:|:-:|
| servo-driven joints | reach | weight | control loop | power and data (PoE+) |

</div>

> [!NOTE]
> **Beta.** The firmware runs on the arm: gravity compensation, calibration at the mechanical stops, the web GUI.
> Teleoperation of PAR6 is tested in simulation and against the RCB runtime's protocol, not yet on the real robot.

## Project overview

<table>
  <tr>
    <td width="58%" valign="middle">
      RAFT is a compact teleoperation arm designed to control
      <a href="https://github.com/Source-Robotics/PAR6-Collaborative-Robot-Arm">PAR6</a> and
      <a href="https://github.com/Source-Robotics/PAROL6-Desktop-robot-arm">PAROL6</a> robots. It features integrated
      force feedback, allowing the operator to feel the forces experienced by the remote robot in real time.
      By size it is a scaled version of PAR6.
      <br><br>
      Seven Feetech HLS3606 serial servos drive its six joints and the trigger, in current (torque) mode. An Olimex
      ESP32-POE2 runs everything on board, with no PC in the loop.
    </td>
    <td width="42%" valign="middle" align="center">
      <picture>
        <source media="(prefers-color-scheme: dark)" srcset="Photos/render_back_dark.png">
        <img src="Photos/render_back_light.png" alt="RAFT from behind, reaching forward, the ESP32-POE2's Ethernet jack at the back of the base" width="100%">
      </picture>
    </td>
  </tr>
</table>

- **Gravity compensation:** the arm floats in the hand, with friction compensation for the servos' gears and damping
  on J1, J3, J5, J6 and the trigger.
- **Calibration at the mechanical stops:** push each joint against its stop once; the zeros survive power-offs.
- **Web GUI** on the arm itself: a 3D view of the real arm, joints, calibration, teleoperation, health, settings. Any
  browser on the network, nothing to install.
- **Bilateral teleoperation** of PAR6 through its RCB runtime: PAR6 follows the hand, and the hand feels where PAR6
  really is (a blocked PAR6 holds the arm back), with optional contact force feedback, haptic walls at the joint limits
  and a clutch.
- **Over-the-network updates** when the board runs on PoE.

## Start here

| I want to | Go to |
|---|---|
| **Build my own** | [BOM](BOM.md) · [STEP files](STEP%20files/) · [print table](3D%20print%20files/RAFT%20Teleop%20Arm%20Print%20Table%20-%20Sheet1.pdf) · [assembly manual](Assembly%20manual/readme.md) · [3D assembly manual](https://docs.source-robotics.com/assembly/raft/) |
| **Wire it and make it move** | [bring-up guide](firmware/docs/bringup.md) (wiring, servo IDs, flashing, first torque) · [J2 spring](firmware/docs/spring_mount.md) · [calibration](firmware/docs/calibration.md) |
| **Use the web GUI** | [web GUI guide](firmware/docs/web_ui.md) · [try it on a PC first](firmware/docs/web_ui.md#trying-it-without-the-arm), against a simulated arm |
| **Teleoperate PAR6** | [PAR6 link test](firmware/docs/rcb_link_test.md) · [protocol](firmware/docs/teleop_protocol.md) (TCP 5000, web socket, the leader frame stream) |
| **Build or update the firmware** | [firmware](firmware/README.md) (USB or over the network, tests) |
| **Simulate it** | [URDF and MuJoCo models](raft_description/README.md) · [`examples/gravity_comp.py`](examples/gravity_comp.py) (the arm floating in MuJoCo) |
| **See what changed** | [changelog](CHANGELOG.md) |

<p align="center">
<picture>
  <source media="(prefers-color-scheme: dark)" srcset="Photos/render_poses_dark.png">
  <img src="Photos/render_poses_light.png" alt="RAFT in five poses: standby, handle in front, reach forward, stretched, rest" width="100%">
</picture>
</p>

<details>
<summary><b>What is in this repository</b></summary>

| Folder | What is in it |
|---|---|
| [`STEP files`](STEP%20files/) | the 12 printed parts and the spacer for the ESP32-POE2 (print four) |
| [`3D print files`](3D%20print%20files/) | the print table: the settings and the mass of each part |
| [`BOM.md`](BOM.md), [`BOM reference images`](BOM%20reference%20images/) | the bill of materials (servos, screws, electronics, the J2 spring) and a picture of each part |
| [`Assembly manual`](Assembly%20manual/) | assembly, step by step: which servo goes where, wiring |
| [`firmware`](firmware/) | the ESP32 firmware (PlatformIO, C++), the web GUI, host tests and simulators, the documentation in `firmware/docs` |
| [`raft_description`](raft_description/) | the model guide: URDF and MuJoCo downloads, from [robot_descriptions](https://github.com/Source-Robotics/robot_descriptions) |
| [`examples`](examples/) | `gravity_comp.py`: the arm floating in MuJoCo |
| [`tools`](tools/) | `render_assembly.py` (the assembly pictures), `render_gallery.py` (the renders in this README) |
| [`datasheets`](datasheets/) | ESP32-POE2, ESP32-PoE (the first arm's board), HLS3606, TTLinker |
| [`Photos`](Photos/) | the renders, light and dark |

Try the model without hardware:

```bash
pip install mujoco
python -m mujoco.viewer --mjcf=firmware/tools/sim/model/scene.xml
python examples/gravity_comp.py
```

The published MuJoCo and URDF models, with ROS 2 support, are in
[robot_descriptions](https://github.com/Source-Robotics/robot_descriptions): see the
[model guide](raft_description/README.md). They are built from `firmware/tools/sim/model/raft_reference.json`, which
the firmware's model generator writes next to the simulators' model.

</details>

<details>
<summary><b>Specifications</b></summary>

| | |
|---|---|
| Joints | 6 + trigger, all actuated |
| Geometry | PAR6 (PAROL6) kinematics, CM6 DH table, scaled to about 0.55× |
| TCP at the standby pose | 189 mm forward, 175 mm up from the base plate |
| Horizontal reach (arm stretched) | 289 mm to the TCP |
| Mass | 505 g in total, 288 g moving |
| Actuators | 7 × Feetech HLS3606 (6 kg·cm stall at 6 V, 1:205, 12-bit absolute encoder), current mode |
| Bus | one half-duplex serial bus at 1 Mbit/s |
| Controller | Olimex ESP32-POE2: 250 Hz control loop, Ethernet with PoE, the servos powered from its PoE supply, web UI, OTA updates |
| J2 counterbalance | zero-free-length cable spring: needed, because the servos run from PoE (+5VP, 1.5 A) |

</details>

## Community

Ask in [Discussions](https://github.com/orgs/Source-Robotics/discussions), chat on
[Discord](https://discord.com/invite/prjUvjmGpZ), report a bug in
[Issues](https://github.com/Source-Robotics/RAFT-teleoperation-arm/issues), and follow Source Robotics:

[![Discord](https://img.shields.io/discord/1072498136284667955?style=flat-square&logo=discord&logoColor=white&label=discord&color=143952)](https://discord.com/invite/prjUvjmGpZ)
[![Discussions](https://img.shields.io/badge/discussions-ask_a_question-143952?style=flat-square&logo=github&logoColor=white)](https://github.com/orgs/Source-Robotics/discussions)
[![YouTube](https://img.shields.io/badge/youtube-%40source--robotics-143952?style=flat-square&logo=youtube&logoColor=white)](https://www.youtube.com/@source-robotics)
[![Instagram](https://img.shields.io/badge/instagram-%40source__robotics-143952?style=flat-square&logo=instagram&logoColor=white)](https://www.instagram.com/source_robotics/)
[![X](https://img.shields.io/badge/x-%40SourceRobotics-143952?style=flat-square&logo=x&logoColor=white)](https://x.com/SourceRobotics)
[![LinkedIn](https://img.shields.io/badge/linkedin-Source_Robotics-143952?style=flat-square&logo=data%3Aimage%2Fsvg%2Bxml%3Bbase64%2CPHN2ZyB4bWxucz0iaHR0cDovL3d3dy53My5vcmcvMjAwMC9zdmciIHZpZXdCb3g9IjAgMCAyNCAyNCI%2BPHBhdGggZmlsbD0id2hpdGUiIGQ9Ik0yMC40NDcgMjAuNDUyaC0zLjU1NHYtNS41NjljMC0xLjMyOC0uMDI3LTMuMDM3LTEuODUyLTMuMDM3LTEuODUzIDAtMi4xMzYgMS40NDUtMi4xMzYgMi45Mzl2NS42NjdIOS4zNTFWOWgzLjQxNHYxLjU2MWguMDQ2Yy40NzctLjkgMS42MzctMS44NSAzLjM3LTEuODUgMy42MDEgMCA0LjI2NyAyLjM3IDQuMjY3IDUuNDU1djYuMjg2ek01LjMzNyA3LjQzM2MtMS4xNDQgMC0yLjA2My0uOTI2LTIuMDYzLTIuMDY1IDAtMS4xMzguOTItMi4wNjMgMi4wNjMtMi4wNjMgMS4xNCAwIDIuMDY0LjkyNSAyLjA2NCAyLjA2MyAwIDEuMTM5LS45MjUgMi4wNjUtMi4wNjQgMi4wNjV6bTEuNzgyIDEzLjAxOUgzLjU1NVY5aDMuNTY0djExLjQ1MnpNMjIuMjI1IDBIMS43NzFDLjc5MiAwIDAgLjc3NCAwIDEuNzI5djIwLjU0MkMwIDIzLjIyNy43OTIgMjQgMS43NzEgMjRoMjAuNDUxQzIzLjIgMjQgMjQgMjMuMjI3IDI0IDIyLjI3MVYxLjcyOUMyNCAuNzc0IDIzLjIgMCAyMi4yMjIgMGguMDAzeiIvPjwvc3ZnPg%3D%3D)](https://www.linkedin.com/company/source-robotics/)
[![Blog](https://img.shields.io/badge/blog-source--robotics.com-143952?style=flat-square&logo=rss&logoColor=white)](https://source-robotics.com/blogs/blog)

## Safety, liability and disclaimer

> [!WARNING]
> RAFT MOVES BY ITSELF UNDER SOFTWARE CONTROL, AND IN TELEOPERATION IT MOVES PAR6, A LARGER ROBOT THAT CAN CAUSE SEVERE INJURY. YOU MUST READ THE FULL [SAFETY WARNING AND DISCLAIMER DOCUMENT](SAFETY_WARNING_AND_DISCLAIMER.md) BEFORE USING ANY PROJECT FILES. BY PROCEEDING, YOU ACKNOWLEDGE AND ACCEPT ALL RISKS AND AGREE TO USE THIS PROJECT ENTIRELY AT YOUR OWN RESPONSIBILITY.

## Licensing

| What | Licence |
|---|---|
| Hardware: STEP and 3D print files, BOM, photos | [CERN-OHL-S-2.0](LICENSE) |
| The robot models, in [robot_descriptions](https://github.com/Source-Robotics/robot_descriptions) like Source Robotics' other models | CC BY 4.0 (their ROS launch and CMake code Apache-2.0) |
| Software: `firmware/`, `tools/`, `examples/` | [GPL-3.0](LICENSE-GPL-3.0) |
| The Feetech servo driver bundled in `firmware/src/` (`HLSCL`, `SCS`, `SCSCL`, `SMS_STS`, `SCSerial`, `INST.h`, `SCServo.h`), from [FTServo_Arduino](https://github.com/ftservo/FTServo_Arduino), unchanged | [MIT](firmware/src/LICENSE-FTServo.txt), © 2024 ftservo |
| The pictures in `BOM reference images/` (vendor photos and Wikimedia Commons) | Each its own, listed in [`BOM reference images/README.md`](BOM%20reference%20images/README.md) |

RAFT's kinematics follow the PAROL6 / PAR6 arm by Source Robotics; the force-feedback leader idea comes from FACTR.

## Versions

Firmware 1.0.0 (2026-11-04) is the first version; what changed since is under Unreleased in the
[changelog](CHANGELOG.md). There is no GitHub release yet.
