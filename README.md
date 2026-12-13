# Spider Drone — 12-Servo Quadruped Robot with Custom Remote

A four-legged walking robot with three joints per leg (**12 SG90 servos**), driven by an ESP32 and controlled over Bluetooth from a custom three-joystick remote. It has two modes: **walking**, and **independent leg control**, where you move any single leg joint by joint.

**Solo project:** I designed both PCBs (Altium Designer), the robot body and remote enclosure (Fusion 360), and the firmware for both ESP32s.

<p align="center">
  <img src="images/Spider_Drone1.jpg" width="49%" alt="Spider drone and remote">
  <img src="images/Spider_Drone2.jpg" width="49%" alt="Spider drone and remote, second angle">
</p>

## Key specs

| | |
|---|---|
| Legs / joints | 4 legs × 3 joints (hip, elbow, foot) = 12 SG90 servos |
| Controller | ESP32 on both the robot and the remote |
| Link | Bluetooth Classic (SPP); the remote connects to the robot's MAC address |
| Power | 7.4 V Li-ion pack |
| Remote | 3 analog joysticks with push-buttons |

## Controls

| Input | Walking mode | Leg control mode |
|---|---|---|
| Joystick 1 & 2 | Y: forward / back, X: turn | X: hip, Y: foot |
| Joystick 3 | — | Z: elbow (lift) |
| Joystick buttons | — | Press one to select legs 1–3; press joysticks 1 + 2 together for leg 4 |

With no leg selected, the robot is in walking mode.

## Firmware

### Robot: [`firmware/drone/Drone_main.cpp`](firmware/drone/Drone_main.cpp)
- **Gait engine:** a six-phase state machine that lifts, swings and plants the left leg pair, then the right pair. Forward and turn commands are mixed into each hip's swing, so the robot can steer while walking.
- **Leg control:** moves the hip, elbow and foot of the selected leg step by step, clamped to safe servo ranges. Mirrored legs are inverted automatically.
- **Start-up and shut-down routines:** when the remote connects, the robot stands up in stages. If the link drops, it folds into a compact position that's easy to pick up.
- Parses the text packets from the remote and replies with `ACK` after each command.

### Remote: [`firmware/remote/Remote_main.cpp`](firmware/remote/Remote_main.cpp)
- A **hardware timer interrupt** samples all three joysticks every 50 ms.
- **Interrupt-driven buttons** with 75 ms software debounce toggle which leg is selected.
- Packs the mode, leg and axis values into a compact ASCII packet (for example `4X050Y050` to walk, `1X05Y05Z05` for leg control).
- **Flow control:** the next packet isn't sent until the robot has replied `ACK`, so the Bluetooth buffer can't overflow.

## Hardware and CAD

| Folder | Contents |
|---|---|
| [`hardware/drone/`](hardware/drone/) | Altium project for the robot board: schematic, PCB, BOM, libraries |
| [`hardware/remote/`](hardware/remote/) | Altium project for the remote board: schematic, PCB |
| [`cad/`](cad/) | Fusion 360: robot body and legs (`Spider Drone.f3z`), remote enclosure (`Spider Controller.f3z`) |
| [`images/`](images/) | Build photos |

## Skills demonstrated

Legged robot kinematics and gait design · multi-servo control · ESP32 Bluetooth (SPP) with acknowledgement-based flow control · hardware timer and GPIO interrupts · two-board PCB design (Altium) · mechanical CAD (Fusion 360) and 3D printing
