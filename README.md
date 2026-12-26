# Robo-Reach — Mobile Manipulator with Distributed Embedded Control

A Shiv Nadar University ECE357 team project (September–November 2026): a four-wheel-drive mobile robot carrying a four-joint pick-and-place arm. This public repository distinguishes the **physically demonstrated Bluetooth prototype** from a **separate compile-tested Wi-Fi/I2C control-system prototype**.

![Assembled Robo-Reach robot](report/figures/robo_reach_assembled.jpg)

## Project goals

- Combine mobile locomotion and lightweight pick-and-place on one mechanical platform.
- Distribute motor and servo control across embedded controllers.
- Develop incremental, bounded joint motion and a practical power distribution architecture.
- Explore a unified browser-based supervisory controller with status monitoring and safe stopping.

## Architecture and scope

| | As-built course prototype | Experimental Wi-Fi/I2C prototype |
|---|---|---|
| Physical platform | 4WD differential-drive chassis + four-joint arm | Proposed coordinated control for mobile platform; firmware models five joints |
| Main controllers | Two Arduino Uno boards, independent HC-05 Bluetooth interfaces | ESP8266 NodeMCU supervising two Arduino Uno boards using I2C |
| Drive | L298N dual H-bridge, four DC motors | L298N controller with command validation and communication timeout |
| Manipulator | Shoulder, elbow, wrist, gripper | Base rotation, shoulder, elbow, wrist, gripper in software |
| Operator interface | Android Bluetooth terminal | Browser dashboard hosted by the NodeMCU |
| Evidence | Final course report and physical demonstration | Recovered firmware, successful build logs, prior simulated dashboard tests; **not hardware-integrated** |

The final report explicitly identifies the unavailable BSS138 bidirectional level converter as the reason unified NodeMCU control was not physically implemented. The software dashboard and controller firmware are an extension, not evidence that the central controller was physically demonstrated.

### As-built control topology

    Phone / Bluetooth terminal
      |--- HC-05 --- Arduino Uno --- L298N --- 4WD motors
      +--- HC-05 --- Arduino Uno --- four servos

### Experimental centralised control topology

    Browser dashboard -- Wi-Fi -- ESP8266 NodeMCU
                                    | I2C, level shifting required
                                    +-- Arduino Uno (drive)
                                    +-- Arduino Uno (arm)

See the [final project report](report/ECE357_Robo_Reach_Project_Report.pdf), [architecture figure](report/figures/system_architecture.png) and [circuit diagram](report/figures/circuit_diagram.jpg) for the as-built documentation.

## Source code — direct links

| Sketch | Provenance and purpose |
|---|---|
| [FINAL_ARM.ino](firmware/bluetooth_prototype/FINAL_ARM/FINAL_ARM.ino) | Recovered four-joint Bluetooth arm sketch |
| [Base_Joint_Test.ino](firmware/bluetooth_prototype/joint_tests/Base_Joint_Test/Base_Joint_Test.ino) | Recovered base servo Bluetooth test extracted from original Word code |
| [Shoulder_Joint_Test.ino](firmware/bluetooth_prototype/joint_tests/Shoulder_Joint_Test/Shoulder_Joint_Test.ino) | Recovered shoulder servo Bluetooth test extracted from original Word code |
| [Car_Bluetooth_Reference.ino](firmware/bluetooth_prototype/Car_Bluetooth_Reference/Car_Bluetooth_Reference.ino) | NEW reference based on the report's motor pin mapping; not the missing original flashed car code |
| [Car_Controller_Uno.ino](firmware/wifi_i2c_prototype/Car_Controller_Uno/Car_Controller_Uno.ino) | Recovered experimental I2C drive firmware |
| [Arm_Controller_Uno.ino](firmware/wifi_i2c_prototype/Arm_Controller_Uno/Arm_Controller_Uno.ino) | Recovered experimental I2C arm firmware |
| [NodeMCU_ESP8266.ino](firmware/wifi_i2c_prototype/NodeMCU_ESP8266/NodeMCU_ESP8266.ino) | Recovered Wi-Fi/I2C supervisory firmware (demo password removed) |
| [dashboard.h](firmware/wifi_i2c_prototype/NodeMCU_ESP8266/dashboard.h) | Embedded HTML/CSS/JS dashboard |

The four originally recovered sketches and three additional extracted/reconstructed sketches compile on their documented board targets. The new car sketch includes timeout-based stopping and is a reference, not a hardware-validated substitute.

**[Watch the physical pick-and-place demonstration](media/physical-demonstration.mp4)** (silent, 2 minutes 3 seconds). The dashboard below was simulated, not captured from the physical robot.

![Simulated Wi-Fi dashboard](media/simulated-dashboard/dashboard-desktop.png)

## Repository layout

| Path | Purpose |
|---|---|
| [firmware/bluetooth_prototype](firmware/bluetooth_prototype/) | Recovered HC-05 arm sketch, two extracted joint tests, and a newly reconstructed Bluetooth drive reference |
| [firmware/wifi_i2c_prototype](firmware/wifi_i2c_prototype/) | Separate coordinated Wi-Fi/I2C firmware: arm, car and NodeMCU sketches; embedded dashboard; detailed design README |
| [report](report/) | Final report PDF, editable LaTeX and figures |
| [docs/project-overview.md](docs/project-overview.md) | Public-safe technical presentation summary |
| [cad](cad/) | Attributed reference STL/DXF and editable design archives; licenses included |
| [media](media/) | Physical demo and explicitly labelled simulated dashboard screenshots |
| [docs/validation.md](docs/validation.md) | Build evidence, provenance, scope and limitations |

## Build instructions

These are compile-only instructions. They are not a hardware test or an instruction to flash a board.

1. Install Arduino CLI (the project was checked with 1.4.1).
2. Install Arduino AVR Boards core 1.8.8 and ESP8266 core 3.1.2.
3. Install Arduino Servo library 1.3.0.
4. From the repository root, compile the separate sketches:

    arduino-cli compile --fqbn arduino:avr:uno firmware/bluetooth_prototype/FINAL_ARM
    arduino-cli compile --fqbn arduino:avr:uno firmware/wifi_i2c_prototype/Arm_Controller_Uno
    arduino-cli compile --fqbn arduino:avr:uno firmware/wifi_i2c_prototype/Car_Controller_Uno
    arduino-cli compile --fqbn esp8266:esp8266:nodemcuv2 firmware/wifi_i2c_prototype/NodeMCU_ESP8266

A unique Wi-Fi AP passphrase must be set in the NodeMCU source before any hardware use. The archived demo password has been removed from the repository copy. The five-joint Wi-Fi design has different pin mappings and provisional calibration; do not mix firmware versions or infer actual motion from the dashboard output angle. Additional hardware checks are required before any powered testing.

## Validation summary

All four originally recovered project sketches, two extracted joint tests and the newly reconstructed Bluetooth car reference compiled successfully on the owner's laptop with Arduino CLI 1.4.1, AVR 1.8.8, ESP8266 3.1.2 and Servo 1.3.0. The embedded dashboard passed JavaScript syntax checks. The archived presentation HTML copies also passed but are not distributed publicly. No firmware was uploaded or hardware actuated during this verification. See [validation notes](docs/validation.md).

The original stand-alone Bluetooth car sketch matching the final report pinout was not recovered. A clearly labelled reference implementation was written from the report; it has not been tested on hardware. The I2C car sketch cannot be represented as a replacement for that original historical implementation. Likewise, the recovered Bluetooth arm sketch is a dated candidate rather than a verified byte-for-byte copy of the final flashed firmware.

## Media and CAD provenance

[Physical prototype demonstration](media/physical-demonstration.mp4) is distinct from the simulated dashboard screenshots in [media/simulated-dashboard](media/simulated-dashboard/).

- LimpSquid's arm, gripper and turntable reference designs are credited in their individual README and license files (Creative Commons Attribution–NonCommercial).
- The Circuitdigest reference robotic arm is credited to [Thingiverse design 6192779](https://www.thingiverse.com/thing:6192779) and its included attribution license.
- Third-party design files are included for educational, non-commercial reference. No new license is asserted over third-party work.
- The original academic presentations, student IDs, cinematic showcase, original source manifest with local paths, and downloaded reference apps are retained locally, not published. The silent robot-only physical demo is included.

## Public portfolio release
Student registration details, private documents, credentials and personal footage are excluded. The project report is regenerated from the original source with identifying team details removed; collaboration credit is retained.

