# Robo-Reach — public project overview
## Problem
A stationary manipulator cannot move to a new work zone. A plain mobile car cannot pick up an object. Robo-Reach mechanically integrates both in a compact, battery-powered educational robot.

## Physical implementation
- Four-wheel-drive L298N chassis, four-joint arm (shoulder, elbow, wrist and gripper), two Arduino Uno boards and independent HC-05 Bluetooth links.
- 12 V battery and LM2596 regulated 5 V rail, separate servo supply path and common ground.
- Incremental servo movement, joint limits, staged hardware checks and lightweight bottle pick-and-place demonstrated.

![As-built system architecture](../report/figures/system_architecture.png)

## Software extension
Separate ESP8266 Wi-Fi/I2C prototype coordinates a drive Uno and a five-joint arm Uno through a browser dashboard. It includes state telemetry, homing, timeout stopping, command validation and simulated lock/reset checks. Physical central coordination was not completed because the required bidirectional logic-level converter was unavailable.

## Evidence and limitations
- [Public report](../report/ECE357_Robo_Reach_Project_Report.pdf)
- [Silent physical demonstration](../media/physical-demonstration.mp4)
- [Firmware source](../firmware/)
- [Build verification](validation.md)
- [Simulated dashboard](../media/simulated-dashboard/dashboard-desktop.png)

All seven sketches in this release compile. This is not a claim of hardware validation for the experimental coordinated-controller prototype or newly reconstructed Bluetooth car reference.
