# Validation and evidence
## 2026-12-26
Four separately recovered project sketches were compiled on the owner's laptop. No board upload or hardware connection was performed.

| Sketch | Target | Result | Program flash | RAM |
|---|---|---|---:|---:|
| FINAL_ARM | Arduino Uno | Pass | 5,242 bytes | 495 bytes |
| Arm_Controller_Uno | Arduino Uno | Pass | 8,352 bytes | 652 bytes |
| Car_Controller_Uno | Arduino Uno | Pass | 5,040 bytes | 405 bytes |
| NodeMCU_ESP8266 | NodeMCU v2 ESP8266 | Pass | IROM 305,736 bytes | See build output |

Arduino CLI 1.4.1; avr boards 1.8.8; ESP8266 3.1.2; Servo 1.3.0. The first build emitted unused-parameter warnings from the AVR framework, not project compilation errors. Other recovered sources and reference designs are historical material and have not been certified for operational use.

JavaScript syntax checks passed for the embedded NodeMCU dashboard and two interactive evaluation presentations. Earlier dashboard behavior tests used a simulated API. The simulation screenshots must not be considered physical results.

The final ECE357 report documents a physically assembled four-joint Bluetooth robot. The five-joint Wi-Fi/I2C firmware remains a distinct software prototype. The initial archive contained 56 copied, SHA-256-verified source files. It also preserved 69 original CAD/reference files. Locally generated logs and source-location records were retained outside the Git repository.

The repository copy replaces the historical demo network passphrase with a placeholder. The three Uno sketches are unchanged from the verified sources; the publishable NodeMCU copy was recompiled after redaction. See below.
Repository NodeMCU build after credential replacement: exit=0
## Public-release additions
- The 123-second physical demonstration was inspected across the recorded sequence. It shows the robot and bottle pick-and-place; no identifiable faces or student IDs were found, and there is no audio track or location metadata.
- Base_Joint_Test and Shoulder_Joint_Test were extracted from the historical joint-test Word document, normalized to ASCII indentation and compile-checked on Arduino Uno.
- Car_Bluetooth_Reference is a new reconstruction from the final report's drive pin assignments with an explicit unverified Bluetooth UART assumption. Arduino Uno build passed (2,302 bytes flash, 195 bytes RAM); no hardware test.
- Base_Joint_Test build: 4,604 bytes flash / 492 bytes RAM; Shoulder_Joint_Test: 4,620 bytes flash / 508 bytes RAM.
- The public report was recompiled from the original LaTeX source after removing all student IDs and other team-member names. Original academic presentations and original report remain local.
