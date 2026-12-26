# ROBOTIC MANIPULATOR: Wi-Fi Mobile Manipulator

NodeMCU ESP8266 (Wi-Fi + web dashboard + I²C master) → Arduino Uno #1 (car, 0x08) + Arduino Uno #2 (arm, 0x09)

```
Robotic_Manipulator/
├── NodeMCU_ESP8266/
│   ├── NodeMCU_ESP8266.ino   Wi-Fi AP, HTTP server, I²C routing, e-stop, watchdogs
│   └── dashboard.h           complete HTML/CSS/JS dashboard (embedded in flash)
├── Car_Controller_Uno/
│   └── Car_Controller_Uno.ino   L298N, differential steering, 500 ms watchdog
├── Arm_Controller_Uno/
│   └── Arm_Controller_Uno.ino   5 servos, limits, smooth motion, EEPROM pose restore
└── README.md
```

**Compile status (checked with arduino-cli, ESP8266 core 3.1.2, AVR core 1.8.8):**
- `NodeMCU_ESP8266`: compiles with no warnings. It uses 29% of flash and 38% of RAM.
- `Car_Controller_Uno`: compiles with no warnings. It uses 15% of flash and 19% of RAM.
- `Arm_Controller_Uno`: compiles with no warnings (Servo 1.3.0). It uses 25% of flash and 31% of RAM.

---

## STEP 1: Inspecting your existing arm code

The original sketch file itself has not been shared, but you have described its settings, and `Arm_Controller_Uno.ino` now matches them (revision 2):

| Item | Value used | Source |
|---|---|---|
| Pins | Base D3, **Shoulder D11**, Elbow D6, Wrist D9, Gripper D10 | your original working sketch |
| Startup / home pose | Base 45°, Shoulder 90°, Elbow 90°, Wrist 0°, Gripper 0° | your original working sketch |
| Speed | 1° every 15 ms (same speed as the original `delay(15)` per degree, but non-blocking) | your original working sketch |
| Library | `Servo.h` (standard Arduino) | |
| Limits | 0–180° on every joint | **provisional**: the original accepted 0–180. These are not verified mechanical limits |
| Pulse range | 544–2400 µs (Servo library default) | default only, not verified |

If the original file has more settings, copy them into the `JOINTS[]` table at the top of `Arm_Controller_Uno.ino`:
- **Calibrated limits or home angles**, for example `constrain(angle, 20, 160)`, gripper open/close angles, or "start pose" values. These become `minDeg`/`maxDeg`/`homeDeg`.
- **`attach(pin, min, max)` pulse widths.** These become `minUs`/`maxUs`.
- **Reversed servos** (for example `180 - angle`). Set `invert = true`.
- **Movement speed** (for example a `for` loop with `delay(15)`). This becomes `stepDeg` and `MOTION_TICK_MS`. The new code moves without blocking.

Typical conflicts that hobby arm sketches have with this architecture, all fixed in the new file:

| Typical pattern in arm sketches | Why it conflicts | How the new code handles it |
|---|---|---|
| `delay()` in sweep loops | It blocks I²C processing and the watchdogs | A non-blocking step every 15 ms |
| Commands from `Serial` / potentiometers / Bluetooth | The NodeMCU sends commands over I²C now | I²C slave 0x09. The Serial console is kept for bench tests |
| Using A4/A5 for potentiometers | A4/A5 are now SDA/SCL | Do not use A4/A5 for anything else |
| `Wire.begin()` as master, or another I²C device | The Uno must be a slave | `Wire.begin(0x09)` |
| `analogWrite` on D9/D10 | The Servo library takes Timer1 | Only servos on D9/D10 |
| Servos fed from the Uno 5V pin | Causes brown-outs and resets | External 5 V rail only |
| All servos attached at once, at 90° | Inrush current plus a sudden jump at boot | Signal pins are held LOW until attach; servos are attached one at a time, and each servo's first pulse is its start angle |

---

## STEP 2: System architecture

```
 ┌──────────────────────┐   Wi-Fi (AP "Robot_Control", 192.168.4.1)
 │ Phone / Laptop       │◄────────────────────────────────────────┐
 │ browser dashboard    │                                         │
 └──────────────────────┘                                         │
                                                       ┌──────────┴──────────┐
                                                       │  NodeMCU ESP8266    │
                                                       │  web server + API   │
                                                       │  e-stop latch       │
                                                       │  drive keep-alive   │
                                                       └───┬────────────┬────┘
                                                      D2 SDA         D1 SCL     (3.3 V side)
                                                       ┌───┴────────────┴────┐
                                                       │ I²C level shifter   │
                                                       │ LV 3.3V │ HV 5V     │
                                                       └───┬────────────┬────┘
                                                      SDA 5V          SCL 5V    (5 V bus)
                                          ┌────────────────┴──┐   ┌────┴──────────────┐
                                          │ Uno #1  addr 0x08  │   │ Uno #2  addr 0x09 │
                                          │ car controller     │   │ arm controller    │
                                          └─────────┬──────────┘   └────────┬──────────┘
                                          D7 D8 D12 D11                D3 D11 D6 D9 D10
                                          ┌─────────┴──────────┐   ┌────────┴──────────┐
                                          │ L298N (ENA/ENB     │   │ 5 servos          │
                                          │ jumpers fitted)    │   │ on the external   │
                                          └───┬────────────┬───┘   │ 5 V rail          │
                                          Left motor  Right motor  └───────────────────┘
```

---

## STEP 3: Wiring

### 3.1 NodeMCU ↔ I²C level shifter (BSS138-type bidirectional module)

| NodeMCU | Level shifter | Notes |
|---|---|---|
| D2 (GPIO4) | LV1 | SDA, 3.3 V side |
| D1 (GPIO5) | LV2 | SCL, 3.3 V side |
| 3V3 | LV | low-side reference |
| GND | GND (LV side) | |

### 3.2 Level shifter ↔ both Unos (one shared 5 V bus)

| Level shifter | Uno #1 (car) | Uno #2 (arm) |
|---|---|---|
| HV1 (SDA) | A4 | A4 |
| HV2 (SCL) | A5 | A5 |
| HV | **5V pin of Uno #1 only** | (not connected) |
| GND (HV side) | GND | GND |

**Pull-ups:** common BSS138 modules already have 10 kΩ pull-ups on **both** sides (to 3.3 V on LV and to 5 V on HV). The Uno Wire library also turns on its weak internal pull-ups on the 5 V side. That is enough at 100 kHz with short wires (under about 50 cm in total). Do **not** add extra pull-ups unless your module has none; if it has none, fit 4.7 kΩ LV→3.3 V and 4.7 kΩ HV→5 V. **Never** connect the 5 V bus directly to the ESP8266 pins. Twist SDA and SCL each with a GND wire, and keep them away from the motor wires.

> If your level-shifter module is not BSS138-based (for example a TXS0108E), tell me. TXS0108E parts behave badly on I²C.

### 3.3 Uno #1 ↔ L298N (car)

| L298N | Uno #1 | | L298N output | Motor |
|---|---|---|---|---|
| IN1 | D7 | | OUT1, OUT2 | Left motor |
| IN2 | D8 | | OUT3, OUT4 | Right motor |
| IN3 | D12 | | | |
| IN4 | D11 | | | |
| ENA | jumper fitted | | | |
| ENB | jumper fitted | | | |
| GND | Uno GND | | | |

The motor truth table used in the firmware, per side, is: IN_A=1,IN_B=0 → forward; 0,1 → reverse; 0,0 → coast (stop). Because ENA/ENB are jumpered there is **no speed control**. To add PWM later, remove both jumpers, wire ENA→D5 and ENB→D6 on the car Uno (both are free PWM pins), and change the code. That is not part of this build.

**Direction fixes in software** (top of `Car_Controller_Uno.ino`): `INVERT_LEFT_MOTOR`, `INVERT_RIGHT_MOTOR`, `SWAP_LEFT_RIGHT`, and `PIVOT_TURNS` (spin in place, or one wheel only).

### 3.4 Uno #2 ↔ servos

| Servo | Signal (orange/yellow) | Red | Brown/black |
|---|---|---|---|
| Base | D3 | arm 5 V rail + | arm rail − |
| Shoulder | D11 (on the **arm** Uno; the car Uno's D11 is a separate board) | arm 5 V rail + | arm rail − |
| Elbow | D6 | arm 5 V rail + | arm rail − |
| Wrist | D9 | arm 5 V rail + | arm rail − |
| Gripper | D10 | arm 5 V rail + | arm rail − |

Arm rail − connects to Uno #2 GND with one wire (the signal reference). **Servo red wires never go to the Uno 5V pin.**

### 3.5 Power distribution

```
 CAR BATTERY (+) ──[FUSE]──[PHYSICAL E-STOP SWITCH]──┬──► L298N +12V/Vs
                                                     ├──► Car buck IN+ ──► 5V USB-A ──► NodeMCU micro-USB
                                                     └──► Uno #1 VIN and Uno #2 VIN  (only if battery is 7–12 V, see note)
 CAR BATTERY (−) ─────────────────────────────────────► STAR GROUND

 ARM BATTERY (+) ──[FUSE]──[E-STOP 2nd pole, optional]──► Arm buck IN+ ──► 5V OUT+ ──► servo rail +
                                                                         [1000 µF cap across rail]
 ARM BATTERY (−) ──► Arm buck IN− ;  Arm buck OUT− ──► servo rail − ──► STAR GROUND

 STAR GROUND (one terminal block): car battery −, L298N GND, car buck GND, arm buck OUT−,
                                   Uno #1 GND, Uno #2 GND, NodeMCU GND, level-shifter GND
```

| Positive connection | From → To | Why |
|---|---|---|
| Motor supply | Car battery + → fuse → e-stop → L298N Vs | motors draw the most current |
| NodeMCU 5 V | Car buck 5 V USB-A → NodeMCU USB | regulated, and the onboard AMS1117 makes 3.3 V |
| Uno #1 logic | Car battery + → Uno #1 VIN (7–12 V) | the Uno's own regulator, kept apart from the buck |
| Uno #2 logic | Car battery + → Uno #2 VIN (7–12 V) | keeps the arm logic off the noisy servo rail |
| Servo rail | Arm buck 5 V OUT+ → all 5 red wires | the servos have their own supply |
| Level shifter HV | Uno #1 5V pin → HV | reference only (a few mA) |
| Level shifter LV | NodeMCU 3V3 → LV | reference only |

| Ground connection | To |
|---|---|
| Car battery − | star ground |
| L298N GND | star ground (and the Uno #1 GND pin) |
| Car buck GND | star ground (through the USB cable to NodeMCU GND as well) |
| Arm buck OUT− | star ground, and all five servo brown wires go to the arm buck OUT− |
| Uno #1 GND, Uno #2 GND, NodeMCU GND, level-shifter GND | star ground |

**Rules this layout follows:**
1. **No two 5 V outputs are joined.** The car buck feeds only the NodeMCU. Each Uno makes its own 5 V. The arm buck feeds only servos. The L298N's onboard "+5V" terminal stays unconnected (leave its 5V-EN jumper as it is if Vs ≤ 12 V, and remove it above 12 V).
2. **Only grounds are joined, at one point**, so motor and servo return currents do not flow through the logic and I²C ground wires.
3. **Note on Uno VIN:** if your car battery is **below 7 V** (for example 2×AA, or 6 V), VIN will not work. In that case power each Uno through its USB-B socket from a USB port on the car buck (if it has more than one, or through a small USB splitter). This is still a single 5 V source, so it is not two outputs joined. Battery chemistry and voltage are **unknown to me**, so check this.
4. **Noise and reset protection:** solder 100 nF ceramic capacitors across each DC motor's terminals. Put a 470–1000 µF capacitor at the L298N Vs terminal and 1000 µF across the servo rail at the servo connectors. Use short, thick motor wires. The firmware also adds a 100 ms coast before any motor reversal and attaches servos one by one.
5. **Do not plug the PC USB into the NodeMCU while the car buck is also connected to it** (it has one USB socket, so you will unplug one anyway). The Unos are safe to connect to a PC while on VIN.

### 3.6 Is 5 V / 3 A enough for five servos?

Not necessarily. Check it this way:
1. Find the exact servo models (printed on the label) and look up the **stall current** at 5 V in each datasheet. Typical published values: SG90 / MG90S about 0.65–0.8 A stall; MG995 / MG996R about 2.5 A stall; DS3218 about 2.5–3 A stall.
2. Worst case = the sum of the stall currents. Five MG996R ≈ 12 A, far above 3 A. Three MG996R plus two SG90 ≈ 9 A.
3. Realistic peak: measure it. Put a multimeter on its 10 A range in series with the servo rail +, run a heavy motion (shoulder and elbow lifting together while carrying a load), and note the peak. Even better, watch the **rail voltage** at the servo connector during that motion. It should stay **above about 4.7 V**. If it dips lower, or the Uno resets, or the servos twitch, the supply is too small.
4. Ways to reduce the peak: the firmware limits speed (`stepDeg`, `MOTION_TICK_MS`), so slow the shoulder and elbow down if needed; avoid holding the gripper hard against an object (stall); or use a bigger supply (for example 5–6 V at 10 A) for large servos.

### 3.7 Physical emergency stop (required)

The dashboard E-STOP is a **software** stop. It depends on Wi-Fi, the NodeMCU, I²C and the Uno firmware all working. It does **not** replace cutting the power. Fit a latching, normally-closed mushroom-head e-stop switch (or at least a heavy toggle switch) rated above your motor stall current, **in series with the car battery + before the L298N and car buck**, as drawn above. A 2-pole switch can also break the arm battery +. I don't know if you own such a switch, so add it if you don't. In the meantime, unplugging the battery connector is your physical stop.

---

## STEP 4: Communication protocol

### Browser → NodeMCU (HTTP, JSON replies)

| Request | Effect | Error codes |
|---|---|---|
| `GET /api/status` | full status (polled every 400 ms) | |
| `POST /api/drive?d=F\|B\|L\|R\|S&q=seq` | hold-to-move; the browser repeats it every 150 ms | 423 e-stop, 503 car offline, 409 another device is driving or the command is stale |
| `POST /api/stop` | stop the car | |
| `POST /api/servo?j=0..4&a=deg` | set a joint. Checked against the limits read from the arm Uno | 400 invalid/out of range, 423, 503, 502 |
| `POST /api/home[?j=n]` | home one joint or all | 423, 503 |
| `POST /api/estop` | latch the e-stop | |
| `POST /api/reset` | unlatch (the UI requires holding for 1.5 s). Refused unless car and arm are online and the arm limits are loaded; succeeds only if **both Unos read back "e-stop released"**, otherwise the system re-locks | 503 refused, 502 not confirmed |

### NodeMCU → Uno (I²C, 100 kHz)

Every write is a 5-byte frame: `[0xA5][CMD][ARG1][ARG2][CRC-8]`. The CRC-8 uses polynomial 0x07 and init 0x00 over the first 4 bytes. A frame with the wrong length, start byte, CRC or command is **discarded** and reported through a status flag.

| Address | CMD | ARG1 | ARG2 | Meaning |
|---|---|---|---|---|
| 0x08 car | `F` `B` `L` `R` `S` | 0 | 0 | forward / backward / left / right / stop |
| 0x08 car | `E` / `U` / `P` | 0 | 0 | latch e-stop / unlock / ping |
| 0x09 arm | `A` | joint 0–4 | angle | set target (rejected if outside min..max) |
| 0x09 arm | `H` | joint or 0xFF | 0 | home one joint / all |
| 0x09 arm | `E` / `U` / `P` | 0 | 0 | freeze and latch / unlock / ping |
| 0x09 arm | `Q` | joint | 0 | the next read returns that joint's limits |

The text commands you suggested (`F`, `BASE:90` …) are kept as **Serial bench-test commands** on each Uno. On the I²C bus a fixed binary frame with CRC is used, because it is shorter and corruption is detected.

**Replies (master reads):**
- Car, 4 bytes: `[0x5A][motion][flags][CRC]`. Flags: e-stop, timeout-stop, bad frame, rejected, reversing, fresh boot.
- Arm status, 14 bytes: `[0x5A][flags][err][cur×5][tgt×5][CRC]`. Flags: e-stop, comm lost, bad frame, rejected, moving, all attached, pose restored, fresh boot.
- Arm limits, 6 bytes: `[0x5A][j][min][max][home][CRC]`. The dashboard sliders take their ranges from this, so **the arm Uno is the only place you edit calibration**.

**Timing and watchdogs:**

| Layer | Rule |
|---|---|
| Browser | Sends the held direction every 150 ms. Sends STOP (twice) on release, pointer cancel, window blur, or the tab being hidden |
| NodeMCU | If the drive is not refreshed for **450 ms**, the car is stopped. Heartbeat to the car every **100 ms**. Each Uno is polled about every 300 ms. A controller is marked offline after 3 failures, and the bus is recovered automatically if both are silent |
| Car Uno | No valid frame for **500 ms** → motors off. This covers a NodeMCU crash or reset and a broken I²C wire |
| Arm Uno | Master silent for **3 s** → **hold the current pose** (it does not go limp and does not go home) |
| E-stop | Latched in the NodeMCU and mirrored into both Unos. The NodeMCU re-sends it if a Uno reboots. In the arm Uno an I²C `E` is applied inside the I²C interrupt (never queued): it latches at once, freezes every target at its current commanded angle and discards older queued commands, so a full queue or an older queued unlock cannot defeat it |
| Unlock | The dashboard enables motion only when the latest status shows: NodeMCU reachable, not latched, car online and not latched, arm online and not latched, arm limits loaded. Otherwise it shows the reason ("Waiting for controllers", "Reset failed — still locked") |
| Restart | The NodeMCU boots **locked** (`START_LOCKED = true`), so you must hold RESET before anything moves. The car boots stopped. The arm boots at its startup pose (or, if enabled, its last saved pose; see "EEPROM pose memory"). The dashboard sliders load the arm's current targets, so nothing jumps after a reconnect |

### EEPROM pose memory (arm Uno, revision 2)

| Setting in `Arm_Controller_Uno.ino` | Behaviour |
|---|---|
| `RESTORE_FROM_EEPROM = false` (**default**, for testing and calibration) | **Automatic** restore at boot and **automatic** saving are both disabled. **Every boot uses the startup pose** 45/90/90/0/0, and an old saved pose cannot override it. The explicit erase actions below still write to EEPROM |
| `RESTORE_FROM_EEPROM = true` | At boot the saved pose is used only if all of these hold: the record exists, it has the layout version 2, its CRC is correct, its **configuration fingerprint** matches the current `JOINTS[]` (pins, min/max, home, invert, pulse widths), and every angle is within the limits. Otherwise the startup pose is used. The pose is saved only after the arm has been still for 3 s, using `EEPROM.update` (only changed bytes are written), so normal movement does not wear out the EEPROM |
| `CLEAR_EEPROM_POSE_ON_BOOT = true` (default `false`) | Erases the saved pose at every boot (an EEPROM write, whatever `RESTORE_FROM_EEPROM` is) |
| Serial command `CLEARPOSE` | Erases the saved pose now (an EEPROM write of at most 1 byte, even when `RESTORE_FROM_EEPROM = false`). The next boot uses the startup pose |

Any pose saved by the first generated firmware (layout version 1, shoulder on D5, home 90°) is automatically rejected because the version and fingerprint differ. Changing anything in `JOINTS[]` also invalidates the saved pose.

### Servo first pulse at power-up (arm Uno, revision 3)

The sequence, from reset:

| Phase | Servo signal pin | What the servo does |
|---|---|---|
| Reset and USB bootloader (about 1 s), before `setup()` | floating input (cannot be changed in software) | may twitch on noise; an optional 10 kΩ signal-to-GND resistor per servo prevents this |
| `setup()` until that servo's attach | driven LOW, so no pulses | not commanded (analog servos go limp; some digital servos hold their last position) |
| Attach (200 ms after boot, then every 400 ms: Base, Shoulder, Elbow, Wrist, Gripper) | `attach()` plus the first `writeMicroseconds()` run with interrupts disabled | its **first pulse is the start angle** (45/90/90/0/0, or the restored pose) |
| After attach | ramped pulses, 1° every 15 ms | smooth motion toward commanded targets |

Why this is guaranteed: the Servo library only produces pulses from its Timer1 interrupt. With interrupts disabled around `attach()` plus the first write, no pulse can be produced until the channel already holds the start angle, calculated with the joint's own pulse range. The earlier revision wrote the pulse **before** `attach()`. In the installed Servo 1.3.0 AVR source that write is in fact stored and kept by `attach()`, but that is undocumented, and the range clamp it applies before `attach()` depends on member values that are only zero by accident of static initialisation. So it is no longer relied on.

**What this means when testing:** the first pulse jumps straight to the start angle with **no speed ramp**. A hobby servo has no position feedback, so a joint resting away from its start angle moves there at the servo's full speed when it attaches. Before you switch on servo power, move the arm by hand close to 45/90/90/0/0, keep clear, and remember that each joint will move one at a time, 400 ms apart.

---

## STEP 5 and 6: Firmware and dashboard

- `Car_Controller_Uno/Car_Controller_Uno.ino`: complete
- `Arm_Controller_Uno/Arm_Controller_Uno.ino`: complete
- `NodeMCU_ESP8266/NodeMCU_ESP8266.ino` plus `NodeMCU_ESP8266/dashboard.h`: complete. The dashboard is plain HTML5/CSS3/vanilla JS (about 24 KB) and needs no internet or CDN.

Dashboard features: Wi-Fi/Car/Arm status pills; a large E-STOP; a lock banner with HOLD TO RESET; a hold-to-move D-pad (one direction at a time; a second press is ignored); STOP and STOP ALL MOTORS; keyboard control on laptops (WASD/arrows, Space = stop, Esc = E-STOP); five sliders with commanded angle, servo output angle (commanded, not measured), min/max, ±5° buttons and per-joint HOME; HOME ALL; and a system panel (status, uptime, clients, I²C errors, latency, controller flags, event log). Slider dragging is throttled to at most one request every 100 ms per joint, and the final value is sent on release.

---

## STEP 7: Upload and run

1. **ESP8266 core:** Arduino IDE → *File → Preferences → Additional boards manager URLs*: `https://arduino.esp8266.com/stable/package_esp8266com_index.json`. Then *Tools → Board → Boards Manager* → install **esp8266 by ESP8266 Community** (3.1.2 is already installed on this PC).
2. **Board for the NodeMCU:** *Tools → Board → ESP8266 Boards → NodeMCU 1.0 (ESP-12E Module)*, Upload speed 115200, Flash size 4MB (FS:2MB OTA:~1019KB).
3. **Libraries:** *Tools → Manage Libraries* → install **Servo** (by Arduino). Wire, EEPROM, ESP8266WiFi and ESP8266WebServer come with the cores. No other library is used (RoboLink / RoboLinkWiFi are **not** used).
4. **Car Uno:** connect Uno #1 by USB, choose *Arduino Uno* and its COM port, open `Car_Controller_Uno.ino`, and upload. In Serial Monitor (115200) you should see `Car_Controller_Uno ready, I2C 0x08`.
5. **Arm Uno:** do the same with Uno #2 and `Arm_Controller_Uno.ino`. You should see `Arm_Controller_Uno ready, I2C 0x09` and the limits list. **Edit `JOINTS[]` first** if you have calibration values.
6. **NodeMCU:** open `NodeMCU_ESP8266/NodeMCU_ESP8266.ino` (the `dashboard.h` tab opens with it), choose the NodeMCU's COM port, and upload. In Serial Monitor (115200) you should see `Access point Robot_Control: started IP 192.168.4.1`. If the port does not appear, install the CP210x or CH340 USB driver that matches your NodeMCU.
7. **Connect:** on the phone or laptop, join the Wi-Fi **Robot_Control** with password **CHANGE_ME_BEFORE_USE (change before flashing)**. If the phone says "No internet", choose *Stay connected*. On Android, **turn off mobile data** so the browser does not send requests over the cellular network.
8. **Open** `http://192.168.4.1` (type the `http://` part). The page loads locked. When the area is clear, hold **HOLD TO RESET** for 1.5 s.
9. **Each car direction:** with the wheels lifted, hold FORWARD, BACKWARD, LEFT and RIGHT one at a time. Each wheel should match the table in Step 8. Fix any wrong direction with the INVERT/SWAP constants and re-upload the car Uno.
10. **Each servo:** move one slider slowly at a time and watch the joint follow (the "output" value is the commanded angle, not a measurement). Back off any joint before it reaches a mechanical stop, then write the safe value into `JOINTS[]`.
11. **E-stop and comm loss:** see tests G and H below.

---

## STEP 8: Staged test checklist

Do the stages in order. Do not move to the next stage until the current one passes.

**A. ESP8266 Wi-Fi** (NodeMCU on USB only, nothing else wired)
- [ ] Serial shows "Access point Robot_Control: started".
- [ ] The phone sees and joins Robot_Control.
- [ ] The on-board LED is solid (no controllers found yet).

**B. Dashboard loading**
- [ ] `http://192.168.4.1` loads on the phone and on the laptop.
- [ ] The Wi-Fi pill is green. Car and Arm are red ("offline"). The banner says "System locked after power-up".
- [ ] `http://192.168.4.1/api/status` shows JSON.

**C. I²C communication** (Unos on USB power, level shifter wired, **no motor or servo power yet**)
- [ ] All grounds are joined. Measure ≈3.3 V on the LV SDA/SCL pins and ≈5 V on the HV pins when idle.
- [ ] The Car pill turns green within 1 s, and Arm shows "syncing" then green ("limits loaded" appears in the log).
- [ ] Unplug Uno #1's SDA: within about 1 s Car turns red and "Car controller LOST" is logged. Plug it back in: it recovers and the drive is reset to STOP.
- [ ] The I²C error count stays steady while idle.

**D. Car motors, wheels lifted** (car battery on, car on a box)
- [ ] Hold RESET. The banner disappears.

  | Button | Left wheel | Right wheel |
  |---|---|---|
  | FORWARD | forward | forward |
  | BACKWARD | reverse | reverse |
  | LEFT | reverse (or stopped if PIVOT_TURNS) | forward |
  | RIGHT | forward | reverse (or stopped) |

- [ ] Releasing the button stops the wheels at once. STOP and STOP ALL MOTORS work.
- [ ] Pressing a second direction while holding one is ignored.
- [ ] Switching straight from FORWARD to BACKWARD gives a short pause (dead-time) and then reverse.

**E. Individual servos** (arm buck on, arm clear of obstacles)
- [ ] **Bench first, Uno #2 alone on USB, no NodeMCU:** Serial shows "EEPROM pose memory DISABLED … HOME (startup pose)", and `LIMITS` lists Base D3, Shoulder D11, Elbow D6, Wrist D9, Gripper D10 with homes 45/90/90/0/0.
- [ ] **One servo at a time:** with servo power off, connect only one servo, move its horn by hand close to its start angle, then switch servo power on. It should jump straight to the start angle once (first pulse, no ramp), then hold still. Send a small move (for example `SHOULDER:95`, then `SHOULDER:90`) to confirm the pin. Repeat for each servo.
- [ ] Wrist and gripper start at **0°**, which is at the edge of the provisional range. Watch these two in particular: if either presses against a hard stop or buzzes at 0°, switch off servo power and narrow `minDeg`/`homeDeg` in `JOINTS[]`.
- [ ] **All five servos:** place the arm close to 45/90/90/0/0 by hand, then switch on. The servos attach one at a time, 400 ms apart (Serial: "attached BASE" …).
- [ ] Each slider moves only its own servo, smoothly. The "output" angle ramps to the slider value (it is the commanded value; check the real joint by eye).
- [ ] ±5 buttons, per-joint HOME and HOME ALL work.
- [ ] Find each joint's real mechanical range, put safe limits in `JOINTS[]`, and re-upload. The sliders then show the new ranges automatically.
- [ ] Power-cycle the arm Uno and its supply. The arm goes to the startup pose 45/90/90/0/0 (with `RESTORE_FROM_EEPROM = true`: to the last saved pose, and "pose restored" is shown).

**F. Integrated movement** (on the floor, in an open area)
- [ ] Drive in all directions while moving the arm. Neither the NodeMCU nor the Unos reset (check uptime and the log).
- [ ] With two phones connected, the second phone gets "Another device is driving" while the first one is holding a direction, and either phone can stop the car.

**G. Emergency stop**
- [ ] While driving forward, press E-STOP. The car stops at once. The banner shows "EMERGENCY STOP ACTIVE". The D-pad and sliders are disabled.
- [ ] Arm: E-STOP while a joint is moving freezes it where it is.
- [ ] Arm priority: drag two sliders rapidly back and forth and press E-STOP mid-drag. Every joint freezes; no joint keeps moving toward a later slider value.
- [ ] After a short tap on RESET nothing changes. Holding it for 1.5 s unlocks, and nothing moves until you press something.
- [ ] **Reset refused:** with the e-stop active, unplug the I²C wire to Uno #1 and wait until Car shows offline, then hold RESET. The toast says "Reset refused: car controller offline" and everything stays locked. Repeat with Uno #2.
- [ ] **Controller drops after unlock:** unlock, then unplug Uno #1's I²C wire. The banner shows "WAITING FOR CONTROLLERS — Car controller offline", and the D-pad and sliders are disabled. Reconnect it: controls re-enable only once Car is back online.
- [ ] Serial check: on Uno #2 type `ESTOP`, then try `BASE:60`. It is rejected (`ERR rejected, code 4`). Type `UNLOCK` to finish.
- [ ] Laptop: the Esc key triggers the e-stop.
- [ ] The **physical switch** cuts motor power while a direction is held.

**H. Communication loss**
- [ ] Hold FORWARD, then turn off the phone's Wi-Fi. The car stops within about 0.5 s.
- [ ] Hold FORWARD, then switch the browser to another app or tab. The car stops.
- [ ] Hold FORWARD, then press the NodeMCU's RST button. The car stops within 0.5 s. After the reboot the dashboard shows "locked after power-up".
- [ ] Unplug the I²C cable to Uno #1 while driving. The car stops within 0.5 s (car watchdog).
- [ ] Unplug I²C to Uno #2. The arm holds its pose ("comm lost" appears after reconnect), and the sliders do not jump when it comes back.

**I. Power stability**
- [ ] Watch the servo rail with a multimeter during the heaviest arm motion. It stays at or above about 4.7 V.
- [ ] Watch the NodeMCU 5 V input while starting and reversing the motors. It stays at or above about 4.75 V. The uptime never resets.
- [ ] After 10 minutes of normal use, the L298N heatsink and the buck converters are warm, not hot.
- [ ] Low battery: the robot stops cleanly or a controller is reported offline, with no random motion.

---

## Unknowns you should confirm

- Physical limits for all five joints. The 0–180° limits are provisional. Wrist and gripper start at 0°, which is at the edge of that range.
- Servo pulse widths (544–2400 µs is the library default, not measured).
- The servo models, which decide whether 5 V/3 A is enough (§3.6).
- The car and arm battery voltage and chemistry (Uno VIN needs 7–12 V, §3.5).
- Whether the car buck has screw terminals as well as the USB-A port.
- The level-shifter module type (BSS138 expected).
- Whether you have a physical e-stop switch (§3.7).
