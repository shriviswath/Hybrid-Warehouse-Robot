# Netlist

Every connection on the vehicle, as built. Use this when redrawing the circuit in any
tool — the diagram follows this table, not the other way round.

## Power

| From | To | Notes |
|---|---|---|
| 4S pack + / − | PDB | XT60. 14.8 V nominal |
| PDB | 4 × ESC, power pair | one pad pair per ESC |
| PDB | Pixhawk Power Module, input | |
| Pixhawk Power Module | Pixhawk **POWER** port | 6-pin; supplies the FC and gives battery telemetry |
| 4S pack + / − | LM2596 input | |
| LM2596 output | L298N **+12 V** / **GND** | set the output to 12 V *before* connecting |
| L298N **+5 V** | ESP32 **VIN** | the module's onboard regulator |
| 4S pack + / − | UBEC input | |
| UBEC output 5 V / GND | both MG995 servos | **3 A rated against ~5 A stall — issue B2** |
| — | all grounds commoned | pack, PDB, L298N, ESP32, UBEC, Pixhawk |

## Aerial signal

| From | To | Notes |
|---|---|---|
| Pixhawk **MAIN OUT 1** | ESC 1 signal | motor order is set here, not in firmware |
| Pixhawk **MAIN OUT 2** | ESC 2 signal | |
| Pixhawk **MAIN OUT 3** | ESC 3 signal | |
| Pixhawk **MAIN OUT 4** | ESC 4 signal | |
| ESC 1–4, three phases | A2212 1000 KV motors | swap any two leads to reverse rotation |
| u-blox **M8N GPS + compass** | Pixhawk **GPS** + **I²C** ports | external compass; set compass priority to it |
| **RadioLink R8EF** receiver | Pixhawk **RCIN** | all flight to date |
| Safety switch | Pixhawk **SWITCH** | `BRD_SAFETYENABLE = 1` |
| Buzzer | Pixhawk **BUZZER** | |

## Ground signal — ESP32 to L298N

| ESP32 | L298N | Function |
|---|---|---|
| GPIO 5 | ENA | left enable, PWM, LEDC ch0 |
| GPIO 12 | IN1 | left direction A |
| GPIO 14 | IN2 | left direction B |
| GPIO 27 | IN3 | right direction A |
| GPIO 26 | IN4 | right direction B |
| GPIO 25 | ENB | right enable, PWM, LEDC ch1 |

L298N **OUT1/OUT2** → front-left + rear-left motors in parallel.
L298N **OUT3/OUT4** → front-right + rear-right motors in parallel.

**Fit 10 kΩ pulldowns from ENA, IN1, IN2, IN3, IN4 to GND at the L298N end.**

## Manipulator

| ESP32 | To | Function |
|---|---|---|
| GPIO 2 | MG995 #1 signal | rack-and-pinion lift, 180° retracted → 40° extended, LEDC ch2 |
| GPIO 4 | MG995 #2 signal | gripper, 0° closed → 60° open, LEDC ch3 |

Servo power and ground come from the UBEC, **never** from the ESP32.

## Not connected

| From | To | Why |
|---|---|---|
| ESP32 GPIO 13 (TX) | Pixhawk TELEM2 pin 3 (RX) | cable removed — issue O1 |
| ESP32 GPIO 34 (RX) | Pixhawk TELEM2 pin 2 (TX) | cable removed — issue O1 |
| ESP32 GND | Pixhawk TELEM2 pin 6 | would be needed if refitted |
| — | TELEM2 pin 1 (5 V) | **never connect** — do not back-feed the ESP32 |

The MAVLink client is present in both firmware builds and currently has no peer.
