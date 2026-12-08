# O1: Pixhawk link test

This test aims to close open issue O1: browser → ESP32 → MAVLink → Pixhawk. The first seven steps run with props off, and the step 8 hover runs on a tether with a safety pilot. Record each step in [`../hardware/tests/o1_link_test.csv`](../hardware/tests/o1_link_test.csv).

## 1. Parameters (Mission Planner → Config → Full Parameter List)

| Parameter | Set to | Why |
|---|---|---|
| `SERIAL2_PROTOCOL` | `2` | MAVLink 2 on TELEM2 |
| `SERIAL2_BAUD` | `115` | 115200, matching `MAV_BAUD` in the firmware. **The default is 57, the most likely cause of O1** |
| `BRD_SER2_RTSCTS` | `0` | No CTS/RTS wires are fitted. Without this setting the port can stay silent |
| `SR2_EXTRA1` | `10` | ATTITUDE at 10 Hz, so even `hybridbot` gets telemetry without `REQUEST_DATA_STREAM` |
| `SR2_EXTRA2` | `5` | VFR_HUD (altitude and climb rate) |
| `SR2_EXT_STAT` | `2` | SYS_STATUS (battery) |
| `SYSID_MYGCS` | `255` (default) | Must equal `GCS_SYSID` in the firmware, or ArduPilot ignores its RC overrides |
| `RC_OVERRIDE_TIME` | `1.0` | A stalled browser link releases the override within 1 s |
| `FS_THR_ENABLE` | `3` (LAND) indoors, `1` (RTL) only outdoors with a GPS lock | GPS is unusable indoors, so RTL there is unsafe |
| `RCx_OPTION` | `46` on a spare transmitter switch | "RC Override Enable" lets the safety pilot cut browser control. **Check the description of option 46 in Mission Planner before relying on it** |

**Write the parameters, then reboot the Pixhawk.** The serial-port parameters take effect only after a reboot.

## 2. Wiring

These are the three wires in `docs/02`: ESP32 GPIO13 → TELEM2 pin 3, GPIO34 ← pin 2, and GND → pin 6. Pin 1 (5 V) is never connected.

## 3. Firmware

Set `src_dir = hybridbot_fly` in `firmware/platformio.ini` and flash. This build prints `rxBytes`, `rxMsgs` and `rxHeartbeats` every 2 s. It also carries the duty cap and the CSV logger.

## 4. Steps and how to read them

| Step | Pass | If it fails |
|---|---|---|
| 1 | `rxBytes` climbs | Stuck at 0: TX/RX swapped, missing GND, wrong port (TELEM1 is `SERIAL1_*`), or the Pixhawk was not rebooted |
| 2 | `rxMsgs` and `rxHeartbeats` climb | Bytes climb but no messages: baud mismatch (`SERIAL2_BAUD`) or noise |
| 3 | FLIGHT tab shows the real mode and battery volts | Heartbeat seen but values read zero: the `SR2_*` rates are not set |
| 4 | Props off, safety switch on: **ARM** from the browser, move the sticks, and Servo Output 1–4 respond in Mission Planner | Arming refused: read the message in Mission Planner's HUD |
| 5 | While armed, turn the phone's WiFi off. The serial monitor prints `[fs] ... override released`, then `[fs] ... commanding LAND` | Nothing printed: the failsafe is not reached, so stop here |
| 6 | Flip the option-46 switch and confirm the browser sticks stop moving the outputs | — |
| 7 | Tethered hover in ALT_HOLD commanded from the browser, with the safety pilot's transmitter on. Save the `.bin` | — |

Only a pass at step 7 lets the paper claim *single-interface control*. Steps 1–6 alone support "MAVLink bridge verified on the bench". If step 7 is not reached, the paper keeps the framing of independent control channels sharing a frame and a power board.
