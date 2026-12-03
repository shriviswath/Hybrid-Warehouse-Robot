# Wiring, harness and power

GPIO assignment is in the [README pinout table](../README.md#pinout-authoritative) —
the single source of truth. This document covers everything above the pin level.

![Circuit wiring diagram](../media/diagrams/circuit.jpg)

The pin-level view of the ESP32 side:

![Wiring and pin assignment](../media/diagrams/pinout.svg)

## Harness — ESP32 to Pixhawk

**Not currently fitted.** The cable was removed when flight moved to an RC
transmitter. To refit for issue O1:

```
ESP32 GPIO13 (TX) ──────────► Pixhawk TELEM2 pin 3 (RX)
ESP32 GPIO34 (RX) ◄────────── Pixhawk TELEM2 pin 2 (TX)
ESP32 GND         ─────────── Pixhawk TELEM2 pin 6 (GND)
                              Pixhawk TELEM2 pin 1 (5V) — NOT CONNECTED
```

Both sides are 3.3 V logic. No level shifter is required or wanted. TELEM2 is
`SERIAL2` in ArduPilot; TELEM1 stays free for a telemetry radio or a laptop.

## Power tree

![Power distribution](../media/diagrams/power-tree.svg)

The 4S pack feeds **four independent branches**:

| Branch | Source | Feeds | Status |
|---|---|---|---|
| ESC bus | PDB off the pack | 4 × SimonK 30 A → 4 × A2212 | as built |
| 12 V drive | **LM2596 buck**, set to 12 V | L298N motor input → 4 × 12 V gear motor; L298N's own 5 V regulator then feeds the ESP32 | as built |
| Servo rail | **UBEC, 5 V 3 A** | 2 × MG995 only | **isolated, but under-rated — see below** |
| Flight controller | **Pixhawk Power Module**, straight off the pack | Pixhawk, GPS, buzzer, safety switch, RC receiver | **correctly decoupled** |

All grounds commoned, ESP32 included.

### The flight controller is correctly decoupled

The Pixhawk runs from its own power module rather than the drive rail, so L298N
switching transients cannot reach it. That removes the brownout path that would
otherwise matter in flight, and it gives ArduPilot real battery telemetry. This was
the right call and it needs no further work.

### The servo rail is the weak branch

Two MG995 stall at roughly 2.5 A each. Against a 5 V 3 A UBEC that is a **5 A demand
on a 3 A supply**. Isolation is correct — the servos are not on the ESP32 regulator —
but the rating is not.

The failure mode is a servo brownout under load: the rack stalls partway, or the
gripper relaxes mid-lift and drops the cargo. It will not show up on an unloaded
bench test, which is why it has not bitten yet.

**Fit a 5–6 V BEC rated ≥ 6 A.** Nothing else in the power tree changes.

### Rules that are not negotiable

- Servos never run off the ESP32's regulator. An MG995 stall is 1.2–2.5 A each.
- All grounds commoned, including the ESP32's.
- Do not back-feed 5 V into TELEM2, and do not draw the ESP32's supply from it.
- An ESP32 reset under load is a sagging supply. Lower `slew` and `maxd` before
  suspecting firmware. Boot prints the reset reason; `BROWNOUT` is conclusive.
- Set the LM2596 output **before** connecting the L298N, and check it under load —
  an adjustable buck that drifts high puts over-voltage on the drive stage.

## Strapping pins

GPIO5 (ENA), GPIO12 (IN1) and GPIO14 (IN2) all move before user code runs: GPIO12 is
MTDI, GPIO5 pulses at boot, and GPIO14 emits a PWM burst from the ROM bootloader.

**Fit 10 kΩ pulldowns from ENA, IN1, IN2, IN3 and IN4 to GND at the L298N end.** No
firmware change prevents this behaviour.

GPIO2 (rack servo) is also a strapping pin. If a flash fails: hold BOOT, tap EN,
release BOOT, and disconnect GPIO12 and GPIO2 first.

## Flight controller mounting

Two items that are not optional on a vehicle with an arm hanging off the front:

1. **Open-cell foam loosely over the MS5611 barometer.** Without it, light and prop
   wash produce altitude drift that reads as a tuning fault.
2. **Gel pads or damped standoffs under the Pixhawk.** Four motors' vibration
   corrupts the accelerometer, and the attitude estimate follows it down.

Mount as near the centre of gravity as the frame allows, arrow forward. If it must be
rotated, set `AHRS_ORIENTATION` to match.

## Wire routing

The main harness currently runs high, between the arms, inside the propeller disc
plane. Lace it to the frame before props go on — issue B1.
