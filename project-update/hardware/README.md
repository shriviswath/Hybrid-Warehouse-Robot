# Hardware

Mechanical design, CAD and physical test data. This half of the project is
**Rishav Kamboj's work** — design, printing, assembly and airframe integration.

![SolidWorks views — side, front, top, isometric](cad/renders/cad-four-views.jpg)

> **`cad/step/` and `cad/stl/` are empty on purpose.** The renders above come from the
> project document. The exported geometry is Rishav's to commit — he is added as a
> collaborator in January, after the holiday period, so the history attributes the
> mechanical work to him. Nothing here is missing; it is scheduled.

## Construction

| Assembly | How |
|---|---|
| Quad airframe | **ready-made frame kit** — arms, motor mounts, centre plates |
| Lower platform, legs, drive mounts | **fully 3D-printed**, designed for this project |
| Manipulator — rack, pinion, carriage, gripper | **fully 3D-printed**, designed for this project |

The printed lower assembly carries the four driven wheels, doubles as the landing
gear, and mounts the rack-and-pinion manipulator forward of the rotor centroid.

## What goes here, and in what format

Native SolidWorks files are **not** committed. They are binary, large, unreadable
without a licence, and GitHub cannot preview them. Export instead:

| Directory | Format | Why |
|---|---|---|
| `cad/step/` | `.STEP` / `.STP` | Neutral, exact geometry. Opens in any CAD package. The useful archive |
| `cad/stl/` | `.STL` | GitHub renders STL in the browser — a reviewer sees the part without installing anything. Also the print format |
| `cad/renders/` | `.png` | Isometric and exploded views for the README and the paper |
| `tests/` | `.md` + `.csv` | Weight, thrust, CG and supply measurements |

Keep native `.SLDPRT` / `.SLDASM` in cloud storage and link them from this file. If
they must be versioned, use Git LFS — decide that before the first push, not after.
`.gitignore` already blocks the native formats so an accidental `git add .` cannot
bloat the repository.

## Bill of materials

### Aerial

| Item | Spec | Qty |
|---|---|---|
| Airframe | ready-made quad frame kit | 1 |
| Motor | A2212/13T, 1000 KV | 4 |
| ESC | SimonK, 30 A | 4 |
| Propeller | 1045 (10-inch) — **see accepted limitation A2** | 4 |
| Flight controller | Pixhawk 2.4.8 + buzzer + safety switch | 1 |
| GPS / compass | u-blox **M8N** with external compass | 1 |
| Power module | Pixhawk Power Module, straight off the pack — **fitted** | 1 |
| Power distribution board | PDB feeding the four ESCs | 1 |
| RC receiver | RadioLink **R8EF** → RCIN | 1 |
| Safety switch + buzzer | supplied with the Pixhawk | 1 |
| Battery | GenX 4S Li-Po, 6800 mAh, 20C–40C, 14.8 V | 1 |
| RC transmitter + receiver | borrowed; wired to Pixhawk RCIN. All flight to date | 1 |

### Ground and manipulator

| Item | Spec | Qty |
|---|---|---|
| Gearmotor | 12 V gear motor — four driven wheels, one per leg (front/rear × left/right) | 4 |
| Motor driver | HW-095 (L298N), 12 V in, 5 V out to the ESP32 | 1 |
| Buck converter | LM2596 adjustable, set to 12 V for the L298N | 1 |
| Servo | MG995 — rack-and-pinion lift, gripper | 2 |
| Servo UBEC | **5 V 3 A — under-rated, see issue B2** | 1 |
| Printed structure | PLA — lower platform, legs, manipulator | — |

### Control

| Item | Spec | Qty |
|---|---|---|
| MCU | ESP32 DevKit — one on the vehicle | 1 |
| Pulldown | 10 kΩ, on each L298N control line — **not yet fitted** (A5) | 5 |

All-up mass as built: **approximately 2.3 kg**, not weighed since final assembly.

> A second ESP32 served as a flight board in earlier revisions and has been removed.
> Propeller choice is unresolved: A2212 1000 KV with 1045 props is a 3S combination
> run on a 4S pack. See [`../docs/07-open-issues.md`](../docs/07-open-issues.md).

## Open mechanical and electrical items

Issue B2 — the 3 A servo UBEC against a 5 A stall demand — is the one electrical
item to fix. A1 and A3–A4 are accepted
unmeasured for this demonstrator. Record anything you do measure in `tests/`.

## Licence

MIT, same as the rest of the repository — see [`../LICENSE`](../LICENSE).
