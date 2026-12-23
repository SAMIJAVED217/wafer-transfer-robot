# Wafer Transfer Robot

A mobile SCARA robot that picks wafers out of a green cassette and places them in the red cassette on the opposite side of the track. Team **Doped Up** (Tech University of Korea) built the firmware and calibration for the **2026 Semiconductor Wafer Transfer Robot Competition** (2026 반도체 웨이퍼 이송로봇 경진대회), 23 November to 7 December 2026.

<p align="center">
  <img src="docs/images/demo.gif" width="270" alt="Sped-up match footage: the robot drives past the lines, returns to the start, then moves a wafer from the green tray to the red tray">
</p>
<p align="center"><em>Match run 2, sped up: line run and return, then the first wafer transfer. <a href="media/match-run-2.mp4">Full video (5 min)</a></em></p>

## Result

**All 4 wafers moved from green to red trays**, with none dropped, for an official score of **280 points** in our best run.

| Scored | Calculation | Points |
|---|---|---:|
| All four lines, then back to the start box | 5 + 10 + 15 + 20 | 50 |
| Wafers picked | 4 × 20 | 80 |
| Red tray placements credited | 3 × 50 | 150 |
| **Total** | | **280** |

The fourth wafer goes into the red tray in the last seconds of the [match video](media/match-run-2.mp4). The official score credits three placements.

> [!IMPORTANT]
> **The sketch in this repo is not the exact code that scored 280.** It is the pre-match version (v2), which moves wafers first and drives the lines afterwards. The changes made between runs are listed under [Match-day changes](#match-day-changes) and are not in this file.

## The task

<img src="docs/images/arena.png" width="320" align="right" alt="Simulator view of the arena: a track with green and red trays alternating along both sides">

The track has a start box, four black lines, and green and red trays alternating along both sides.

- **Lines:** 5, 10, 15 and 20 points. All are lost if the robot does not return to the start box.
- **Wafers:** 20 points for a pick and 50 more for placing it in a red tray. A wafer that falls after placement does not count.
- Each wafer scores once.

Our approach was to work only at lines 1 and 3, where the green tray is on the right. The arm swings across the chassis to the red tray opposite, so the robot never has to turn.

<br clear="right">

## Hardware

<img src="docs/images/robot.png" width="280" align="right" alt="The robot: a wheeled base carrying a vertical Z axis and a two-link SCARA arm with a fork">

| Part | Detail |
|---|---|
| Controller | TETRIX PRIZM Pro (ESP32-S3) |
| Drive | 2 TorqueNADO motors, 40T to 80T (1:2), 2,880 counts per wheel turn |
| Arm J1, J2 | CAN servos, 25,000 pulses = 90° |
| Wrist J3 | 300° servo that sets the fork direction |
| Z axis | Stepper, 200 pulses = 1 mm |
| Sensors | IR line sensor (port 5), Z home sensor (port 6) |

<br clear="right">

## How the firmware works

```mermaid
flowchart LR
    A[Home wrist, Z, arm] --> B[Line 1<br/>levels 5, 6, 7]
    B --> C[Line 3<br/>level 5]
    C --> D[Drive past line 4<br/>by encoder distance]
    D --> E[Fold arm,<br/>reverse to start]
```

**Stopping at a line.** Braking on first detection leaves the robot somewhere different each time. Instead it overshoots, creeps back across the line, then creeps forward and stops on the edge. A reading counts only after three identical samples. From the edge it moves a measured offset (690 counts at line 1, 650 at line 3) to where the arm can reach.

**Moving a wafer.** Waypoints keep the fork close to a straight line through the tray opening. An empty fork enters in two moves. A loaded fork leaves in three slower ones. Z and the arm move together where it is safe.

**Returning home.** The robot reverses to an encoder position accumulated since the start, because counting lines backwards fails badly if one is missed.

**Failing safely.** Arm homing is tried three times, and a rejected arm move is retried once. Stalled wheels, missed lines and timeouts stop the robot. So does `BUTTON_A` or `!` over serial.

Some features are in the code but **switched off** in this version:

| Setting | Value | Effect |
|---|---:|---|
| `DRIVE_LIKE_V1` | 1 | Disables ramped acceleration, early slowdown and encoder heading correction |
| `USE_LINEAR` | 0 | Uses waypoints; the first straight-line test on 6 December lost the CAN link |
| `TIME_GUARD` | 0 | Warns when time is short but does not skip wafers |

## Problems we found on the track

| Symptom | Cause | Fix |
|---|---|---|
| Fork scraped the tray wall | Fork path was 3.5° off (up to 12 mm sideways) and the wrist servo was fitted backwards | Recomputed the path with a fixed fork direction (1.5 mm or less) and refitted the servo |
| Level 7 wafer fell | 13 mm lift was too small | 20 mm lift on level 7 only |
| Servo drives shut down | Acceleration of 45 or 70, not speed | Fixed acceleration at 30 |
| Line 4 not detected | Sensor did not pick it up | Drive one line pitch plus one wheel turn by encoder |
| Robot passed the start box | One missed line while reversing | Return by accumulated encoder distance |

### Match-day changes

Made between run 1 and run 2, and **not in the sketch here**:

1. Drive the lines and return first, to secure those 50 points, then move wafers.
2. Retrim the wrist on the red side from −6 to −8.
3. Lift 22 / 22 / 29 mm on levels 5 / 6 / 7. This sketch uses 13 / 13 / 20.
4. If the arm jams, back out of the tray, fold and go home.

<p align="center"><img src="docs/images/match-sequence.jpg" alt="Five frames from match run 2: aligning, inserting the fork, lifting out, crossing the chassis, wafer in the red tray"></p>

## Running it

The sketch needs `robot.h` and `robot.cpp`, which are **not included**: they came with the competition's example project. It will not compile without them.

1. Copy [`Wafer_Transfer_Competition.ino`](firmware/Wafer_Transfer_Competition/Wafer_Transfer_Competition.ino) into an example folder that has those files.
2. Place the robot in the start box with the arm folded, then upload.
3. Press the green START button. Keep a hand near `BUTTON_A`.

Every angle, height and offset was taught on one robot and one track. On another, set `TEST_MODE` to 1 first: it repeats the arm motion without driving. Code comments and serial output are in Korean.

## Repository

```text
firmware/Wafer_Transfer_Competition/   Arduino sketch (pre-match v2)
docs/presentation-ko.pptx              Team presentation, in Korean
docs/images/                           Images used on this page
media/match-run-2.mp4                  Match run 2, full length
```

## Team Doped Up

| Role | Members |
|---|---|
| Hardware: inspection, wiring, drivetrain | 이효신, 이현준 |
| Software: calibration, teaching tool, simulation, firmware | 윤택한, Muhammad Sami Javed ([@SAMIJAVED217](https://github.com/SAMIJAVED217)) |

All four worked on track integration. We used AI assistance for calibration and debugging.
