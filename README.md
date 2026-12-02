# SO-101 Digital Twin (MATLAB)

An interactive, kinematically exact digital twin of **your** SO-101 arm, built from your CAD file `arm_modified.STEP`. Your arm differs from the stock SO-101 in two places: it has an **SO-100 wrist** and a **custom MG90S rack-and-pinion gripper**.

![GUI](docs/gui_screenshot.png)

## Quick start

1. Open **MATLAB R2024b**. Only base MATLAB is needed, no toolboxes.
2. Go to this folder, for example `cd('C:\path\to\SO101_DigitalTwin')` (wherever you saved or cloned it).
3. Run:

```matlab
run_so101
```

The model is already built (`data/so101_model.mat`), so the window opens in a few seconds.
You only need the STEP file to rebuild the model. Put `arm_modified.STEP` in the folder that contains this project folder (see `model/so101_params.m`).

## Using the GUI

| Area | What it does |
|---|---|
| 3-D view | Real CAD geometry of every part. Drag to rotate, scroll to zoom. Buttons give Iso/Front/Side/Top views. Red/green/blue = X/Y/Z of the base frame, of every joint frame (J1–J5, the joint axis is the blue Z) and of the gripper TCP. |
| **Mode 1: Joint space** | One panel per joint shows its name, current value, min, max, a slider and a number box. Values are limited to the official SO-101 joint ranges. |
| **Mode 2: Cartesian (IK)** | Type X, Y, Z (mm) and press **Move to target**. Choose the approach angle: automatic, keep the current one, or fixed. Use the **jog** buttons (±X, ±Y, ±Z, step 1–50 mm) to move the gripper like a real robot. Unreachable targets are reported in red, with the reason, and the robot does not move. |
| Read-out | Gripper TCP X, Y, Z (mm) in the base frame; distance = √(X²+Y²+Z²); orientation (yaw = heading, pitch = tilt below horizontal, roll about the approach axis, all 0 at home); approach vector; gripper opening; collision status. |
| Buttons | **Home** (official zero pose), **Random pose**, **Sweep all joints** (moves each joint through its full collision-free range), **Stop**. **Block collisions** refuses any move that would hit the table or the base. **Show workspace** draws the reachable TCP cloud. |

### Moving the arm with the mouse

"Mouse moves robot" is ticked by default (bar under the 3-D view):

| Mouse action | Effect |
|---|---|
| Drag the **shoulder, upper arm, forearm or wrist** | turns that part's joint (J1, J2, J3, J4) and follows the mouse around the joint axis |
| Drag the **gripper** | moves the gripper in space (IK); the approach angle is kept while possible |
| **Shift** + drag the gripper | wrist roll (J5); the gripper point does not move |
| **Right-button** drag the gripper / a finger | opens or closes the fingers |
| Drag **empty space** or the base | turns the view; **scroll wheel** zooms |

While you drag, every slider, number box and the X, Y, Z / distance / orientation read-out update live. The line under the 3-D view shows the value being changed. Joint limits and collision blocking apply, just like with the sliders.

Tip: a joint is easiest to drag when you look along its axis. For example, use the **Side** view for the shoulder lift, elbow and wrist flex, and the **Top** view for the shoulder pan. Untick "Mouse moves robot" to get MATLAB's normal rotate/zoom back.

Scripting (degrees and mm):

```matlab
app = run_so101;
app.setJoints([30 -20 40 30 0], 25)   % 5 joint angles (deg) + gripper opening (mm)
[ok, msg] = app.moveTo([200 100 80])   % Cartesian move, automatic approach angle
[ok, msg] = app.moveTo([200 100 40], 90)  % ... gripper pointing straight down
s = app.state()                        % joints, TCP, distance, orientation, collision
```

## The kinematic model

**Base frame:**
- Origin on the shoulder-pan axis, at table level (the bottom of your base disc).
- Z up, X forward (the official SO-101 base X axis), Y to the left.
- Units are mm and degrees in the GUI (mm and radians in the code).

| Joint | Type | Axis | Range | Zero position |
|---|---|---|---|---|
| J1 shoulder_pan | revolute | vertical | −110° … +110° | arm facing +X |
| J2 shoulder_lift | revolute | horizontal (pitch) | −100° … +100° | upper arm vertical |
| J3 elbow_flex | revolute | parallel to J2 | −96.8° … +96.8° | forearm horizontal |
| J4 wrist_flex | revolute | parallel to J2 | −95° … +95° | gripper horizontal in the home pose |
| J5 wrist_roll | revolute | along the gripper | −157.2° … +162.8° | fingers open horizontally |
| J6 gripper | prismatic (2 symmetric fingers) | finger opening | 0 … 44 mm | – |

- Zero pose = the official SO-101 URDF zero (`so101_new_calib`, the convention used with LeRobot), an "L" shape. Joint directions are also the official ones.
- Distances between joint axes:
  - Shoulder-lift axis: 30.4 mm in front of the pan axis, 161.9 mm above the table.
  - Upper arm: 116.0 mm.
  - Forearm: 135.0 mm.
  - Wrist + gripper to the TCP: 138.4 mm.
  - The arm plane sits 1.43 mm to the side of the pan axis.
- In the home pose the TCP is at (331.7, −1.4, 279.7) mm, 433.9 mm from the base origin.
- Workspace: about 419 mm horizontal reach and 551 mm height above the table.

### Where the numbers come from

| Part | Source |
|---|---|
| Joints 1–4 (base → forearm) | Official SO-101 URDF `so101_new_calib.urdf` (TheRobotStudio/SO-ARM100). |
| Wrist (SO-100 part), wrist-roll axis, gripper, TCP, all 3-D parts | Your STEP file. |
| Joint limits | Official URDF. The gripper opening range was measured on the finger and rail geometry in your CAD. |

### What I found in your CAD (important)

Three servos in `arm_modified.STEP` (shoulder lift, elbow and wrist flex) are **swung out of their seats**. Each was held by a single screw-hole mate in the assembly, so it could pivot. Measured "as assembled", the arm would look 69 mm / 132 mm long instead of the official 30.4 mm / 116 mm (see `docs/cad_shoulder_as_assembled.png`).

Evidence that the official geometry is the right one for your arm:
- The STS3215 model in your CAD is identical to the official motor model: the shaft is 12.50 mm from the body centre.
- With the motors placed exactly where the official URDF puts them, their screw holes land on the screw holes of your parts:
  - upper arm: 6 holes, 0.01–0.25 mm;
  - forearm: 3 holes, 0.09–0.17 mm.
- Your shoulder bracket fits to about 0.85 mm, so it may be a slightly different revision.
- The wrist-roll axis of your SO-100 wrist crosses the wrist-flex axis exactly and is perpendicular to it. That agrees with the official SO-101 wrist to about 1 mm.

The model therefore uses the official placement. All links stay connected, and every servo sits in its holder (`docs/model_shoulder_reseated.png`).

## Development phases and how to check each one

| Phase | Result | How to test |
|---|---|---|
| 1 Research | SO-101: 5-DOF arm plus gripper, STS3215 servos, official URDF and limits | – |
| 2 CAD analysis | `cad_import/step_import.m` reads the STEP file and tessellates every solid in plain MATLAB. 11,532 of 11,537 faces converted, 313 part placements (84 distinct solids), units cm → mm. Finding above. | `cad = step_import('…\arm_modified.STEP'); cad_preview(cad, 'p.png')` |
| 3 Kinematic model | `model/so101_params.m` (all values with sources), `model/so101_build_model.m` | `so101_build_model(true)` rebuilds everything from the STEP |
| 4 Basic simulation | Links move correctly and stay connected | Press **Sweep all joints** |
| 5 GUI | `app/SO101DigitalTwin.m` | `run_so101` |
| 6 Forward kinematics | `model/so101_fk.m`; read-out panel | Move sliders and watch X, Y, Z and the distance |
| 7 Inverse kinematics | `model/so101_ik.m`: closed-form (pan + planar 3-link), all branches, joint limits, collision check. Exact to 1e-12 mm, about 3 ms. | Mode 2 tab; try `[600 0 150]` (unreachable) |
| 8 Validation | `tests/so101_validate.m`: **25/25 tests pass** → `docs/validation_report.md`, `docs/poses.png`, `docs/workspace.png` | `so101_validate` |
| + Mouse control | Drag the arm in the 3-D view: `tests/so101_test_mouse.m` checks it with simulated mouse rays (9/9 pass) | `so101_test_mouse` |

## Limitations (please read)

- **Kinematic simulation only.** Positions and orientations are exact. Masses, gravity, torques, servo speed, backlash and contact forces are **not** simulated. A dynamic twin would need Simscape Multibody plus measured masses and inertias.
- **Joint zero and limits** are the official URDF values. Your real robot's zero depends on its LeRobot calibration. When you compare with real servo readings, check for a constant offset per joint.
- **Collision checks** use the convex hull of each link against the table and against the base. Contact between two arm links (for example the gripper against the upper arm) is not checked.
- **Gripper servo angle** is an estimate. It comes from the pinion's tooth count (12 teeth, pitch radius 10.75 mm). The finger opening in mm is exact for the CAD geometry.
- Joints 1–4 assume your shoulder, upper arm and forearm are the official parts. The screw-hole fit supports this, but a direct measurement on the real arm is the final word. The axis-to-axis distances should be 116 mm (upper arm) and 135 mm (forearm).

## Files

```
run_so101.m                 start here
app/SO101DigitalTwin.m      GUI
model/so101_params.m        every constant + its source
model/so101_build_model.m   CAD -> model (link frames, meshes, servo seating, gripper)
model/so101_fk.m            forward kinematics
model/so101_ik.m            inverse kinematics (+ so101_kin.m, so101_pitch.m)
model/so101_collision.m     table / base collision check
cad_import/step_import.m    STEP AP203/AP214 reader + tessellator (no toolboxes)
tests/so101_validate.m      Phase 8 test suite
data/                       cached CAD import and the built model
docs/                       report, screenshots, CAD findings
```

The first-pass Phase 2 exploration (`cad_analysis/`, `so101_cad_side_top.png`) measured the CAD as assembled, with the servos out of their seats. The model above supersedes it, so it is kept only on the local disk and excluded from the repository (`.gitignore`).

## Rebuilding after a CAD change

Export the assembly again as `arm_modified.STEP` into the folder that contains this project folder, then run:

```matlab
addpath model cad_import tests
so101_build_model(true);   % about 1 minute
so101_validate             % check that everything still passes
```

## License

**All rights reserved** (see [LICENSE](LICENSE)). You are welcome to look at this project on GitHub. Copying, reusing, modifying or redistributing any part of it needs the author's written permission. The official SO-101 design data used here (TheRobotStudio/SO-ARM100) keeps its own Apache-2.0 license.
