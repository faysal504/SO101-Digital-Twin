# SO-101 digital twin - validation report

Generated 2026-12-02 18:51 by `tests/so101_validate.m`.

**Result: 25 passed, 0 failed.**

| | Test | Result |
|---|---|---|
| PASS | Servo model = official STS3215 model (shaft 12.5 mm from body centre) | offset 12.500 mm, housing 45.2 x 24.7 x 35.7 mm |
| PASS | Official motor-3 placement fits your upper-arm screw holes | 6 holes, residuals [0.014 0.02 0.09 0.092 0.249 0.252] mm |
| PASS | Official motor-4 placement fits your forearm screw holes | 3 holes, residuals [0.086 0.095 0.174] mm |
| INFO | Official motor-2 placement vs your shoulder bracket | closest holes [0.82 0.87 0.92] mm (bracket differs slightly from the official part; official geometry used) |
| PASS | Wrist-roll axis crosses the wrist-flex axis (SO-100 wrist) | miss -7.82e-13 mm |
| PASS | Wrist-roll axis perpendicular to wrist-flex axis | 90.0000 deg |
| PASS | Pan axis vertical | tilt 0.0000 deg |
| PASS | Every CAD part belongs to a link | 0 unassigned |
| PASS | Links remain connected (joint origins/axes fixed in parent, 200 random poses) | max deviation 1.0e-13 |
| PASS | Joints 1-4 identical to the official URDF chain (100 random poses) | max difference 8.7e-14 |
| PASS | Upper arm J2-J3 = 116.00 mm (official) | 116.000 mm |
| PASS | Forearm J3-J4 = 135.00 mm (official) | 135.000 mm |
| INFO | Wrist + tool J4-TCP (your SO-100 wrist + MG90S gripper, from CAD) | 138.43 mm |
| PASS | Home-pose TCP = sum of the link vectors | TCP (331.73, -1.43, 279.67) mm |
| PASS | Units are millimetres (servo housing length 45.2 mm) | 45.22 mm |
| PASS | IK round trip with fixed approach angle (400 random collision-free poses) | 400/400 solved, max error 4.1e-13 mm |
| PASS | IK solutions respect the joint limits | max violation 0.0e+00 rad |
| PASS | Automatic IK finds every reachable target (150 targets) | 150/150, max error 3.5e-13 mm, mean time 5 ms |
| PASS | Targets beyond the reach are rejected | Target is out of reach (about 180 mm beyond the arm's maximum extension). |
| PASS | Targets below the table are rejected | Every solution for this target would collide with the table or the robot base. |
| PASS | Impossible approach angle is rejected or solved within limits | Target is within reach but every solution violates a joint limit. |
| PASS | Home pose is collision free | no contact |
| PASS | Arm leaning into the table is detected | links: lower_arm, wrist, gripper, finger_a, finger_b, pinion |
| PASS | Gripper closed (g = 0): pads touch | gap 0.000 mm |
| PASS | Gripper fully open: gap equals the commanded opening | gap 44.000 mm at g = 44.0 mm |
| PASS | Fingers stay symmetric about the TCP | centre offset 0.000 / 0.000 mm |
| INFO | Gripper pinion (from CAD) | 12 teeth, tip radius 12.54 mm -> pitch radius 10.75 mm (servo angle estimate) |
| PASS | Distance = sqrt(X^2+Y^2+Z^2) | 517.323 mm |
| INFO | Workspace (TCP, joint limits only, Z >= 0) | max horizontal reach 419 mm, max height 551 mm, max distance 554 mm |
| INFO | Theoretical max reach from the shoulder-lift axis | 389.4 mm (J2-J3 + J3-J4 + J4-TCP) |
| INFO | Timing | FK 0.113 ms, collision check 1.56 ms |
