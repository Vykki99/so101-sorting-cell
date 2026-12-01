# Progress

Phase 0, bring-up, is done. Both arms move together, the overhead camera is locked, and the area the gripper can reach has been measured.

| Date | Step | Result |
| --- | --- | --- |
| 2026-10-31 | Install the robot software | Done. |
| 2026-10-31 | Name the two arms | Done. Follower and leader keep the same names after a reboot. |
| 2026-10-31 | Number the motors | Skipped. The motors were already numbered. |
| 2026-10-31 | Calibrate both arms | Done. The follower was calibrated a second time so its shoulder could reach as far as it should. |
| 2026-10-31 | Teleoperate | Done. The follower copies the leader smoothly. |
| 2026-11-06 | Set up the overhead camera | Done. Focus and brightness stay fixed under the LED strips. |
| 2026-11-06 | Teleoperate with the camera | Done. The camera view shows while the arms move. The first try failed until the follower was power-cycled. |
| 2026-11-06 | Measure the workspace | Done. The box the gripper can reach over the table is saved. |
| 2026-11-19 | Write the arm module | Done. Targets are clamped to the measured box, then played back as joint steps. |
| 2026-11-19 | Trace a 4 cm square | Done at 60 Hz. Closing error 5.7 mm. The gripper tip still shakes a little. |
| 2026-11-19 | Follow a hand-held marker | Done. The gripper followed smoothly and held still when the marker left the camera. |
| 2026-12-01 | Measure follow latency | 15 frames at 59.5 fps, about 250 ms. A manual count of the same clip was 14–16 frames. |
| 2026-12-01 | Measure tracking error | Marker held still at 6 positions. Mean error 15.8 mm, max 23.1 mm. |

Phase 1a is done. The gripper follows a hand-held marker, clamped to the workspace.

Next is Phase 1b: calibrate the camera and measure the camera-to-base error.
