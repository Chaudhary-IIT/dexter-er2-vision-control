# Hardware setup and procedure

## What you need

- Dexter ER2 arm with its servo card, 5 V supply and USB cable
- Windows PC with MATLAB, the Image Processing Toolbox and the vendor's motion profile GUI
- USB webcam (we used a Logitech C270) with the *MATLAB Support Package for USB Webcams*
- Four bright markers of about 1.5 cm, a ruler, and [`hardware/target_sheet.pdf`](../hardware/target_sheet.pdf) printed at 100 %

![Arm reaching over the target sheet](images/arm_reaching.jpg)

The card only listens to the vendor GUI; frames sent from MATLAB directly to the COM port were ignored. `drivers/er2_hw_open` therefore loads the GUI's .NET assembly into MATLAB, presses its Connect button from code and moves its sliders. If the GUI is installed somewhere else, change `GUIDIR` in that file.

## Markers and camera

Markers go on the side of the arm: shoulder pivot, elbow pivot, wrist pivot, gripper. A marker that is off its pivot shows up as cross-talk, which `hw02_marker_setup` measures. The camera stands side-on, 50 to 70 cm away, and must not be moved after calibration. Keep the light constant.

## Pre-run checklist

Before starting a hardware experiment, verify the following:

- Confirm that the 5 V servo supply and USB connection are secure.
- Ensure the camera is positioned 50–70 cm from the arm.
- Check that all four coloured markers are clearly visible.
- Verify that the lighting is consistent and the camera has not moved since calibration.
- Keep the arm's movement area clear of obstacles.
- Keep the power switch accessible throughout the experiment.

Run `hw01_camera_check` and `hw02_marker_setup` before proceeding with the control experiments.

## Procedure

Start every session with `cd hardware` and `addpath lib drivers`.

| Script | What it does |
|---|---|
| `hw01_camera_check` | view and frame rate |
| `hw02_marker_setup` | marker colours, home angles, sign, noise, cross-talk |
| `hw03_static_test` | gain, offset and hysteresis of one joint |
| `hw04_step_test` | step test of one joint at camera frame rate |
| `hw05_identify_design` | models and gains for all measured joints |
| `hw06_closed_loop` | steps or smooth moves with the chosen controller, provisions can be switched off |
| `hw07_summary` | one table for all runs, simulation next to measurement |
| `hw08_calibrate_arm` | geometry, camera orientation, command to angle maps, base, gripper |
| `hw09_recalibrate_joints` | camera part only, after the camera or a marker has moved |
| `hw10_goto_points` | five crosses on the target sheet, camera loop on or off |
| `hw11_teach_correction` | teach a few spots and fit the correction map |
| `hw12_goto_any` | any spot typed in as distance and offset |
| `hw13_pick_place` | pick, lift, show, put back |

Between sessions, `er2_cam_test` tells whether the markers are still found and the calibration still holds. `er2_point_correct` stores the misses measured at the five crosses for the next run, and `er2_grip_setup` sets the gripper values.

Logs and plots end up in `hw_results/`.

## Safety

- Keep a hand on the power switch whenever a script is run for the first time.
- Every command is clamped to `er2_hw_limits`, and targets are checked for reach before anything moves.
- Never leave the arm pressing on the table or on an object. A stalled servo buzzes and heats up.
- If the arm shakes although the command is constant, switch it off and on again.
