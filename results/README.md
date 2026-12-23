# Results

## `simulation/`

Tables written by `simulation/run_all.m` in MATLAB, with Simulink and the Control System Toolbox installed.

| File | Content |
|---|---|
| `T1_identification` | fitted models M0, M1, M2 per joint with estimation, validation and large-step fit |
| `T2_interaction_RGA` | relative gain array at four frequencies |
| `T3_kd_selection` | largest admissible integral gain and command noise for every derivative gain |
| `T4_margins_poles` | gains, margins and poles, first and final design, nominal and perturbed |
| `T4b_toolbox_crosscheck` | the same margins from the Control System Toolbox |
| `T5_positioning_S1_S2` | single and simultaneous joint moves with a load step |
| `T6_tracking_S3` | pick-and-place path with a 100 g payload |
| `T7_ablation`, `T7b_ablation_margins` | controller provisions switched off one at a time |
| `T8_noise_sweep` | sensor noise from zero to four times nominal |
| `T9_parameter_variation_S3` | fixed gains on a changed plant |
| `T10_sampling_time` | sample times from 10 to 60 ms |
| `T11_matlab_vs_simulink` | difference between the two implementations |

## `hardware/`

Recorded on the arm on 12, 16 and 17 November 2026. Angles in degrees from the home pose, measured by the camera.

| Folder | Content |
|---|---|
| `step_tests/` | open-loop steps at camera frame rate, with the exact send times in `*_events.csv` |
| `static/` | command stepped slowly up and down, shows the gear hysteresis |
| `closed_loop/` | ±20° steps and smooth moves; the file name gives joint, reference, controller and what was changed |
| `tasks/` | ruler measurements at the targets, pick attempts, joint log of the final five-target run |
| `models_and_gains.csv` | identified models and controller gains |
| `calibration.csv` | command to angle map of the base, shoulder, elbow and wrist pitch |

One run is left out: ±20° steps on three joints at once with the first controller. The markers were lost during that run, so its angles are not usable.

`python/er2/lab.py` loads these files and computes overshoot, steady error and IAE.
