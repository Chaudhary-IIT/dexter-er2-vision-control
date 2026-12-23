# Vision-based control of a five-axis robotic arm

[![tests](https://github.com/Chaudhary-IIT/dexter-er2-vision-control/actions/workflows/tests.yml/badge.svg)](https://github.com/Chaudhary-IIT/dexter-er2-vision-control/actions/workflows/tests.yml)
![MATLAB R2019b+](https://img.shields.io/badge/MATLAB-R2019b%2B-orange)
![Simulink](https://img.shields.io/badge/Simulink-model%20from%20code-blue)
![Python 3.10+](https://img.shields.io/badge/Python-3.10%2B-blue)
[![MIT](https://img.shields.io/badge/license-MIT-green)](LICENSE)

The Dexter ER2 is an educational arm built from hobby servos. It accepts position commands and reports nothing back, its joints have 4 to 6° of gear play, and it sags when it reaches out. We closed the loop with a webcam: four coloured markers give the joint angles, a PI controller designed from identified models corrects the servos, and a correction map learned from a few taught spots takes care of what the joint angles cannot show.

The same design method was first worked out on a nonlinear simulation of all five joints in MATLAB, checked against an independent Simulink model, and then moved to the real arm.

| Real arm, camera feedback on (4x speed) | Simulated pick-and-place, 100 g payload |
|:---:|:---:|
| <img src="docs/media/arm_demo.gif" width="360" alt="Dexter ER2 moving from its home pose to targets on a sheet"> | <img src="docs/media/simulation.gif" width="360" alt="Simulated arm following a pick-and-place path"> |

[Download the video of all five targets](docs/media/five_targets_2x.mp4?raw=true) (30 s at 2x speed, 4 MB) · [Read the full report](docs/report.pdf) (12 pages)

## Results

| | Before | After |
|---|---:|---:|
| Fingertip miss at five marked targets, mean | 16.2 mm (open loop) | **9.4 mm** |
| Fingertip miss at spots never taught, mean | 9.3 mm | **6.4 mm** |
| Shoulder steady-state error | 3.67° (open loop) | **0.64°** |
| Shoulder overshoot with 0.23 s dead time | 10.3° | **2.1°** |
| Picking a 28 mm cap, before and after teaching the grasp offset | 0 of 4 | **3 of 4** |
| Simulation: joint tracking error, five joints at once | 0.62 to 1.04° (SIMC PI) | **0.11 to 0.23°** |
| Simulation: tool-tip RMS error, pick-and-place path | 12.0 mm (SIMC PI) | **5.2 mm** |

- Phase margin 69 to 73°, gain margin above 12 dB and sensitivity peak at most 1.4 on every simulated joint. The margins hold up when delay, inertia, damping and gain are off: the worst sensitivity peak is 1.96, against 11.6 for the first design.
- The MATLAB code and the Simulink model share no code and agree to 4·10⁻¹⁵ degrees.
- The step-response and accuracy numbers from the real arm are recomputed from the lab records in [`results/hardware`](results/hardware) by the [test suite](python/tests/test_lab_data.py).

![Fingertip miss at the targets](docs/images/accuracy.png)

![Shoulder step responses measured by the camera](docs/images/shoulder_steps.png)

## How it works

![Control loop](docs/images/control_loop.svg)

**Sensing.** The camera looks at the arm from the side. Markers sit on the shoulder, elbow and wrist pivots and on the gripper. They are segmented in HSV, tracked from frame to frame and, after a fast move or a lost frame, found again by walking along the arm with the known link lengths. Readings that jump more than a joint can move in one sample are dropped.

<img src="docs/images/marker_tracking.jpg" width="600" alt="Marker tracking: camera view and colour mask">

**Modelling.** Step tests on the arm give a first-order model with 190 to 230 ms dead time for each joint. This dead time sets the limit for the whole camera loop.

![Step tests on the arm with fitted models](docs/images/step_identification.png)

**Control.** Gains come from one rule on every joint: the largest integral gain that keeps the sensitivity peak, the phase margin and a set of perturbed plants inside their limits. On the real arm the first version still overshot by 10°, because the integrator charged up during the dead time. Freezing it for half a second after each reference change fixed that. Once a joint has settled, its command is latched, otherwise the loop keeps hunting inside the gear play.

**Placing the tip.** Good joint angles still leave sag, bending and small length errors. The arm is taught a few spots, a ridge fit turns the offsets into a map, and leave-one-out error decides how complex the map may be. The base has no feedback, so it always arrives from the same side. Repeat visits to a spot then land within 5 mm of each other.

| Claw lowered over the cap | From above | Tip position marked at each target, final run |
|:---:|:---:|:---:|
| <img src="docs/images/claw_side.jpg" width="280" alt="Claw above the cap, side view"> | <img src="docs/images/claw_top.jpg" width="280" alt="Claw around the cap, top view"> | <img src="docs/images/target_sheet.jpg" width="300" alt="Target sheet with the marked tip positions"> |

**Simulation.** The virtual arm has five coupled servos with saturation, deadband, gravity, delay, quantisation and noise. Every part of the controller was switched off once to see what it is worth:

![Effect of removing one provision at a time](docs/images/ablation.png)

![Tracking in simulation](docs/images/tracking.png)

More detail: [controller design](docs/design.md) · [hardware setup and procedure](docs/hardware.md) · [data files](results/README.md)

## Repository

```
simulation/   nonlinear arm model, identification, design, studies; run_all.m runs everything
  simulink/   builds the Simulink model from native blocks and compares it with MATLAB
hardware/     hw01 ... hw13: the lab procedure from camera check to pick-and-place
  lib/        vision, kinematics, control loop, calibration, learning
  drivers/    webcam and servo card
  mock/       simulated arm and camera with the same interface, to run it all without hardware
python/       second implementation of the simulation and design, lab-data analysis, figures
results/      tables from the simulation and logs from the real arm
tests/        MATLAB/Octave tests
docs/         design notes, setup guide, report
```

## Running it

**Simulation** (MATLAB, or GNU Octave without the Simulink part), about 3 minutes:

```matlab
cd simulation
run_all
```

**Hardware code without the arm** (MATLAB with the Image Processing Toolbox). The mock reproduces the dead time, gear play and sag measured on the real one:

```matlab
cd hardware
addpath(pwd, fullfile(pwd, 'lib'), fullfile(pwd, 'mock'))
mkdir sandbox, cd sandbox
er2_mock_config
hw10_goto_points
```

**On the arm:** follow [docs/hardware.md](docs/hardware.md).

**Tests:**

```bash
cd tests && octave-cli run_tests.m      # or run_tests in MATLAB
pip install -e "python[test,figures]" && pytest python
python python/make_figures.py           # redraw the figures above
```

## Limits

- The side-view camera sees shoulder, elbow and wrist pitch. Base and wrist roll run on calibrated commands.
- 10 Hz and 0.2 s of dead time are enough for point-to-point moves, not for fast path tracking.
- The gripper is longer than upper arm and forearm together, so it cannot point straight down. Reliable positioning needs targets about 230 to 280 mm from the base axis, and picking was only validated at a taught spot.

A second camera for the base and a grasp planner that knows the claw geometry would be the next steps.

## Team

| Name | Roll number |
|---|---|
| Naman Kumar | B24259 |
| Namireddy Lokesh Reddy | B24260 |
| Vaishali | B24261 |
| Nikhil Meena | B24262 |
| Anushree Verma | B24233 |

Control Systems Laboratory project, School of Computing and Electrical Engineering, IIT Mandi, November 2026. Course instructor: Dr. Yanamula Venkata Karteek.

Released under the [MIT license](LICENSE).
