# Guidance and Control of a Small UAV: 6-DOF Simulation and Autopilot (AE 700)

Course project for **AE 700, Guidance and Control of Unmanned Autonomous Vehicles** (IIT Bombay, Prof. Shashi Ranjan Kumar). Starting from a blank Simulink template, we built the full simulation chain for a fixed-wing UAV: coordinate frames and animation, 6-DOF equations of motion, aerodynamic and propulsion forces with wind gusts, trim and linear models, and finally lateral and longitudinal autopilots. The project follows *Small Unmanned Aircraft: Theory and Practice* (Beard and McLain), chapters 2 to 6.

The aircraft is the **RQ-2B Pioneer** (190.5 kg, 5.15 m span, trimmed at 35 m/s). All parameters are in [`0. Parameters/pioneer_parameters.m`](0.%20Parameters/pioneer_parameters.m).

![RQ-2B Pioneer](docs/rq-2b-pioneer-drawing.png)

## What is in each folder

| Folder | Task | What it does |
| :-- | :-- | :-- |
| `0. Parameters` | Setup | Airframe and aerodynamic coefficients, simulation settings (0.02 s step, 30 s run), wind and gust parameters |
| `00. Tools` | Helpers | Euler ↔ quaternion ↔ rotation-matrix conversions and the `hat` operator |
| `1. Coordinate Frames` | Task 1 | Aircraft drawn from vertices and faces, rotated and translated by the state. `task_1_iv` swaps the order (translate, then rotate) to show the effect |
| `2. Kinematics and Dynamics` | Task 2 | 6-DOF equations of motion as a Simulink s-function (`mav_dynamics.m`), connected to the animation, with state plots. Used to check the roll–yaw coupling caused by `Jxz` |
| `3. Forces and Moments` | Task 3 | `forces_moments.m`: gravity, aerodynamic and propulsion forces and moments in the body frame, plus airspeed, angle of attack, sideslip and wind vectors. Gusts are added to steady wind |
| `4. Linear Design Models` | Task 4 | `mavsim_trim.slx` and `compute_trim.m` (Simulink `trim`), then `compute_tf_model.m` and `compute_ss_model.m` (`linmod`). `task_4_iv` is wings-level flight, `task_4_v` is a constant turn |
| `5. Autopilot Design` | Task 5 | Gain design in `Auto_pilot_parameters.m` and one Simulink model per autopilot loop; plots (`.fig` and `.eps`) in `Plots/` |

`AE700-project-statement.pdf` is the original assignment.

## How to run

You need MATLAB with Simulink and the Control System Toolbox (for `tf` and `rlocus`). Each task folder is self-contained and adds `00. Tools` to the path itself, so run from inside the folder.

| Task | Folder | Run |
| :-- | :-- | :-- |
| 1(iii), 1(iv) | `1. Coordinate Frames/task_1_iii`, `task_1_iv` | `task1.slx` |
| 2(iiia), 2(iiib) | `2. Kinematics and Dynamics/task_2_iiia`, `task_2_iiib` | `task2.slx` |
| 3 | `3. Forces and Moments/task_3` | `task3.slx` |
| 4(iv), 4(v) | `4. Linear Design Models/task_4_iv`, `task_4_v` | `mavsim_trim.slx`, then `compute_trim.m`, then `task4.slx` |
| 5 | `5. Autopilot Design` | `Auto_pilot_parameters.m`, then the `.slx` model you want |

For task 5, the models are:

- `Lateral_autopilot_design_Roll_only.slx`: roll-attitude hold
- `Lateral_autopilot_design_2.slx`: roll, course and sideslip hold
- `longitudanal_altitude_controller_using_pitch_2.slx`: pitch and altitude hold
- `longitudanal_airspeed_controller_using_pitch_2.slx`: airspeed hold through pitch
- `longitudanal_airspeed_controller_using_throttle_2.slx`: airspeed hold through throttle

## Model

- **Dynamics:** 12-state rigid-body model (position, body velocities, Euler angles, body rates) with full inertia including `Jxz`.
- **Aerodynamics:** linear coefficient model in lift, drag, side force and the three moments, with propeller thrust and torque from a motor model.
- **Wind:** steady wind of (3, 2, 0) m/s in north, east and down, plus gusts with Dryden-style parameters (σu = σv = 1.06 m/s, σw = 0.7 m/s) from `wind_parameters.m`.
- **Trim:** `compute_trim.m` takes airspeed, flight-path angle and turn radius and solves for states and controls. Wings-level flight uses α = 5° and γ = 0; the turn case uses load factor 1.2 and CL = 0.8.
- **Linear models:** transfer functions (roll, course, pitch, altitude, airspeed) and the state-space models, obtained at the trim point.

## Autopilot design

Loops are closed successively, as in the textbook: a fast inner loop on attitude and a slower outer loop on the quantity we care about, designed from the trim-point transfer functions with a bandwidth separation of about 5 between loops.

| Loop | Controller | Actuator |
| :-- | :-- | :-- |
| Roll attitude | PD, with an optional integrator for disturbance rejection (root locus used to choose the integral gain) | aileron |
| Course | PI around the roll loop | commanded roll |
| Sideslip | PI | rudder |
| Pitch attitude | PD | elevator |
| Altitude | PI around the pitch loop | commanded pitch |
| Airspeed | PI, either through pitch or through throttle | pitch or throttle |

Design inputs: damping 0.7 (0.8 for pitch), 40° actuator limits, and 20° maximum attitude error. All gains are computed from the aircraft data in `Auto_pilot_parameters.m`; nothing is tuned by hand.

### Step responses

Reference in red, response in blue. Each plot is a step in the command.

| Roll hold (10°, with disturbance and integrator) | Course hold (10°) |
| :-: | :-: |
| ![Roll hold](docs/roll-hold-with-disturbance.png) | ![Course hold](docs/course-hold.png) |

| Sideslip hold (0°) | Pitch hold |
| :-: | :-: |
| ![Sideslip hold](docs/sideslip-hold.png) | ![Pitch hold](docs/pitch-hold.png) |

| Altitude hold through pitch (10 m) | Airspeed hold through throttle (15 m/s) |
| :-: | :-: |
| ![Altitude hold](docs/altitude-hold.png) | ![Airspeed hold](docs/airspeed-hold-throttle.png) |

The remaining plots, including control-surface deflections and the roll cases without the integrator, are in `5. Autopilot Design/Plots/` as `.fig` and `.eps`.

## Reference

R. W. Beard and T. W. McLain, *Small Unmanned Aircraft: Theory and Practice*, Princeton University Press, 2012.
