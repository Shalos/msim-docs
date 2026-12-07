# Example Library Catalog (43 Models)

The `msim-gui` distribution ships with **43 ready-to-run multibody models** stored in `msim-gui/assets/examples/` and indexed by `msim-gui/assets/examples/catalog.json`. Every model has been verified end-to-end in headless simulation (`msim-editor --headless`) for structural validity, constraint residuals, and energy/signal integrity.

The library is organized into six progressive categories—from classic planar and spatial textbook mechanisms through individual joints, force elements, expression-driven motion profiles, closed-loop controllers, and full signal-analysis workspaces.

## Opening Examples in `msim-gui`

You can launch any example in three ways:

1. **Menu bar:** Choose **File → Open example...** and browse by category or search by tag.
2. **Library panel:** Open the **Library** dock panel inside the editor and double-click any card to load the `.msim` scene directly.
3. **Command line:** Pass the repository-relative asset path with `--open`:

```bash
msim-editor --open assets/examples/models/crankslider.msim
```

> **Tip:** After opening an example, press **F5** (or click **Run** in the toolbar) to simulate, use the **Timeline** scrubber to replay motion, and inspect signals in the **Plots**, **Matrices**, **Diagram**, and **Properties** panels. See [Getting Started](../getting-started.md) and [Simulation, Playback & Analysis](../simulation-and-analysis.md) for a full workspace tour.

---

## 1. Mechanism Models (13 Examples)

Complete planar (2D) and spatial (3D) multibody mechanisms spanning kinematic linkages, gravity-driven pendulums, automotive suspensions, and classical closed-loop spatial benchmarks.

| # | Example | File | Mode | Analysis | Verified DOF | Duration / $\Delta t$ | Key Features & Tags |
|---|---|---|---|---|---|---|---|
| 1 | [Crank-Slider](models/crankslider.md) | `models/crankslider.msim` | Planar 2D (Y-up) | Kinematic | 0 | $10.0\text{ s}$ / $0.01\text{ s}$ | Constant-speed crank driver, inverse-dynamics effort; `planar`, `kinematic`, `revolute`, `prismatic`, `driver` |
| 2 | [Double Pendulum](models/doublepend.md) | `models/doublepend.msim` | Planar 2D (Y-up) | Kinematic | 0 | $4.0\text{ s}$ / $0.01\text{ s}$ | Two synchronized angular drivers, rigid-sweep verification; `planar`, `kinematic`, `revolute`, `driver` |
| 3 | [Crank-Slider (C7)](models/crankslider_c7.md) | `models/crankslider_c7.msim` | Planar 2D (Y-up) | Dynamic | 1 | $5.0\text{ s}$ / $0.01\text{ s}$ | Closed-loop Grashof four-bar swinging under gravity; `planar`, `dynamic`, `four-bar`, `gravity` |
| 4 | [Dynamic Pendulum](models/dynpend.md) | `models/dynpend.msim` | Planar 2D (Y-up) | Dynamic | 1 | $5.0\text{ s}$ / $0.01\text{ s}$ | Nonlinear large-angle compound pendulum released from horizontal; `planar`, `dynamic`, `revolute`, `gravity` |
| 5 | [Spatial Pendulum](models/spatial_pendulum.md) | `models/spatial_pendulum.msim` | Spatial 3D (Z-up) | Dynamic | 3 | $4.0\text{ s}$ / $0.01\text{ s}$ | 3D ball-and-socket pendulum under Z-up gravity; `spatial`, `dynamic`, `spherical`, `z-up`, `gravity` |
| 6 | [Spatial Slider-Crank](models/spatial_slidercrank.md) | `models/spatial_slidercrank.msim` | Spatial 3D (Y-up) | Dynamic | 1 | $4.0\text{ s}$ / $0.01\text{ s}$ | R-S-U-P spatial closed loop with passive spin eliminated; `spatial`, `dynamic`, `slider-crank`, `universal`, `gravity` |
| 7 | [Cardan Shaft](models/cardan_shaft.md) | `models/cardan_shaft.msim` | Spatial 3D (Y-up) | Dynamic | 1 | $4.0\text{ s}$ / $0.01\text{ s}$ | Zero-gravity 30° universal joint + dual distance bearings; `spatial`, `dynamic`, `universal`, `distance`, `shaft` |
| 8 | [Quarter Car Suspension](models/quarter_car.md) | `models/quarter_car.msim` | Spatial 3D (Z-up) | Dynamic | 2 | $4.0\text{ s}$ / $0.01\text{ s}$ | Sprung chassis, unsprung wheel, suspension & tire springs; `spatial`, `dynamic`, `automotive`, `suspension`, `spring-damper`, `z-up` |
| 9 | [2D Spring Pendulum](models/spring_pendulum2d.md) | `models/spring_pendulum2d.msim` | Planar 2D (Y-up) | Dynamic | 3 | $5.0\text{ s}$ / $0.01\text{ s}$ | Unconstrained elastic pendulum bob on a linear spring-damper; `planar`, `dynamic`, `spring-damper`, `gravity` |
| 10 | [Four-Bar Linkage](models/four_bar_linkage.md) | `models/four_bar_linkage.msim` | Planar 2D (Y-up) | Kinematic | 0 | $4.0\text{ s}$ / $0.01\text{ s}$ | Grashof crank-rocker with coupler midpoint POI sensor; `planar`, `kinematic`, `four-bar`, `sensor` |
| 11 | [Scotch Yoke](models/scotch_yoke.md) | `models/scotch_yoke.msim` | Planar 2D (Y-up) | Kinematic | 0 | $3.5\text{ s}$ / $0.01\text{ s}$ | Uniform crank rotation to pure harmonic yoke translation; `planar`, `kinematic`, `revolute`, `prismatic`, `yoke` |
| 12 | [Cart-Pole](models/cart_pole.md) | `models/cart_pole.msim` | Planar 2D (Y-up) | Dynamic | 2 | $4.0\text{ s}$ / $0.005\text{ s}$ | Inverted pendulum on a spring-centered sliding cart; `planar`, `dynamic`, `cart-pole`, `inverted-pendulum`, `gravity` |
| 13 | [Spatial RSSR Linkage](models/spatial_rssr.md) | `models/spatial_rssr.msim` | Spatial 3D (Y-up) | Dynamic | 2 | $3.0\text{ s}$ / $0.005\text{ s}$ | Orthogonal-shaft R-S-S-R spatial mechanism with torque & damping; `spatial`, `dynamic`, `rssr`, `spherical`, `revolute` |

---

## 2. Joints (7 Examples)

Focused, single-concept demonstrations isolating all seven kinematic joint types supported by `msim-core` across planar (2D) and spatial (3D) formulations.

| # | Example | File | Mode | Analysis | Verified DOF | Duration / $\Delta t$ | Key Features & Tags |
|---|---|---|---|---|---|---|---|
| 14 | [Revolute Joint](joints/revolute_joint.md) | `joints/revolute_joint.msim` | Planar 2D (Y-up) | Dynamic | 1 | $4.0\text{ s}$ / $0.01\text{ s}$ | Single-DOF planar hinge supporting a gravity pendulum; `joint`, `revolute`, `planar`, `dynamic` |
| 15 | [Prismatic Joint](joints/prismatic_joint.md) | `joints/prismatic_joint.msim` | Planar 2D (Y-up) | Dynamic | 1 | $4.0\text{ s}$ / $0.01\text{ s}$ | Single-DOF sliding carriage oscillating on a rail with spring; `joint`, `prismatic`, `planar`, `spring-damper` |
| 16 | [Fixed Joint](joints/fixed_joint.md) | `joints/fixed_joint.msim` | Planar 2D (Y-up) | Dynamic | 1 | $4.0\text{ s}$ / $0.01\text{ s}$ | Cantilever bracket welded to ground carrying a tip pendulum; `joint`, `fixed`, `revolute`, `planar` |
| 17 | [Spherical Joint](joints/spherical_joint.md) | `joints/spherical_joint.msim` | Spatial 3D (Y-up) | Dynamic | 3 | $3.5\text{ s}$ / $0.005\text{ s}$ | 3-DOF ball-and-socket pendulum in conical/nutating motion; `joint`, `spherical`, `spatial`, `dynamic` |
| 18 | [Cylindrical Joint](joints/cylindrical_joint.md) | `joints/cylindrical_joint.msim` | Spatial 3D (Y-up) | Dynamic | 2 | $3.5\text{ s}$ / $0.005\text{ s}$ | 2-DOF collar translating and spinning simultaneously on a column; `joint`, `cylindrical`, `spatial`, `spring-damper` |
| 19 | [Distance Joint](joints/distance_joint.md) | `joints/distance_joint.msim` | Spatial 3D (Y-up) | Dynamic | 5 | $3.5\text{ s}$ / $0.005\text{ s}$ | 1-constraint radial rod forming a spatial conical pendulum; `joint`, `distance`, `spatial`, `conical-pendulum` |
| 20 | [Universal Joint](joints/universal_joint.md) | `joints/universal_joint.msim` | Spatial 3D (Y-up) | Dynamic | 1 | $4.0\text{ s}$ / $0.01\text{ s}$ | 2-DOF Hooke/Cardan cross joint coupling angled 3D shafts; `joint`, `universal`, `spatial`, `cardan` |

---

## 3. Forces & Contact (9 Examples)

Standalone demonstrations of every force element, spring-damper, compliant bushing, dissipative law, and penalty collision contact response in `msim`.

| # | Example | File | Mode | Analysis | Verified DOF | Duration / $\Delta t$ | Key Features & Tags |
|---|---|---|---|---|---|---|---|
| 21 | [Gravity Force](forces/gravity_force.md) | `forces/gravity_force.msim` | Planar 2D (Y-up) | Dynamic | 6 | $2.0\text{ s}$ / $0.002\text{ s}$ | Dropped sphere & projectile impacting a beveled anvil; `force`, `gravity`, `contact`, `planar` |
| 22 | [Applied Force](forces/applied_force.md) | `forces/applied_force.msim` | Planar 2D (Y-up) | Dynamic | 1 | $4.0\text{ s}$ / $0.01\text{ s}$ | Expression-modulated sinusoidal thruster on a spring rail; `force`, `applied-force`, `expression`, `planar` |
| 23 | [Applied Torque](forces/applied_torque.md) | `forces/applied_torque.msim` | Planar 2D (Y-up) | Dynamic | 1 | $4.0\text{ s}$ / $0.01\text{ s}$ | Time-varying torque oscillating a spoked flywheel; `force`, `applied-torque`, `flywheel`, `planar` |
| 24 | [Torsional Spring-Damper](forces/torsional_spring_damper.md) | `forces/torsional_spring_damper.msim` | Planar 2D (Y-up) | Dynamic | 1 | $4.0\text{ s}$ / $0.005\text{ s}$ | Rotary lever settling from 60° under torsional $k_\theta, c_\theta$; `force`, `torsional`, `spring-damper`, `planar` |
| 25 | [6-DOF Bushing Force](forces/bushing_force.md) | `forces/bushing_force.msim` | Spatial 3D (Y-up) | Dynamic | 6 | $3.0\text{ s}$ / $0.005\text{ s}$ | Spatial mass suspended on a compliant 6-DOF elastomeric mount; `force`, `bushing`, `spatial`, `6-dof` |
| 26 | [Aerodynamic Drag](forces/aerodynamic_drag.md) | `forces/aerodynamic_drag.msim` | Planar 2D (Y-up) | Dynamic | 1 | $4.0\text{ s}$ / $0.005\text{ s}$ | Bluff-body vane swinging in crosswind with linear & quadratic drag; `force`, `drag`, `aerodynamics`, `planar` |
| 27 | [Coulomb & Viscous Friction](forces/coulomb_viscous_friction.md) | `forces/coulomb_viscous_friction.msim` | Planar 2D (Y-up) | Dynamic | 1 | $2.5\text{ s}$ / $0.005\text{ s}$ | High-speed carriage decelerating to rest under smooth Coulomb & viscous rail friction; `force`, `friction`, `coulomb`, `planar` |
| 28 | [Linear Spring-Damper](forces/linear_spring_damper.md) | `forces/linear_spring_damper.msim` | Planar 2D (Y-up) | Dynamic | 1 | $4.0\text{ s}$ / $0.005\text{ s}$ | Vertical 1-DOF mass-spring-damper oscillator inside a test frame; `force`, `spring-damper`, `oscillator`, `planar` |
| 29 | [Penalty Contact](forces/penalty_contact.md) | `forces/penalty_contact.msim` | Spatial 3D (Y-up) | Dynamic | 6 | $2.0\text{ s}$ / $0.002\text{ s}$ | Spinning 3D sphere bouncing on a rigid anvil with penalty contact; `contact`, `collider`, `penalty`, `spatial` |

---

## 4. Motion Drivers (4 Examples)

Expression-driven kinematic and dynamic coordinate drivers, user parameters, inverse-dynamics driver effort inspection, and direct Euler-parameter driving in 3D.

| # | Example | File | Mode | Analysis | Verified DOF | Duration / $\Delta t$ | Key Features & Tags |
|---|---|---|---|---|---|---|---|
| 30 | [Constant-Speed Crank](drivers/constant_speed_crank.md) | `drivers/constant_speed_crank.msim` | Planar 2D (Y-up) | Kinematic | 0 | $3.5\text{ s}$ / $0.01\text{ s}$ | Parameterized angular rate $\phi = \omega t$; `driver`, `kinematic`, `parameter`, `planar` |
| 31 | [Harmonic Oscillator Driver](drivers/harmonic_oscillator_driver.md) | `drivers/harmonic_oscillator_driver.msim` | Planar 2D (Y-up) | Kinematic | 0 | $4.0\text{ s}$ / $0.01\text{ s}$ | Parameterized sinusoidal carriage stroke $x = A\sin(2\pi f t)$; `driver`, `kinematic`, `harmonic`, `parameter` |
| 32 | [Smooth Step Positioning](drivers/smooth_step_positioning.md) | `drivers/smooth_step_positioning.msim` | Planar 2D (Y-up) | Dynamic | 0 | $3.5\text{ s}$ / $0.01\text{ s}$ | Smooth 0°→90° robot arm lift under gravity showing actuator effort; `driver`, `dynamic`, `robotics`, `effort` |
| 33 | [Spatial Gimbal Driver](drivers/spatial_gimbal_driver.md) | `drivers/spatial_gimbal_driver.msim` | Spatial 3D (Y-up) | Dynamic | 0 | $4.0\text{ s}$ / $0.01\text{ s}$ | Direct Euler-parameter ($e_1$) driving of a 3D gimbal rotor; `driver`, `spatial`, `quaternion`, `gimbal` |

---

## 5. Control Systems (5 Examples)

Closed-loop feedback control built in the `msim-gui` **Diagram** editor using signal blocks, continuous and discrete-time operators, actuator sinks, and sandboxed Lua scripts.

| # | Example | File | Mode | Analysis | Verified DOF | Duration / $\Delta t$ | Key Features & Tags |
|---|---|---|---|---|---|---|---|
| 34 | [PID Pendulum Control](controls/pid_pendulum_control.md) | `controls/pid_pendulum_control.msim` | Planar 2D (Y-up) | Dynamic | 1 | $4.0\text{ s}$ / $0.005\text{ s}$ | 6-block PID loop regulating a pendulum to a 60° step; `control`, `pid`, `actuator`, `scope` |
| 35 | [PID Position Servo](controls/pid_position_servo.md) | `controls/pid_position_servo.msim` | Planar 2D (Y-up) | Dynamic | 1 | $4.0\text{ s}$ / $0.005\text{ s}$ | 8-block rail servo with low-pass filter, PID & force saturation; `control`, `pid`, `low-pass`, `saturation` |
| 36 | [Active Suspension Control](controls/active_suspension_control.md) | `controls/active_suspension_control.msim` | Spatial 3D (Z-up) | Dynamic | 2 | $3.5\text{ s}$ / $0.01\text{ s}$ | 5-block skyhook active damping via quarter-car spring actuator; `control`, `skyhook`, `automotive`, `spatial`, `z-up` |
| 37 | [Discrete Digital Controller](controls/discrete_digital_controller.md) | `controls/discrete_digital_controller.msim` | Planar 2D (Y-up) | Dynamic | 1 | $4.0\text{ s}$ / $0.005\text{ s}$ | 9-block sampled-data flywheel loop (ZOH, unit delay, PID, slew limiter); `control`, `digital`, `zoh`, `unit-delay`, `rate-limiter` |
| 38 | [Lua Script Controller](controls/lua_script_controller.md) | `controls/lua_script_controller.msim` | Planar 2D (Y-up) | Dynamic | 1 | $4.0\text{ s}$ / $0.005\text{ s}$ | 6-block sandboxed inline Lua gravity-compensated PID controller; `control`, `lua`, `script`, `nonlinear` |

---

## 6. Diagrams & Analysis (5 Examples)

Workflow showcases highlighting `msim-gui` parameter bindings, vector signal blocks, collapsible diagram groups, saved phase portraits, FFT spectra, motion trails, pose snapshots, and Lua analytics.

| # | Example | File | Mode | Analysis | Verified DOF | Duration / $\Delta t$ | Key Features & Tags |
|---|---|---|---|---|---|---|---|
| 39 | [Signal Blocks & Diagram Groups](diagrams/signal_blocks_and_groups.md) | `diagrams/signal_blocks_and_groups.msim` | Planar 2D (Y-up) | Dynamic | 1 | $4.0\text{ s}$ / $0.005\text{ s}$ | 11 blocks, field bindings, vector combine/pick & diagram groups; `diagram`, `groups`, `bindings`, `vectors`, `blocks` |
| 40 | [Phase Portrait & Saved Plots](diagrams/phase_portrait_and_plots.md) | `diagrams/phase_portrait_and_plots.msim` | Planar 2D (Y-up) | Dynamic | 1 | $4.5\text{ s}$ / $0.005\text{ s}$ | Preconfigured time-series, derived KE curve & X-Y phase portrait; `plots`, `phase-portrait`, `derived-curve`, `analysis` |
| 41 | [FFT Spectrum Analysis](diagrams/fft_spectrum_analysis.md) | `diagrams/fft_spectrum_analysis.msim` | Planar 2D (Y-up) | Dynamic | 2 | $5.0\text{ s}$ / $0.005\text{ s}$ | 2-DOF coupled oscillator with Hann-windowed normal-mode FFT; `spectrum`, `fft`, `normal-modes`, `plots` |
| 42 | [Sensors, Trails & Pose States](diagrams/sensors_trails_and_states.md) | `diagrams/sensors_trails_and_states.msim` | Planar 2D (Y-up) | Kinematic | 0 | $4.0\text{ s}$ / $0.01\text{ s}$ | Four-bar with attachment points, 2 POI trails & 3 saved pose states; `sensors`, `trails`, `states`, `attachment-points` |
| 43 | [Signal Filtering & Lua Analytics](diagrams/signal_filtering_and_scripting.md) | `diagrams/signal_filtering_and_scripting.msim` | Planar 2D (Y-up) | Dynamic | 1 | $4.0\text{ s}$ / $0.005\text{ s}$ | 12-block pipeline with filters, switches, delays & Lua RMS analytics; `signals`, `filtering`, `lua`, `plots`, `scope` |

---

## Learning Pathways

- **New to multibody dynamics?** Start with [Dynamic Pendulum](models/dynpend.md) → [Crank-Slider](models/crankslider.md) → [Revolute Joint](joints/revolute_joint.md) → [Linear Spring-Damper](forces/linear_spring_damper.md).
- **Studying 3D spatial kinematics & Euler parameters?** Work through [Spatial Pendulum](models/spatial_pendulum.md) → [Cardan Shaft](models/cardan_shaft.md) → [Spatial Slider-Crank](models/spatial_slidercrank.md) → [Spatial Gimbal Driver](drivers/spatial_gimbal_driver.md) alongside [Lecture 3: Spatial Constraints](../../technical/msim-core/03-spatial-constraints.md).
- **Building closed-loop controllers & analytics?** Follow [Signal Blocks & Diagram Groups](diagrams/signal_blocks_and_groups.md) → [PID Pendulum Control](controls/pid_pendulum_control.md) → [Discrete Digital Controller](controls/discrete_digital_controller.md) → [Lua Script Controller](controls/lua_script_controller.md).
