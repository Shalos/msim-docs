# Harmonic Oscillator Driver

| Property | Value |
|---|---|
| **Example File** | `msim-gui/assets/examples/drivers/harmonic_oscillator_driver.msim` |
| **Category** | Motion Drivers (`drivers`) |
| **Mode & Up-Axis** | Planar (2D XY, Z out-of-plane), Y-up |
| **Analysis Type** | Kinematic |
| **Verified Topology** | 2 bodies (`ground`, `carriage`), 1 prismatic joint, 1 driver, 6 coordinates, 6 constraints, **0 DOF** |
| **Duration & Step Size** | $t_{\text{end}} = 4.0\text{ s}$, $\Delta t = 0.01\text{ s}$ (400 steps, 401 samples) |
| **Gravity** | Disabled (`settings.gravity = [0, 0, 0]`, `carriage.gravity = false`) |
| **Units & Display** | MKS (`m`, `s`, `N`; angles displayed in `degrees`) |
| **Key Features** | Multi-parameter sinusoidal driver (`A*sin(2*pi*freq*t)`), prismatic guide rail, inverse-dynamic inertial force |

---

## 1. Physical Overview & Engineering Objectives

The **Harmonic Oscillator Driver** prescribes a reciprocating sinusoidal stroke $x(t) = A\sin(2\pi f t)$ on a linear carriage sliding along a fixed horizontal guide rail. Unlike the [Constant-Speed Crank](constant_speed_crank.md) (which has zero angular acceleration), harmonic motion continuously accelerates and decelerates the carriage—making the driver's axial inertial force nonzero and sinusoidal even in a gravity-free kinematic run.

This example teaches:

1. **Translational Motion Drivers:** Driving a Cartesian coordinate (`x`) on a body constrained by a planar prismatic joint (`rail_guide`).
2. **Multi-Parameter Expressions:** Combining two user parameters (`A` for stroke amplitude and `freq` for oscillation frequency in Hz) together with the built-in constant `pi` inside `A*sin(2*pi*freq*t)`.
3. **Inverse-Dynamic Force Sizing:** Reading `harmonic_drive.driver_effort.value` directly from a kinematic run to size linear actuators ($F_{\text{peak}} = m A (2\pi f)^2$) before introducing compliance or closed-loop control.

For joint definitions and driver syntax, see [Modeling Basics](../../modeling-basics.md) and [Planar Constraints](../../../technical/msim-core/02-planar-constraints.md). For kinematic velocity/acceleration and reaction recovery, see [Kinematic Analysis](../../../technical/msim-core/04-kinematic-analysis.md).

---

## 2. Mechanical Plant Anatomy

### Rigid Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Initial Angle $\phi$ | Initial Velocity ($\mathbf{v}$, $\boldsymbol{\omega}$) | Gravity Enabled | Visual Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | $1.0$ | $[1.0,\; 1.0,\; 1.0]$ | $[0,\; 0,\; 0]$ | $0\text{ rad}$ ($0^\circ$) | $\mathbf{0},\; \mathbf{0}$ | Yes | `meshes/linear_rail_2m.glb` |
| `carriage` | No | $1.5$ | $[1.0,\; 1.0,\; 0.04]$ | $[0,\; 0,\; 0]$ | $0\text{ rad}$ ($0^\circ$) | $\mathbf{0},\; \mathbf{0}$ | No | `meshes/linear_carriage.glb` |

> **Note on Initial Velocity:** Although `carriage` lists zero initial velocity in the scene file, in a `kinematic` analysis the velocity solver immediately computes the consistent initial velocity $\dot{x}(0) = A(2\pi f)\cos(0) = 1.885\text{ m/s}$ from $\mathbf{\Phi}_{\mathbf{q}}\dot{\mathbf{q}} = -\mathbf{\Phi}_t$.

### Kinematic Joints

| Name | Type | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{q}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | $\mathbf{q}_j$ (local $j$) | Constraints Removed |
|---|---|---|---|---|---|---|---|---|
| `rail_guide` | `prismatic` | `ground` | `carriage` | $[-1,\; 0,\; 0]$ | $[0,\; 0,\; 0]$ | $[0,\; 0,\; 0]$ | $[1,\; 0,\; 0]$ | $2$ ($y$ translation & $\phi$ rotation) |

Both local guide vectors $\mathbf{q}_i - \mathbf{p}_i = [+1, 0, 0]^T$ and $\mathbf{q}_j - \mathbf{p}_j = [+1, 0, 0]^T$ align along the horizontal $+X$ rail axis.

### Degree-of-Freedom Accounting (`sim.validate`)

| Quantity | Count | Details |
|---|---|---|
| Generalized coordinates $n_c$ | $6$ | $2\text{ bodies} \times 3\text{ planar coordinates } (x, y, \phi)$ |
| Ground constraints | $3$ | Fixes `ground` at origin |
| Joint constraints | $2$ | `rail_guide` prismatic joint locks $y_2 = 0$ and $\phi_2 = 0$ |
| Driver constraints | $1$ | `harmonic_drive` prescribes $x_2(t)$ |
| **Total constraints $m$** | **$6$** | $3 + 2 + 1 = 6$ |
| **Net DOF ($n_c - m$)** | **$0$** | Fully constrained kinematic mechanism; initial errors $= 0$ |

---

## 3. Motion Profile & Parameterization

### User Parameters

| Parameter | Default Value | Physical Meaning | Referenced By |
|---|---|---|---|
| `A` | `0.6` | Stroke amplitude ($\text{m}$, peak-to-peak travel $1.2\text{ m}$ on the $2\text{ m}$ rail) | `harmonic_drive` expression |
| `freq` | `0.5` | Oscillation frequency ($\text{Hz}$, period $T = 1/f = 2.0\text{ s}$) | `harmonic_drive` expression |

### Motion Driver Specification

| Driver Name | Target Body | Driven Coordinate | Symbolic Expression | 1st Derivative $\dot{x}_d(t)$ | 2nd Derivative $\ddot{x}_d(t)$ |
|---|---|---|---|---|---|
| `harmonic_drive` | `carriage` | `x` | `A*sin(2*pi*freq*t)` | $2\pi f A \cos(2\pi f t)$ | $-(2\pi f)^2 A \sin(2\pi f t)$ |

With $A = 0.6\text{ m}$ and $f = 0.5\text{ Hz}$ ($\omega = 2\pi f = \pi\text{ rad/s}$):

- **Peak displacement:** $|x|_{\max} = 0.6000\text{ m}$
- **Peak velocity:** $|\dot{x}|_{\max} = A\omega = 0.6\pi \approx 1.8850\text{ m/s}$
- **Peak acceleration:** $|\ddot{x}|_{\max} = A\omega^2 = 0.6\pi^2 \approx 5.9218\text{ m/s}^2$
- **Completed cycles in $4.0\text{ s}$:** $f \cdot t_{\text{end}} = 0.5 \times 4.0 = 2$ full cycles.

### Kinematic vs. Dynamic Driver Effort

In kinematic analysis, `msim-core` solves the motion equations first and then recovers the constraint Lagrange multipliers $\boldsymbol{\lambda}$ from $\mathbf{\Phi}_{\mathbf{q}}^T\boldsymbol{\lambda} = \mathbf{Q}_e - \mathbf{M}\ddot{\mathbf{q}}$ (matching $\mathbf{M}\ddot{\mathbf{q}} + \mathbf{\Phi}_{\mathbf{q}}^T\boldsymbol{\lambda} = \mathbf{Q}_e$). For `harmonic_drive`, `harmonic_drive.driver_effort.value` reports the negated Lagrange multiplier $F_{\text{drv}} = -\lambda_{\text{drv}}$, which is the exact horizontal force required to accelerate the $1.5\text{ kg}$ carriage back and forth along the rail:

$$
F_{\text{drv}}(t) = -\lambda_{\text{drv}}(t) = m\,\ddot{x}_d(t) = -m A (2\pi f)^2 \sin(2\pi f t)
$$

Notice that $F_{\text{drv}}(t)$ is $180^\circ$ out of phase with $x(t)$: the driver pulls leftward ($-8.8826\text{ N}$) at the right turning point ($x = +0.6\text{ m}$) and pushes rightward ($+8.8826\text{ N}$) at the left turning point ($x = -0.6\text{ m}$).

---

## 4. Governing Equations

For the carriage coordinates $\mathbf{q}_2 = [x_2,\; y_2,\; \phi_2]^T$ with `ground` fixed, the three active kinematic constraints are:

$$
\mathbf{\Phi}(\mathbf{q}_2, t) = \begin{bmatrix} y_2 \\ \phi_2 \\ x_2 - A\sin(2\pi f t) \end{bmatrix} = \mathbf{0}
$$

The velocity and acceleration solutions follow directly by differentiating $\mathbf{\Phi}(\mathbf{q}_2, t) = \mathbf{0}$ twice with respect to time:

$$
\dot{x}_2(t) = A\omega\cos(\omega t), \qquad \ddot{x}_2(t) = -A\omega^2\sin(\omega t), \qquad \omega = 2\pi f
$$

With zero gravity and zero friction, Newton's second law along the $X$-axis determines the required actuator force and instantaneous kinetic energy:

$$
F_{\text{drv}}(t) = m\ddot{x}_2(t) = -m A\omega^2\sin(\omega t), \qquad F_{\text{peak}} = 1.5 \times 0.6 \times \pi^2 \approx 8.8826\text{ N}
$$

$$
T(t) = \frac{1}{2}m\dot{x}_2(t)^2 = \frac{1}{2}m A^2\omega^2\cos^2(\omega t), \qquad T_{\max} = \frac{1}{2}(1.5)(0.6\pi)^2 \approx 2.6648\text{ J}
$$

Because $t_{\text{end}} = 4.0\text{ s}$ equals an exact integer number of periods ($2T$), the net external work done by the driver over the full run returns to zero: $W_{\text{ext}}(4.0) = T(4.0) - T(0) = 2.6648 - 2.6648 = 0\text{ J}$.

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the Example:** Select **File > Examples > Drivers > Harmonic Oscillator Driver** (`drivers/harmonic_oscillator_driver.msim`).
2. **Inspect Parameters:** Open **Model > Parameters** and verify `A = 0.6` and `freq = 0.5`.
3. **Inspect the Prismatic Joint & Driver:**
   - Select `rail_guide` in the **Model** tree to confirm the prismatic axis points along $+X$.
   - Select `harmonic_drive` and verify **Target Body** = `carriage`, **Coordinate** = `x`, and **Expression** = `A*sin(2*pi*freq*t)`.
4. **Validate & Run:** Click **Validate** (**0 DOF**, 0 errors) and press **Play** (`Space`). Watch the carriage complete two smooth reciprocating strokes across $[-0.6, +0.6]\text{ m}$.
5. **Analyze Plots & Phase Relationships:** Open the **Plot** panel and overlay:
   - `carriage.position.x` and `harmonic_drive.driver_target.value` (exact overlap, amplitude $0.6\text{ m}$),
   - `carriage.velocity.x` (cosine waveform, $90^\circ$ ahead of position, peak $1.885\text{ m/s}$),
   - `harmonic_drive.driver_effort.value` (inverted sine waveform, $180^\circ$ out of phase with position, peak $\pm 8.8826\text{ N}$).
   - Optionally open the **FFT** tab on `carriage.position.x` to verify a single clean spectral line at $f = 0.5\text{ Hz}$.

---

## 6. Verified Simulation Results

Verified via headless execution (`msim-editor --headless`) with `dt = 0.01 s`, `end_time = 4.0 s`, Baumgarte `alpha = 10`, `beta = 10`, `kinematic_tolerance = 1e-4`:

- **Run Status:** `finished`, `400 / 400` steps (`401` samples, `0` invalid samples, `69` signals recorded).
- **Final-Step Max Constraint Residual:** position $= 4.8148 \times 10^{-35}$, velocity $= 0$.
- **Energy Summary:**
  - Kinetic Energy: $2.6648 \to 2.6648\text{ J}$ (exact match to analytical $T_{\max} = 2.6648\text{ J}$ at $t = 0$ and $t = 2T$)
  - Potential / Elastic / Dissipated Energy: $0\text{ J}$
  - External Work: $0 \to -8.8991 \times 10^{-16}\text{ J}$
  - Energy Balance Drift: $0.000877\text{ J}$

| Signal | Unit | Start | End ($t = 4.0\text{ s}$) | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `carriage.position.x` | `length` (m) | $0$ | $-2.9392 \times 10^{-16}$ | $-0.6$ | $0.6$ | $1.0644 \times 10^{-17}$ | $0.4237$ |
| `carriage.position.y` | `length` (m) | $0$ | $2.3405 \times 10^{-19}$ | $-0.0005$ | $0.0005$ | $-1.5504 \times 10^{-20}$ | $0.0003$ |
| `carriage.position.phi` | `angle` (rad) | $0$ | $0$ | $0$ | $0$ | $0$ | $0$ |
| `carriage.velocity.x` | `velocity` (m/s) | $1.885$ | $1.885$ | $-1.885$ | $1.885$ | $0.0047$ | $1.3345$ |
| `carriage.velocity.y` | `velocity` (m/s) | $-0.0015$ | $-0.0015$ | $-0.0015$ | $0.0015$ | $-3.7432 \times 10^{-6}$ | $0.0011$ |
| `carriage.velocity.phi` | `angular_velocity` (rad/s) | $0$ | $0$ | $0$ | $0$ | $0$ | $0$ |
| `harmonic_drive.driver_target.value` | `length` (m) | $0$ | $-2.9392 \times 10^{-16}$ | $-0.6$ | $0.6$ | $1.0644 \times 10^{-17}$ | $0.4237$ |
| `harmonic_drive.driver_effort.value` | `force` (N) | $0$ | $4.3512 \times 10^{-15}$ | $-8.8826$ | $8.8826$ | $-3.9600 \times 10^{-16}$ | $6.2731$ |

> **RMS Check:** For a pure sinusoid, $\text{RMS} = \text{Peak}/\sqrt{2}$: $0.6/\sqrt{2} = 0.4243\text{ m}$, $1.885/\sqrt{2} = 1.3329\text{ m/s}$, and $8.8826/\sqrt{2} = 6.2810\text{ N}$ (the slight $0.1\%$ difference reflects endpoint weighting over $401$ discrete samples).

---

## 7. Experiments to Try

1. **Quadratic Frequency Scaling of Inertial Force:** Double `freq` in **Model > Parameters** from `0.5` to `1.0` Hz and re-run. Observe that `carriage.velocity.x` doubles to $\pm 3.77\text{ m/s}$, while `harmonic_drive.driver_effort.value` quadruples to $\pm 35.53\text{ N}$ because inertial force scales with $f^2$.
2. **Add a Smooth Soft-Start Envelope:** Notice that $A\sin(2\pi f t)$ jumps instantaneously to $\dot{x}(0) = 1.885\text{ m/s}$ at $t = 0$. Replace the expression with `A*(1 - cos(2*pi*freq*t))/2` (or `A*sin(2*pi*freq*t)*(t^2/(t^2+0.2))`) so the carriage starts smoothly from rest ($\dot{x}(0) = 0$) and compare the initial velocity and force curves.
3. **Add a Linear Spring-Damper Against the Driver:** Switch `analysis` to `dynamic` and connect a `SpringDamper` ($k = 15\text{ N/m}$, $c = 2\text{ N}\cdot\text{s/m}$, $l_0 = 1.0\text{ m}$) between `ground` at $[-1, 0, 0]$ and `carriage` at $[0, 0, 0]$. Re-run and observe how `harmonic_drive.driver_effort.value` shifts in both amplitude and phase as the spring partially cancels inertial force near resonance ($\omega_n = \sqrt{k/m} \approx 3.16\text{ rad/s} \approx \pi\text{ rad/s}$!).
