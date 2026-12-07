# Phase Portrait & Saved Plots

| Property | Value |
|---|---|
| **Example File** | `assets/examples/diagrams/phase_portrait_and_plots.msim` |
| **Category** | Diagrams & Analysis |
| **Mode / Analysis** | Planar (`2D`) / Dynamic (Y-up, MKS units, angle display in degrees) |
| **Verified Topology** | 2 bodies (`6` coordinates), 1 revolute joint, `5` constraint equations, **1 DOF** |
| **Duration & Step Size** | $t_{\text{end}} = 4.5\,\text{s}$, $\Delta t = 0.005\,\text{s}$ (`900` steps, `901` recorded samples) |
| **Gravity & Stabilization** | Gravity Force entity $[0, -9.81, 0]\,\text{m/s}^2$; Baumgarte stabilization ON ($\alpha = 10$, $\beta = 10$) |
| **Key Features** | 2 preconfigured Saved Plots (`editor.plots`), derived `{signal}` expression curve (`Rotational KE (J)`), X–Y state-space phase portrait ($\dot{\phi}$ vs. $\phi$) |

---

## 1. Physical Overview & Feature Focus

This example demonstrates how `msim-gui` turns a dynamic simulation into a reproducible **post-processing notebook** using **Saved Plots**, **derived `{signal}` curve expressions**, and **X–Y phase portraits**—all persisted right inside the `.msim` document (`editor.plots`) with zero signal blocks required.

Mechanically, the model is a **large-angle damped compound pendulum** released from rest at $\phi_0 = 75^\circ$ ($1.3090\,\text{rad}$) with viscous pivot damping $c_t = 0.22\,\text{N}\cdot\text{m}\cdot\text{s/rad}$. Because the release angle is large ($75^\circ$), the restoring torque $m g L_c \sin\phi$ is noticeably nonlinear during the first swing and gradually transitions into small-angle harmonic decay as the damper removes energy over $4.5\,\text{s}$.

In `msim-gui`, this model highlights the plotting workflows documented in [Simulation, Playback, Plots, FFT Spectrum & Matrices](../../simulation-and-analysis.md) (and contrasts nicely with the signal-block workflow in [Node Diagram, Signal Blocks, Vectors & Closed-Loop Control](../../diagram-and-blocks.md)):

1. **Multi-Tab Saved Plots:** Opening the model automatically restores two plot tabs (**Plot 1** and **Plot 2**) with custom titles, curve labels, colors, grid settings, and auto-fit axes.
2. **Post-Hoc Derived `{signal}` Expressions:** Curve 3 on **Plot 1** evaluates `0.5 * 0.18 * {pendulum.velocity.phi}^2` live on every recorded sample without adding any signal block or modifying the simulation equations.
3. **State-Space Phase Portrait:** **Plot 2** replaces the default `time` X-axis with `pendulum.position.phi` and plots `pendulum.velocity.phi` on the Y-axis, immediately revealing the inward-spiraling damped focus trajectory in $(\phi, \dot{\phi})$ space.

---

## 2. Mechanical Plant Anatomy

The document contains **5 entities** in total: 2 bodies, 1 revolute joint, and 2 force elements (`pivot_damper` and `gravity`).

### Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Initial Orientation | Initial Velocity | Gravity | Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | `1.0` | `[1.0, 1.0, 1.0]` | `[0, 0, 0]` | $\phi = 0^\circ$ (`use_angle=false`), $q = [1, 0, 0, 0]$ | $\mathbf{v} = \mathbf{0}$, $\boldsymbol{\omega} = \mathbf{0}$ | Yes | `meshes/clevis_pedestal.glb` |
| `pendulum` | No | `1.5` | `[1.0, 1.0, 0.18]` | `[0.4830, -0.1294, 0]` | $\phi = 75^\circ = 1.3090\,\text{rad}$ (`use_angle=true`), $q = [0.7934, 0, 0, 0.6088]$ | $\mathbf{v} = \mathbf{0}$, $\boldsymbol{\omega} = \mathbf{0}$ | Yes | `meshes/pendulum_arm_1m.glb` |

> [!NOTE]
> With the pivot at local $\mathbf{p}_j' = [0, 0.5, 0]^T\,\text{m}$ ($L_c = 0.5\,\text{m}$), rotating the arm by $\phi_0 = 75^\circ$ places the center of mass at $x_0 = 0.5\sin 75^\circ = 0.4830\,\text{m}$ and $y_0 = -0.5\cos 75^\circ = -0.1294\,\text{m}$.

### Joints

| Name | Type | Body $i$ | Body $j$ | Local $\mathbf{p}_i$ (m) | Local $\mathbf{p}_j$ (m) | Equations Removed |
|---|---|---|---|---|---|---|
| `pivot` | `revolute` | `ground` | `pendulum` | `[0, 0, 0]` | `[0, 0.5, 0]` | 2 (planar pin $x, y$) |

### Force Elements

| Name | Type | Bodies | Key Parameters |
|---|---|---|---|
| `pivot_damper` | `torsional_spring_damper` | `ground` $\to$ `pendulum` | `axis_i = [0, 0, 1]`, `free_angle = 0 rad`, `stiffness = 0 N·m/rad`, `damping = 0.22 N·m·s/rad` |
| `gravity` | `gravity` | Global (all bodies with `gravity=true`) | `acceleration = [0, -9.81, 0] m/s²` |

### DOF Accounting (`sim.validate`)

- **Generalized coordinates:** 2 planar bodies $\times$ 3 coordinates $(x, y, \phi) = 6$.
- **Constraint equations:** 3 ground constraints + 2 from `pivot` + 0 drivers $= 5$.
- **Degrees of freedom:** $6 - 5 = \mathbf{1\text{ DOF}}$.
- **Initial residuals:** `initial_constraint_error = 0`, `initial_velocity_error = 0` (`valid = true`, 0 errors, 0 warnings).

---

## 3. Diagram, Signal Pipeline & Analysis Configuration

This model intentionally uses **0 signal blocks**, **0 user parameters**, and **0 diagram groups**—all visualization and derived calculations live directly in the **Plots** configuration stored under `editor.plots`.

### Saved Plot Definitions (`editor.plots`)

#### Plot 1 — `"Pendulum Motion & Kinetic Energy"`

- **X-Axis:** `time`
- **Display Options:** `grid = true`, `equal = false`, `log_x = false`, `log_y = false`, `hold = false`, `fit = true`

| Curve # | Label | Kind | Signal / Formula | Color |
|---|---|---|---|---|
| 1 | `Angle (rad)` | Recorded signal | `pendulum.position.phi` | `#4da3ff` |
| 2 | `Angular Velocity (rad/s)` | Recorded signal | `pendulum.velocity.phi` | `#ff9e4a` |
| 3 | `Rotational KE (J)` | **Derived expression** | `0.5 * 0.18 * {pendulum.velocity.phi}^2` | `#5ad67d` |

#### Plot 2 — `"Phase Portrait (Omega vs Phi)"`

- **X-Axis:** `pendulum.position.phi` (state-space horizontal coordinate $\phi$)
- **Display Options:** `grid = true`, `equal = false`, `log_x = false`, `log_y = false`, `hold = false`, `fit = true`

| Curve # | Label | Kind | Signal / Formula | Color |
|---|---|---|---|---|
| 1 | `Phase Trajectory` | Recorded signal | `pendulum.velocity.phi` | `#d978ff` |

### Data-Flow Overview

```mermaid
flowchart LR
    SIM["Dynamic Solver (RK4 + Baumgarte, dt=0.005 s, 900 steps)"]
    REC["Recorded Signal Store (69 channels, 901 samples)"]
    P1["Plot 1: Pendulum Motion & Kinetic Energy (X = time)"]
    P2["Plot 2: Phase Portrait (X = pendulum.position.phi)"]
    EXPR["Derived Evaluator: 0.5 * 0.18 * {pendulum.velocity.phi}^2"]

    SIM --> REC
    REC -- "pendulum.position.phi" --> P1
    REC -- "pendulum.velocity.phi" --> P1
    REC -- "pendulum.velocity.phi" --> EXPR
    EXPR -- "Rotational KE (J)" --> P1
    REC -- "X: position.phi, Y: velocity.phi" --> P2
```

---

## 4. Governing Equations & Analytical Verification

### Nonlinear State-Space Form & Phase-Plane Geometry

With mass $m = 1.5\,\text{kg}$, centroidal inertia $I_{zz} = 0.18\,\text{kg}\cdot\text{m}^2$, and pivot-to-COM distance $L_c = 0.5\,\text{m}$, the moment of inertia about the pivot is:

$$
I_O = I_{zz} + m L_c^2 = 0.18 + 1.5(0.5)^2 = 0.555\,\text{kg}\cdot\text{m}^2
$$

Writing the state vector as $[\phi, \omega]^T = [\phi, \dot{\phi}]^T$, the damped pendulum obeys the autonomous first-order phase-plane system:

$$
\frac{d\phi}{dt} = \omega, \qquad \frac{d\omega}{dt} = -\frac{c_t}{I_O}\omega - \frac{m g L_c}{I_O}\sin\phi
$$

where $c_t / I_O = 0.22 / 0.555 \approx 0.3964\,\text{s}^{-1}$ and $m g L_c / I_O = 7.3575 / 0.555 \approx 13.2568\,\text{s}^{-2}$.

This phase-space representation immediately predicts the exact geometric landmarks visible in **Plot 2**:

1. **Start point:** $(\phi_0, \omega_0) = (1.3090\,\text{rad}, 0\,\text{rad/s})$ on the positive $\phi$-axis.
2. **Vertical crossings of the $\phi$-axis:** Whenever $\omega = 0$ (swing turning points), the trajectory slope satisfies:

$$
\frac{d\omega}{d\phi} = \frac{d\omega/dt}{d\phi/dt} = -\frac{c_t}{I_O} - \frac{m g L_c}{I_O}\frac{\sin\phi}{\omega} \;\longrightarrow\; \pm\infty
$$

   so every turning point crosses the horizontal axis strictly vertically.
3. **Slanted crossings of the $\omega$-axis:** At bottom dead center ($\phi = 0$, $\sin\phi = 0$), the trajectory slope is strictly negative and constant regardless of speed:

$$
\left.\frac{d\omega}{d\phi}\right|_{\phi=0} = -\frac{c_t}{I_O} = -\frac{0.22}{0.555} \approx -0.3964\,\text{s}^{-1}
$$

   Notice that peak angular speed $|\omega|$ therefore occurs *slightly before* bottom dead center (where $\ddot{\phi} = 0 \implies c_t \omega = -m g L_c \sin\phi$).
4. **Strict inward spiral (Lyapunov energy decay):** Defining mechanical energy above bottom dead center as $E(\phi, \omega) = \frac{1}{2} I_O \omega^2 + m g L_c (1 - \cos\phi)$, its time derivative along any trajectory is:

$$
\frac{dE}{dt} = \omega\left(I_O \dot{\omega} + m g L_c \sin\phi\right) = -c_t \omega^2 \le 0
$$

   Since $dE/dt < 0$ everywhere except on the $\omega = 0$ axis (and $\dot{\omega} \ne 0$ when $\phi \ne 0$), LaSalle's invariance principle guarantees the phase curve spirals strictly inward toward the stable equilibrium focus $(\phi, \omega) = (0, 0)$.

### Small-Angle Modal Estimates

Near the origin, linearizing $\sin\phi \approx \phi$ yields:

$$
\omega_n = \sqrt{\frac{7.3575}{0.555}} \approx 3.6410\,\text{rad/s} \quad (T_n \approx 1.7257\,\text{s}), \qquad \zeta = \frac{0.22}{2\sqrt{0.555 \times 7.3575}} \approx 0.0544
$$

$$
\sigma = \frac{c_t}{2 I_O} \approx 0.1982\,\text{s}^{-1} \quad (\text{amplitude decay time constant } \tau = 1/\sigma \approx 5.05\,\text{s})
$$

### Centroidal Rotational KE vs. Total Kinetic Energy

**Plot 1**'s derived curve `Rotational KE (J)` computes the *centroidal* rotational kinetic energy:

$$
T_{\text{rot}} = \frac{1}{2} I_{zz} \omega^2 = \frac{1}{2}(0.18)\omega^2
$$

whereas the full kinetic energy of the swinging arm also includes the center-of-mass translational term $T_{\text{trans}} = \frac{1}{2} m (L_c \omega)^2 = \frac{1}{2}(0.375)\omega^2$:

$$
T_{\text{total}} = T_{\text{rot}} + T_{\text{trans}} = \frac{1}{2}(0.18 + 0.375)\omega^2 = \frac{1}{2}(0.555)\omega^2
$$

Thus $T_{\text{rot}}$ is always exactly $\frac{0.18}{0.555} \approx 32.43\%$ of $T_{\text{total}}$:
- At the first maximum downward swing ($\omega_{\min} = -4.0632\,\text{rad/s}$): $T_{\text{rot}} = 0.5(0.18)(-4.0632)^2 = 1.4859\,\text{J}$ and $T_{\text{total}} = 0.5(0.555)(-4.0632)^2 = 4.5814\,\text{J}$.
- At $t = 4.5\,\text{s}$ ($\omega = -0.2610\,\text{rad/s}$): $T_{\text{total}} = 0.5(0.555)(-0.2610)^2 = 0.0189\,\text{J}$—matching `analysis.energy` (`KE = 0.0189 J`) exactly!
- Initial potential energy above bottom dead center is $\Delta V_0 = 7.3575(1 - \cos 75^\circ) = 5.4532\,\text{J}$, and relative to $y = 0$ is $V(0) = m g y_0 = 1.5(9.81)(-0.12941) = -1.9043\,\text{J}$—matching `analysis.energy` (`PE = -1.9043 J`) exactly!

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the example:** Load **File > Examples > Diagrams & Analysis > Phase Portrait & Saved Plots** (`assets/examples/diagrams/phase_portrait_and_plots.msim`).
2. **Inspect the preconfigured plots before running:**
   - Look at the bottom dock: both **Plot 1** (`Pendulum Motion & Kinetic Energy`) and **Plot 2** (`Phase Portrait (Omega vs Phi)`) are already open and configured from `editor.plots`.
   - Expand the curve list in **Plot 1** to see the two direct channels (`pendulum.position.phi`, `pendulum.velocity.phi`) and the derived expression `0.5 * 0.18 * {pendulum.velocity.phi}^2`.
   - Switch to **Plot 2** and verify that its **X axis** selector is set to `pendulum.position.phi` while its Y curve is `pendulum.velocity.phi`.
3. **Run the simulation (`F5`):**
   - Watch **Plot 1** trace the damped angle, velocity, and double-frequency rotational kinetic energy pulses in real time (kinetic energy peaks twice per full oscillation cycle—once on each pass through the bottom).
   - Switch to **Plot 2** while running (or scrub the **Timeline** afterward) to watch the purple trajectory trace a clockwise inward spiral starting at $(1.309, 0)$ and winding down toward $(0, 0)$.
4. **Inspect exact sample values & export:**
   - Click directly on any peak in **Plot 1** to snap the cursor and verify the peak speed $\omega_{\min} = -4.0632\,\text{rad/s}$ and corresponding `Rotational KE (J)` $\approx 1.486\,\text{J}$.
   - Click **CSV** or **PNG** on either plot toolbar to export the tabulated data or a publication-ready figure.

---

## 6. Verified Simulation Results

Verified via headless execution (`msim-editor --headless`):

- **Execution:** `state = finished`, `900 / 900` steps (`final_time = 4.5 s`), `901` samples, `0` invalid samples, `69` recorded signals, `0` errors/warnings.
- **Constraint accuracy (final step):** Max position residual $= 7.9015 \times 10^{-13}$, max velocity residual $= 5.5955 \times 10^{-12}$.
- **Energy summary (`analysis.energy`):**
  - Kinetic energy: $0 \to 0.0189\,\text{J}$
  - Potential energy (relative to $y = 0$): $-1.9043 \to -6.4334\,\text{J}$
  - Total mechanical energy: $-1.9043 \to -6.4145\,\text{J}$
  - Mechanical energy dissipated by `pivot_damper` over $4.5\,\text{s}$: $4.5102\,\text{J}$ (`balance_drift = 4.510248 J`, matching $E(0) - E(4.5) = -1.9043 - (-6.4145) = 4.5102\,\text{J}$).

### Key Recorded Signals

| Signal | Unit | Start ($t=0$) | End ($t=4.5\,\text{s}$) | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `pendulum.position.x` | m | `0.4830` | `-0.2426` | `-0.4381` | `0.4830` | `0.0083` | `0.2765` |
| `pendulum.position.y` | m | `-0.1294` | `-0.4372` | `-0.5000` | `-0.1294` | `-0.4074` | `0.4166` |
| `pendulum.position.phi` | rad | `1.3090` | `-0.5066` | `-1.0678` | `1.3090` | `0.0227` | `0.6284` |
| `pendulum.velocity.x` | m/s | `0.0000` | `-0.1141` | `-2.0247` | `1.6964` | `-0.1611` | `0.9537` |
| `pendulum.velocity.y` | m/s | `0.0000` | `0.0633` | `-1.1793` | `0.9149` | `-0.0683` | `0.4777` |
| `pendulum.velocity.phi` | rad/s | `0.0000` | `-0.2610` | `-4.0632` | `3.4023` | `-0.4032` | `2.1333` |

---

## 7. Experiments to Try

1. **Plot Total Kinetic Energy & Compare to `system.energy.kinetic`:** Add a fourth curve to **Plot 1** using the derived expression `0.5 * 0.555 * {pendulum.velocity.phi}^2` (or `0.5 * 1.5 * ({pendulum.velocity.x}^2 + {pendulum.velocity.y}^2) + 0.5 * 0.18 * {pendulum.velocity.phi}^2`), and overlay `system.energy.kinetic`. Confirm they lie identically on top of each other and reach $4.581\,\text{J}$ on the first bottom pass!
2. **Closed Conservative Orbit vs. Damped Spiral:** Enable **Hold** on **Plot 2**, then select `pivot_damper` and set `damping = 0` (or uncheck `enabled`). Re-run (`F5`) and watch the phase trajectory transform from a decaying spiral into a perfectly closed, symmetric nonlinear eye-shaped orbit (a constant-energy level curve of $\frac{1}{2} I_O \omega^2 + m g L_c(1 - \cos\phi) = 5.453\,\text{J}$).
3. **Overdamped Phase Trajectory:** Keep **Hold** active on **Plot 2** and set `pivot_damper` `damping = 4.5` ($\zeta > 1$). Re-run to overlay the overdamped trajectory—instead of spiraling around the origin, it approaches $(0, 0)$ monotonically along the slow eigenvector without ever crossing $\phi = 0$!

---

**Related Documentation:**
- [Simulation, Playback, Plots, FFT Spectrum & Matrices](../../simulation-and-analysis.md)
- [Node Diagram, Signal Blocks, Vectors & Closed-Loop Control](../../diagram-and-blocks.md)
- Previous example: [Signal Blocks & Diagram Groups](signal_blocks_and_groups.md)
- Next example: [FFT Spectrum Analysis](fft_spectrum_analysis.md)
