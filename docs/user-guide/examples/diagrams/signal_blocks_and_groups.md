# Signal Blocks & Diagram Groups

| Property | Value |
|---|---|
| **Example File** | `assets/examples/diagrams/signal_blocks_and_groups.msim` |
| **Category** | Diagrams & Analysis |
| **Mode / Analysis** | Planar (`2D`) / Dynamic (Y-up, MKS units, angle display in degrees) |
| **Verified Topology** | 2 bodies (`6` coordinates), 1 revolute joint, `5` constraint equations, **1 DOF** |
| **Duration & Step Size** | $t_{\text{end}} = 4.0\,\text{s}$, $\Delta t = 0.005\,\text{s}$ (`800` steps, `801` recorded samples) |
| **Gravity & Stabilization** | Gravity Force entity $[0, -9.81, 0]\,\text{m/s}^2$; Baumgarte stabilization ON ($\alpha = 10$, $\beta = 10$) |
| **Key Features** | User parameters (`pend_mass`, `damp_coeff`, `speed_limit`), field bindings (`Body.mass`, `Force.damping`), 11 signal blocks (math, `expression`, `combine`, vector `gain`, 1-based element picking, live `scope`), 2 Diagram Groups |

---

## 1. Physical Overview & Feature Focus

This example pairs a classic **1-DOF damped compound pendulum** with a complete **visual signal-processing diagram** so you can study `msim-gui`'s diagram authoring and parametrization workflow on a clean, analytically transparent plant.

Mechanically, a $1.5\,\text{kg}$ rigid pendulum arm hangs from a fixed clevis pedestal through a single revolute pin located $0.5\,\text{m}$ above the arm's center of mass. Released from rest at $\phi_0 = 60^\circ$, the arm swings back and forth under gravity while a viscous torsional damper at the pivot steadily removes mechanical energy.

In `msim-gui`, this model demonstrates five core features from [Node Diagram, Signal Blocks, Vectors & Closed-Loop Control](../../diagram-and-blocks.md) and [Simulation, Playback, Plots, FFT Spectrum & Matrices](../../simulation-and-analysis.md):

1. **Document-Level User Parameters & Field Bindings:** Three named parameters (`pend_mass`, `damp_coeff`, `speed_limit`) drive physical properties (`Body.mass` and `Force.damping`), a symbolic `expression` block, and a `parameter` signal block from one central location.
2. **Scalar Math & Speed-Threshold Processing:** `abs`, `min`, and `max` blocks compare the instantaneous angular speed $|\dot{\phi}|$ against `speed_limit` to build clipped and floored speed monitors.
3. **Symbolic Expression Evaluation:** An `expression` block computes a formula referencing both input ports (`u1`, `u2`) and a live document parameter (`pend_mass`).
4. **Vector Signal Assembly & Element Picking:** A `combine` block packs $[\phi, \dot{\phi}]^T$ into a 2-element vector signal, passes it through a vector `gain` block (`vec_scale`), and extracts element `2` ($\dot{\phi}$) back into a scalar via 1-based element picking (`elements: {"u1": 2}`) on `picked_rate`.
5. **Diagram Groups:** All parameter nodes live inside the **`Parameters`** group and the eight processing blocks live inside the **`Signal Processing`** group—ready to be collapsed into single subsystem boxes with automatically synthesized boundary ports.

---

## 2. Mechanical Plant Anatomy

The document contains **16 entities** in total: 2 bodies, 1 revolute joint, 2 force elements (torsional damper + gravity), and 11 signal blocks.

### Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Initial Orientation | Initial Velocity | Gravity | Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | `1.0` | `[1.0, 1.0, 1.0]` | `[0, 0, 0]` | $\phi = 0^\circ$ (`use_angle=false`), $q = [1, 0, 0, 0]$ | $\mathbf{v} = \mathbf{0}$, $\boldsymbol{\omega} = \mathbf{0}$ | Yes | `meshes/clevis_pedestal.glb` |
| `pendulum` | No | `1.5` *(bound to `pend_mass`)* | `[1.0, 1.0, 0.18]` | `[0.4330, -0.2500, 0]` | $\phi = 60^\circ = 1.0472\,\text{rad}$ (`use_angle=true`), $q = [0.8660, 0, 0, 0.5000]$ | $\mathbf{v} = \mathbf{0}$, $\boldsymbol{\omega} = \mathbf{0}$ | Yes | `meshes/pendulum_arm_1m.glb` |

> [!NOTE]
> In the `pendulum` local frame, the pivot lies at $\mathbf{p}_j' = [0, 0.5, 0]^T\,\text{m}$, placing the center of mass $L_c = 0.5\,\text{m}$ directly below the pivot when $\phi = 0$. Rotating counter-clockwise by $\phi_0 = 60^\circ$ locates the center of mass at $x_0 = L_c \sin 60^\circ = 0.4330\,\text{m}$, $y_0 = -L_c \cos 60^\circ = -0.2500\,\text{m}$—matching the exact initial transform with zero assembly error.

### Joints

| Name | Type | Body $i$ | Body $j$ | Local $\mathbf{p}_i$ (m) | Local $\mathbf{p}_j$ (m) | Equations Removed |
|---|---|---|---|---|---|---|
| `pivot` | `revolute` | `ground` | `pendulum` | `[0, 0, 0]` | `[0, 0.5, 0]` | 2 (planar pin $x, y$) |

### Force Elements

| Name | Type | Bodies | Key Parameters | Field Bindings |
|---|---|---|---|---|
| `pivot_damper` | `torsional_spring_damper` | `ground` $\to$ `pendulum` | `axis_i = [0, 0, 1]`, `free_angle = 0 rad`, `stiffness = 0 N·m/rad`, `damping = 0.25 N·m·s/rad` | `Force.damping = damp_coeff` |
| `gravity` | `gravity` | Global (all bodies with `gravity=true`) | `acceleration = [0, -9.81, 0] m/s²` | — |

### DOF Accounting (`sim.validate`)

- **Generalized coordinates:** 2 planar bodies $\times$ 3 coordinates $(x, y, \phi) = 6$.
- **Constraint equations:** 3 ground constraints + 2 from 1 revolute joint (`pivot`) + 0 drivers $= 5$.
- **Degrees of freedom:** $6 - 5 = \mathbf{1\text{ DOF}}$ (single rotational coordinate $\phi$).
- **Initial residuals:** `initial_constraint_error = 0`, `initial_velocity_error = 0` (`valid = true`, 0 errors, 0 warnings).

---

## 3. Diagram, Signal Pipeline & Analysis Configuration

### User Parameters & Field Bindings

Three parameters are defined in `settings.parameters` and placed as dedicated diagram parameter nodes along the left edge of the canvas:

| Parameter | Value | Diagram Canvas Position `[x, y]` | Consumers (Field Bindings & Signal Blocks) |
|---|---|---|---|
| `pend_mass` | `1.5` | `[-340, -100]` | Bound to `pendulum` (`Body.mass`, start-bindable); referenced inside `energy_expr` formula |
| `damp_coeff` | `0.25` | `[-340, 20]` | Bound to `pivot_damper` (`Force.damping`, start-bindable) |
| `speed_limit` | `1.5` | `[-340, 140]` | Read live by signal block `limit_param` (`kind = "parameter"`) |

### Diagram Groups (`editor.groups`)

| Group Name | Initial State | Member Entities | Member Parameter Nodes | Synthesized Boundary Ports When Collapsed |
|---|---|---|---|---|
| **`Parameters`** | Expanded (`collapsed: false`) | *(none)* | `pend_mass`, `damp_coeff`, `speed_limit` | 2 outgoing parameter binding wires (`pend_mass` $\to$ `pendulum` `Body.mass`, `damp_coeff` $\to$ `pivot_damper` `Force.damping`); `speed_limit` (in `limit_param`) and `pend_mass` (in `energy_expr`) are referenced by name rather than drawn as binding wires |
| **`Signal Processing`** | Expanded (`collapsed: false`) | `limit_param`, `speed_abs`, `speed_min`, `speed_max`, `energy_expr`, `state_vec`, `vec_scale`, `picked_rate` | *(none)* | 2 incoming signal ports (`phi_src`, `omega_src`) + 3 outgoing signal ports (`speed_min`, `energy_expr`, `picked_rate`) feeding `monitor_scope` |

### Signal Blocks & Wiring (11 Blocks)

| Block Name | Kind | Group | Inputs (`u1`, `u2`, ...) | Out Width | Configuration & Role |
|---|---|---|---|---|---|
| `phi_src` | `source` | *(ungrouped)* | — | 1 | Reads `pendulum` $\to$ `position.phi` ($\phi$ in rad) |
| `omega_src` | `source` | *(ungrouped)* | — | 1 | Reads `pendulum` $\to$ `velocity.phi` ($\dot{\phi}$ in rad/s) |
| `limit_param` | `parameter` | `Signal Processing` | — | 1 | Emits live value of `speed_limit` (`1.5`) |
| `speed_abs` | `abs` | `Signal Processing` | `u1 = omega_src` | 1 | Computes $|\dot{\phi}|$ |
| `speed_min` | `min` | `Signal Processing` | `u1 = speed_abs`, `u2 = limit_param` | 1 | Clipped speed $\min(|\dot{\phi}|, 1.5)$ |
| `speed_max` | `max` | `Signal Processing` | `u1 = speed_abs`, `u2 = limit_param` | 1 | Floored speed $\max(|\dot{\phi}|, 1.5)$ |
| `energy_expr` | `expression` | `Signal Processing` | `u1 = phi_src`, `u2 = omega_src` | 1 | `0.5*0.18*u2^2 + pend_mass*9.81*0.5*(1 - cos(u1))` |
| `state_vec` | `combine` | `Signal Processing` | `u1 = phi_src`, `u2 = omega_src` | **2** | Packs 2-vector $[\phi, \dot{\phi}]^T$ (`value1`, `value2`) |
| `vec_scale` | `gain` | `Signal Processing` | `u1 = state_vec` | **2** | Element-wise gain (`gain = 1.0`), preserving 2-vector width |
| `picked_rate` | `bias` | `Signal Processing` | `u1 = vec_scale` *(element `2`)* | **1** | `elements = {"u1": 2}`, `bias = 0.0` — extracts 2nd vector component ($\dot{\phi}$) as a scalar |
| `monitor_scope` | `scope` | *(ungrouped)* | `u1 = speed_min`, `u2 = energy_expr`, `u3 = picked_rate` | — | Live rolling oscilloscope (`span = 4.0 s`) |

### Signal-Flow Architecture

```mermaid
flowchart LR
    subgraph Parameters["Group: Parameters"]
        P1["pend_mass = 1.5"]
        P2["damp_coeff = 0.25"]
        P3["speed_limit = 1.5"]
    end

    subgraph Plant["Mechanical Plant"]
        PEND["pendulum (Body)"]
        DAMP["pivot_damper (Force)"]
    end

    P1 -. "Body.mass" .-> PEND
    P2 -. "Force.damping" .-> DAMP

    PHI["phi_src (position.phi)"]
    OMG["omega_src (velocity.phi)"]
    PEND --> PHI
    PEND --> OMG

    subgraph SigProc["Group: Signal Processing"]
        LIM["limit_param (parameter)"]
        ABS["speed_abs (abs)"]
        SMIN["speed_min (min)"]
        SMAX["speed_max (max)"]
        EEXP["energy_expr (expression)"]
        COMB["state_vec (combine, w=2)"]
        GAIN["vec_scale (gain=1, w=2)"]
        PICK["picked_rate (bias=0, pick u1[2])"]

        ABS --> SMIN
        LIM --> SMIN
        ABS --> SMAX
        LIM --> SMAX
        COMB -- "vec[2]" --> GAIN
        GAIN -- "u1[2]" --> PICK
    end

    P3 -. "by name" .-> LIM
    P1 -. "by name" .-> EEXP

    OMG --> ABS
    PHI --> EEXP
    OMG --> EEXP
    PHI --> COMB
    OMG --> COMB

    SCOPE["monitor_scope (scope, span=4 s)"]
    SMIN -- "u1" --> SCOPE
    EEXP -- "u2" --> SCOPE
    PICK -- "u3" --> SCOPE
```

---

## 4. Governing Equations & Analytical Verification

### Pendulum Dynamics About the Pivot

Because the revolute joint constrains the point $\mathbf{p}_j' = [0, L_c, 0]^T$ ($L_c = 0.5\,\text{m}$) to remain at the world origin, the pendulum's center of mass travels along a circle of radius $L_c$:

$$
x(\phi) = L_c \sin\phi, \qquad y(\phi) = -L_c \cos\phi, \qquad \|\mathbf{v}_{\text{COM}}\| = L_c |\dot{\phi}|
$$

By the parallel-axis theorem, the effective mass moment of inertia about the fixed pivot $O$ is:

$$
I_O = I_{zz} + m L_c^2 = 0.18 + 1.5(0.5)^2 = 0.18 + 0.375 = 0.555\,\text{kg}\cdot\text{m}^2
$$

Applying Lagrange's equation (or Euler's moment equation about $O$) with viscous damping torque $\tau_d = -c_t \dot{\phi}$ yields the nonlinear equation of motion:

$$
I_O \ddot{\phi} + c_t \dot{\phi} + m g L_c \sin\phi = 0
$$

Substituting $m = 1.5\,\text{kg}$, $g = 9.81\,\text{m/s}^2$, $L_c = 0.5\,\text{m}$, and $c_t = 0.25\,\text{N}\cdot\text{m}\cdot\text{s/rad}$ gives $m g L_c = 7.3575\,\text{N}\cdot\text{m}$ and the small-angle linearized modal parameters:

$$
\omega_n = \sqrt{\frac{m g L_c}{I_O}} = \sqrt{\frac{7.3575}{0.555}} \approx 3.6410\,\text{rad/s} \quad (f_n \approx 0.5795\,\text{Hz}, \; T_n \approx 1.7257\,\text{s})
$$

$$
\zeta = \frac{c_t}{2\sqrt{I_O m g L_c}} = \frac{0.25}{2\sqrt{0.555 \times 7.3575}} \approx 0.0619, \qquad \sigma = \zeta \omega_n = \frac{c_t}{2 I_O} \approx 0.2252\,\text{s}^{-1}
$$

With $\zeta \approx 0.062$, the pendulum is lightly underdamped and completes slightly more than two full damped oscillation cycles during the $4.0\,\text{s}$ run (the initial large-angle release at $\phi_0 = 60^\circ$ lengthens the first swing period slightly above $T_n$).

### Verifying `energy_expr` vs. Full Mechanical Energy

Look closely at the formula authored in `energy_expr`:

$$
E_{\text{expr}}(\phi, \dot{\phi}) = \frac{1}{2}(0.18)\dot{\phi}^2 + m g L_c (1 - \cos\phi)
$$

- **Potential energy term:** Measured relative to bottom dead center ($y = -0.5\,\text{m}$). At $t = 0$ ($\phi_0 = 60^\circ$, $\dot{\phi}_0 = 0$):

$$
E_{\text{expr}}(0) = 0 + 1.5 \times 9.81 \times 0.5 \times (1 - \cos 60^\circ) = 7.3575 \times 0.5 = 3.67875\,\text{J}
$$

  This matches the verified starting value `block.energy_expr.value = 3.6787` exactly.
- **Kinetic energy term:** Uses the *centroidal* rotational inertia $I_{zz} = 0.18\,\text{kg}\cdot\text{m}^2$ rather than the full pivot inertia $I_O = I_{zz} + m L_c^2 = 0.555\,\text{kg}\cdot\text{m}^2$. At $t = 4.0\,\text{s}$ ($\phi = 0.0499\,\text{rad}$, $\dot{\phi} = -1.5009\,\text{rad/s}$):
  - `energy_expr` evaluates to $\frac{1}{2}(0.18)(-1.5009)^2 + 7.3575(1 - \cos 0.0499) = 0.2027 + 0.0092 = 0.2119\,\text{J}$ (exact match to `0.2119`).
  - Meanwhile, the full rigid-body kinetic energy reported by `analysis.energy` includes the translational term $\frac{1}{2} m (L_c \dot{\phi})^2$:

$$
T_{\text{total}}(4.0\,\text{s}) = \frac{1}{2} I_O \dot{\phi}^2 = \frac{1}{2}(0.555)(-1.5009)^2 = 0.6251\,\text{J}
$$

  which matches the verified `analysis.energy` end kinetic energy (`0.6251 J`) to four significant figures!

### Verifying Vector Packing & Element Picking

The chain `phi_src` + `omega_src` $\to$ `state_vec` $\to$ `vec_scale` $\to$ `picked_rate` tests `msim-gui`'s vector signal propagation:
- `state_vec` outputs width 2: `value1` $= \phi$, `value2` $= \dot{\phi}$.
- `vec_scale` multiplies every vector element by `gain = 1.0`, preserving width 2.
- `picked_rate` picks 1-based element `2` from `u1` and adds `bias = 0.0`, producing a scalar whose entire trajectory matches `pendulum.velocity.phi` identically (`min = -3.3058`, `max = 2.7087`, `RMS = 1.7444`).

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the example:** Launch `msim-gui` and choose **File > Examples > Diagrams & Analysis > Signal Blocks & Diagram Groups** (`assets/examples/diagrams/signal_blocks_and_groups.msim`).
2. **Inspect Parameters & Bindings:**
   - Open **Model > Parameters** in the left tree to view `pend_mass = 1.5`, `damp_coeff = 0.25`, and `speed_limit = 1.5`, along with their usage links.
   - Select `pendulum` and `pivot_damper` in the **Model** tree and check **Properties > Bound fields** to confirm `Body.mass = pend_mass` and `Force.damping = damp_coeff`.
3. **Explore the Diagram & Groups:**
   - Switch to the **Diagram** tab behind the 3D Viewport and press **`F`** to frame the graph.
   - Observe the **`Parameters`** group on the left and the **`Signal Processing`** group in the middle, both initially expanded as labeled frames.
   - Click the **chevron** on the **`Signal Processing`** group header to collapse all eight blocks into a single compact subsystem node—notice how `msim-gui` automatically synthesizes two input ports (`phi_src`, `omega_src`) and three output ports (`speed_min`, `energy_expr`, `picked_rate`) crossing into `monitor_scope`. Click again (or double-click) to re-expand it.
   - Inspect the **Model** tree's **Diagram groups** section and note the `GROUP` badges on member entities.
4. **Inspect Vector Widths & Element Picking:**
   - Select `state_vec` (`combine`), `vec_scale` (`gain`), and `picked_rate` (`bias`) in the Diagram.
   - In **Properties**, verify that `picked_rate` has input element picker `u1 -> 2`, reducing the 2-element vector wire back to a scalar before entering `monitor_scope`.
5. **Run & Watch the Live Scope:**
   - Press **`F5`** (Play) to run the $4.0\,\text{s}$ dynamic simulation.
   - Watch the live rolling traces inside `monitor_scope` (both in its miniature diagram preview and by opening its **Scope** tab in the bottom dock):
     - `u1` (`speed_min`): flat-topped arches clipped cleanly at `1.5 rad/s` whenever the pendulum swings faster than `speed_limit`.
     - `u2` (`energy_expr`): decaying oscillations starting from `3.6787 J` down to `0.2119 J`.
     - `u3` (`picked_rate`): damped sinusoidal angular velocity recovered from the 2-element state vector.
6. **Verify in Plots:**
   - Open **Plot 1** in the bottom dock and add `block.speed_abs.value`, `block.speed_min.value`, and `block.speed_max.value` versus `time` to see how `min` and `max` partition $|\dot{\phi}|$ cleanly across the horizontal line `y = 1.5`.

---

## 6. Verified Simulation Results

Verified via headless execution (`msim-editor --headless`):

- **Execution:** `state = finished`, `800 / 800` steps (`final_time = 4.0 s`), `801` samples, `0` invalid samples, `81` recorded signals, `0` errors/warnings.
- **Constraint accuracy (final step):** Max position residual $= 1.7806 \times 10^{-12}$, max velocity residual $= 2.5938 \times 10^{-11}$.
- **Energy summary (`analysis.energy`):**
  - Kinetic energy: $0 \to 0.6251\,\text{J}$
  - Potential energy (relative to $y = 0$): $-3.6788 \to -7.3483\,\text{J}$
  - Total mechanical energy: $-3.6788 \to -6.7232\,\text{J}$
  - Mechanical energy removed by `pivot_damper` over $4.0\,\text{s}$: $3.0445\,\text{J}$ *(reported in `balance_drift = 3.044487 J`, because `analysis.energy` accumulates linear `SpringDamper` dissipation separately from `Force` torsional dampers)*.

### Key Recorded Signals

| Signal | Unit | Start ($t=0$) | End ($t=4\,\text{s}$) | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `pendulum.position.x` | m | `0.4330` | `0.0250` | `-0.3734` | `0.4330` | `0.0186` | `0.2331` |
| `pendulum.position.y` | m | `-0.2500` | `-0.4994` | `-0.5000` | `-0.2500` | `-0.4385` | `0.4423` |
| `pendulum.position.phi` | rad | `1.0472` | `0.0499` | `-0.8431` | `1.0472` | `0.0410` | `0.5063` |
| `pendulum.velocity.phi` | rad/s | `0.0000` | `-1.5009` | `-3.3058` | `2.7087` | `-0.2499` | `1.7444` |
| `block.limit_param.value` | — | `1.5000` | `1.5000` | `1.5000` | `1.5000` | `1.5000` | `1.5000` |
| `block.speed_abs.value` | — | `0.0000` | `1.5009` | `0.0000` | `3.3058` | `1.5195` | `1.7444` |
| `block.speed_min.value` | — | `0.0000` | `1.5000` | `0.0000` | `1.5000` | `1.1563` | `1.2468` |
| `block.speed_max.value` | — | `1.5000` | `1.5009` | `1.5000` | `3.3058` | `1.8631` | `1.9335` |
| `block.energy_expr.value` | — | `3.6787` | `0.2119` | `0.2119` | `3.6787` | `1.1787` | `1.4148` |
| `block.state_vec.value1` | — | `1.0472` | `0.0499` | `-0.8431` | `1.0472` | `0.0410` | `0.5063` |
| `block.state_vec.value2` | — | `0.0000` | `-1.5009` | `-3.3058` | `2.7087` | `-0.2499` | `1.7444` |
| `block.vec_scale.value1` | — | `1.0472` | `0.0499` | `-0.8431` | `1.0472` | `0.0410` | `0.5063` |
| `block.vec_scale.value2` | — | `0.0000` | `-1.5009` | `-3.3058` | `2.7087` | `-0.2499` | `1.7444` |
| `block.picked_rate.value` | — | `0.0000` | `-1.5009` | `-3.3058` | `2.7087` | `-0.2499` | `1.7444` |

---

## 7. Experiments to Try

1. **Upgrade `energy_expr` to Total Mechanical Energy:** Edit `energy_expr`'s formula from `0.5*0.18*u2^2 + pend_mass*9.81*0.5*(1 - cos(u1))` to `0.5*(0.18 + pend_mass*0.25)*u2^2 + pend_mass*9.81*0.5*(1 - cos(u1))` so it includes the translational kinetic energy $\frac{1}{2}m(L_c\dot{\phi})^2$. Re-run and verify that `block.energy_expr.value` becomes strictly monotonically decreasing (flattening smoothly at every turning point where $\dot{\phi} = 0$) and matches `system.energy.mechanical + 7.3575` to machine precision!
2. **Parametric Sweep with Hold Overlay:** In **Plot 1**, plot `pendulum.position.phi` vs. `time` and enable **Hold**. Then change `damp_coeff` in **Model > Parameters** from `0.25` to `0.05` (very lightly damped) and `0.80` (heavily damped), re-running after each change. Notice how editing one parameter updates `pivot_damper` automatically without touching the entity Inspector.
3. **Flip the Element Picker & Scale the State Vector:** Change `vec_scale`'s `gain` from `1.0` to `57.29578` ($180/\pi$) and switch `picked_rate`'s element picker on `u1` from element `2` to element `1`. Re-run and verify that `block.picked_rate.value` now outputs the pendulum angle in **degrees** (starting at `60.0°` instead of `1.0472 rad`) directly inside `monitor_scope`.

---

**Related Documentation:**
- [Node Diagram, Signal Blocks, Vectors & Closed-Loop Control](../../diagram-and-blocks.md)
- [Simulation, Playback, Plots, FFT Spectrum & Matrices](../../simulation-and-analysis.md)
- Next example: [Phase Portrait & Saved Plots](phase_portrait_and_plots.md)
