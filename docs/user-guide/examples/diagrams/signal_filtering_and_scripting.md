# Signal Filtering & Lua Analytics

| Property | Value |
|---|---|
| **Example File** | `assets/examples/diagrams/signal_filtering_and_scripting.msim` |
| **Category** | Diagrams & Analysis |
| **Mode / Analysis** | Planar (`2D`) / Dynamic (Y-up, MKS units, angle display in degrees) |
| **Verified Topology** | 2 bodies (`6` coordinates), 1 revolute joint, 3 forces, `5` constraint equations, **1 DOF** |
| **Duration & Step Size** | $t_{\text{end}} = 4.0\,\text{s}$, $\Delta t = 0.005\,\text{s}$ (`800` steps, `801` recorded samples) |
| **Gravity & Stabilization** | Gravity Force entity $[0, -9.81, 0]\,\text{m/s}^2$; Baumgarte stabilization ON ($\alpha = 10$, $\beta = 10$) |
| **Key Features** | Dual-tone forced torsional oscillator, 12-block signal-processing pipeline (`sine`, `pulse`, `source`, `low_pass`, `derivative`, `integrator`, `dead_zone`, `relay`, `time_delay`, `switch`, 2-output inline Lua `script` block `rms_peak_lua`, 4-channel `scope`), 1 Saved Plot (`Raw vs Low-Pass Filtered Velocity`) |

---

## 1. Physical Overview & Feature Focus

This example serves as a complete **signal-processing and embedded-Lua test bench** inside `msim-gui`. A driven torsional flywheel produces a clean, dual-tone angular velocity signal—a large $0.6\,\text{Hz}$ oscillation near torsional resonance superposed with a faster $3.0\,\text{Hz}$ harmonic ripple—which immediately feeds a **12-block processing pipeline** spanning filtering, differentiation, integration, nonlinear shaping, transport delay, gated switching, and a custom **multi-output inline Lua `script` block**.

In `msim-gui`, this model brings together the full signal-block library from [Node Diagram, Signal Blocks, Vectors & Closed-Loop Control](../../diagram-and-blocks.md), the visualization workflow from [Simulation, Playback, Plots, FFT Spectrum & Matrices](../../simulation-and-analysis.md), and sandboxed Lua scripting from [Scripting & Automation](../../scripting-and-automation.md):

1. **Dynamic Filtering & Calculus Blocks:** A first-order `low_pass` filter ($\tau = 0.12\,\text{s}$) attenuates the $3.0\,\text{Hz}$ ripple while preserving the $0.6\,\text{Hz}$ fundamental, feeding both a backward-difference `derivative` acceleration estimator (`accel_est`) and an `integrator` angle estimator (`angle_est`).
2. **Nonlinear Conditioning & Hysteresis:** A `dead_zone` (`deadband`, $[-0.25, +0.25]$) suppresses small zero-crossing excursions, while a `relay` (`hysteresis_relay`, switching at $\pm 0.4\,\text{rad/s}$) produces a chatter-free $\pm 1$ direction indicator.
3. **Transport Delay & Gated Signal Routing:** A `time_delay` block (`0.15 s`) and a $0.5\,\text{Hz}$ `pulse` generator (`gate_pulse`) drive a 3-input `switch` (`mode_switch`) that alternates every second between the live filtered velocity and its $0.15\,\text{s}$-delayed copy.
4. **Inline Multi-Output Lua Script Block (`rms_peak_lua`):** A 13-line sandboxed Lua block maintains persistent state (`sum_sq`, `count`, `peak`) across all 801 steps and emits a **2-element vector** `[running_rms, running_peak]` (`block.rms_peak_lua.value1` and `.value2`) directly into the recording and **Plot 1**.

---

## 2. Mechanical Plant Anatomy

The document contains **18 entities** in total: 2 bodies, 1 revolute joint, 3 force elements, and 12 signal blocks.

### Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Initial Orientation | Initial Velocity | Gravity | Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | `1.0` | `[1.0, 1.0, 1.0]` | `[0, 0, 0]` | $\phi = 0^\circ$ (`use_angle=false`), $q = [1, 0, 0, 0]$ | $\mathbf{v} = \mathbf{0}$, $\boldsymbol{\omega} = \mathbf{0}$ | Yes | `meshes/clevis_pedestal.glb` |
| `flywheel` | No | `2.5` | `[1.0, 1.0, 0.12]` | `[0, 0, 0]` | $\phi = 0^\circ$ (`use_angle=false`), $q = [1, 0, 0, 0]$ | $\mathbf{v} = \mathbf{0}$, $\boldsymbol{\omega} = \mathbf{0}$ | Yes | `meshes/flywheel_rotor.glb` |

> [!NOTE]
> Because `flywheel`'s center of mass sits directly on the fixed `spindle` pivot at $[0, 0, 0]$, gravity exerts zero net torque about the spindle ($x \equiv 0$, $y \equiv 0$, $\text{PE} \equiv 0$) and the plant behaves as a pure 1-DOF linear rotational oscillator.

### Joints

| Name | Type | Body $i$ | Body $j$ | Local $\mathbf{p}_i$ (m) | Local $\mathbf{p}_j$ (m) | Equations Removed |
|---|---|---|---|---|---|---|
| `spindle` | `revolute` | `ground` | `flywheel` | `[0, 0, 0]` | `[0, 0, 0]` | 2 (planar pin $x, y$) |

### Force Elements

| Name | Type | Bodies | Key Parameters |
|---|---|---|---|
| `harmonic_torque` | `applied_torque` | `flywheel` (`frame = world`) | Base vector `torque = [0, 0, 1.2] N·m`; `expression = "sin(2*pi*0.6*t) + 0.35*sin(2*pi*3.0*t)"` |
| `return_torsion` | `torsional_spring_damper` | `ground` $\to$ `flywheel` | `axis_i = [0, 0, 1]`, `free_angle = 0 rad`, `stiffness = 1.5 N·m/rad`, `damping = 0.15 N·m·s/rad` |
| `gravity` | `gravity` | Global (all bodies with `gravity=true`) | `acceleration = [0, -9.81, 0] m/s²` *(reacted at `spindle`)* |

### DOF Accounting (`sim.validate`)

- **Generalized coordinates:** 2 planar bodies $\times$ 3 coordinates $(x, y, \phi) = 6$.
- **Constraint equations:** 3 ground constraints + 2 from `spindle` + 0 drivers $= 5$.
- **Degrees of freedom:** $6 - 5 = \mathbf{1\text{ DOF}}$ (flywheel rotation $\phi$).
- **Initial residuals:** `initial_constraint_error = 0`, `initial_velocity_error = 0` (`valid = true`, 0 errors, 0 warnings).

---

## 3. Diagram, Signal Pipeline & Analysis Configuration

This model uses **0 user parameters** and **0 diagram groups**, focusing all diagram real estate on **12 signal blocks** and **1 Saved Plot**.

### Signal Blocks & Wiring (12 Blocks)

| Block Name | Kind | Inputs (`u1`, `u2`, ...) | Out Width | Parameters & Behavior |
|---|---|---|---|---|
| `ref_sine` | `sine` | — | 1 | `amplitude = 1`, `frequency = 0.6 Hz`, `phase = 0 rad`, `bias = 0` (reference tone matching primary drive frequency) |
| `gate_pulse` | `pulse` | — | 1 | `amplitude = 1`, `frequency = 0.5 Hz`, `duty_cycle = 0.5`, `delay_time = 0.1 s`, `bias = 0` (0.5 Hz switching gate) |
| `omega_src` | `source` | — | 1 | Reads `flywheel` $\to$ `velocity.phi` ($\omega = \dot{\phi}$ in rad/s) |
| `lowpass_omega` | `low_pass` *(Delay)* | `u1 = omega_src` | 1 | `time_constant = 0.12 s`, `initial = 0` (first-order smoothing filter) |
| `accel_est` | `derivative` | `u1 = lowpass_omega` | 1 | Backward difference $(u_n - u_{n-1}) / \Delta t$ (`0` at $t = 0$) |
| `angle_est` | `integrator` *(Delay)* | `u1 = lowpass_omega` | 1 | `initial = 0`, `limited = false` (Euler integration of filtered velocity) |
| `deadband` | `dead_zone` | `u1 = lowpass_omega` | 1 | `lower = -0.25`, `upper = 0.25` (zeroes small speeds within $\pm 0.25\,\text{rad/s}$) |
| `hysteresis_relay` | `relay` | `u1 = lowpass_omega` | 1 | `lower = -0.4` (`switch_off`), `upper = 0.4` (`switch_on`), `output_low = -1.0`, `output_high = 1.0` |
| `delayed_signal` | `time_delay` *(Delay)* | `u1 = lowpass_omega` | 1 | `delay_time = 0.15 s` (30 steps at $\Delta t = 0.005\,\text{s}$), `initial = 0` |
| `mode_switch` | `switch` | `u1 = lowpass_omega`, `u2 = gate_pulse`, `u3 = delayed_signal` | 1 | `threshold = 0.5` (outputs `u1` when `u2 >= 0.5`, else `u3`) |
| `rms_peak_lua` | `script` | `u1 = omega_src` | **2** | Inline Lua block emitting `{running_rms, running_peak}` as `value1` and `value2` |
| `pipeline_scope` | `scope` | `u1 = omega_src`, `u2 = lowpass_omega`, `u3 = mode_switch`, `u4 = hysteresis_relay` | — | 4-channel rolling oscilloscope (`span = 4.0 s`) |

### Signal-Flow Architecture

```mermaid
flowchart LR
    FLY["flywheel (Body)"]
    OMG["omega_src (velocity.phi)"]
    REF["ref_sine (0.6 Hz)"]
    PULSE["gate_pulse (0.5 Hz square)"]

    FLY --> OMG

    LP["lowpass_omega (low_pass, T=0.12 s)"]
    LUA["rms_peak_lua (Lua script, w=2)"]
    DER["accel_est (derivative)"]
    INT["angle_est (integrator)"]
    DZ["deadband (dead_zone, +-0.25)"]
    REL["hysteresis_relay (relay, +-0.4 -> +-1)"]
    DLY["delayed_signal (time_delay, 0.15 s)"]
    SW["mode_switch (switch, thr=0.5)"]
    SCOPE["pipeline_scope (scope, span=4 s)"]
    PLOT1["Plot 1: Raw vs Low-Pass Filtered Velocity"]

    OMG --> LP
    OMG --> LUA
    OMG -- "u1" --> SCOPE
    OMG --> PLOT1

    LP --> DER
    LP --> INT
    LP --> DZ
    LP --> REL
    LP --> DLY
    LP -- "u1 (high)" --> SW
    PULSE -- "u2 (ctrl)" --> SW
    DLY -- "u3 (low)" --> SW

    LP -- "u2" --> SCOPE
    SW -- "u3" --> SCOPE
    REL -- "u4" --> SCOPE

    LP --> PLOT1
    LUA -- "value1 (Running RMS)" --> PLOT1
```

### Inline Lua Script Verbatim — `rms_peak_lua` (`output_width = 2`)

```lua
function init(s)
  s.sum_sq = 0.0
  s.count = 0
  s.peak = 0.0
end
function step(t, dt, u, s)
  local v = u[1]
  s.sum_sq = s.sum_sq + v * v
  s.count = s.count + 1
  local av = math.abs(v)
  if av > s.peak then s.peak = av end
  return {math.sqrt(s.sum_sq / s.count), s.peak}
end
```

#### Line-by-Line Walkthrough

- **Lines 1–5 (`init(s)`):** Called once at simulation reset/start with a fresh per-block state table `s`. Initializes the cumulative sum of squares (`s.sum_sq = 0.0`), the sample counter (`s.count = 0`), and the running absolute peak (`s.peak = 0.0`).
- **Line 6 (`step(t, dt, u, s)`):** Invoked once at $t = 0$ and once after every simulation step (801 invocations total over $4.0\,\text{s}$). Receives current time `t`, step size `dt`, flattened input table `u`, and persistent state table `s`.
- **Line 7 (`local v = u[1]`):** Reads scalar input `u1` (`omega_src`, i.e., `flywheel.velocity.phi`) using Lua's 1-based indexing.
- **Lines 8–9 (`s.sum_sq` & `s.count`):** Accumulates $v^2$ and increments the sample count $k = 1, 2, \dots, 801$.
- **Lines 10–11 (`av` & `s.peak`):** Computes $|v|$ and updates the running peak latch whenever a new maximum speed is observed.
- **Line 12 (`return {math.sqrt(s.sum_sq / s.count), s.peak}`):** Returns a 2-element Lua table matching `output_width = 2`. Element 1 is recorded as `block.rms_peak_lua.value1` (cumulative running RMS) and element 2 as `block.rms_peak_lua.value2` (cumulative running peak $|\omega|$).

### Saved Plot 1 — `"Raw vs Low-Pass Filtered Velocity"`

- **X-Axis:** `time`
- **Display Options:** `grid = true`, `equal = false`, `log_x = false`, `log_y = false`, `hold = false`, `fit = true`

| Curve # | Label | Signal | Color |
|---|---|---|---|
| 1 | `Raw Omega` | `block.omega_src.value` | `#4da3ff` |
| 2 | `Filtered Omega` | `block.lowpass_omega.value` | `#ff9e4a` |
| 3 | `Running RMS (Lua)` | `block.rms_peak_lua.value1` | `#5ad67d` |

---

## 4. Governing Equations & Analytical Verification

### Forced Torsional Flywheel Dynamics

With $I_{zz} = 0.12\,\text{kg}\cdot\text{m}^2$, $k_t = 1.5\,\text{N}\cdot\text{m/rad}$, $c_t = 0.15\,\text{N}\cdot\text{m}\cdot\text{s/rad}$, and dual-tone applied torque $\tau_{\text{ext}}(t) = 1.2\left[\sin(2\pi f_1 t) + 0.35\sin(2\pi f_2 t)\right]\,\text{N}\cdot\text{m}$ ($f_1 = 0.60\,\text{Hz}$, $f_2 = 3.0\,\text{Hz}$), the flywheel satisfies the linear second-order ODE:

$$
I_{zz}\ddot{\phi} + c_t\dot{\phi} + k_t\phi = 1.2\sin(2\pi \cdot 0.6\,t) + 0.42\sin(2\pi \cdot 3.0\,t)
$$

Its undamped natural frequency and damping ratio are:

$$
\omega_n = \sqrt{\frac{k_t}{I_{zz}}} = \sqrt{\frac{1.5}{0.12}} = \sqrt{12.5} \approx 3.5355\,\text{rad/s} \quad (f_n \approx 0.5627\,\text{Hz})
$$

$$
\zeta = \frac{c_t}{2\sqrt{k_t I_{zz}}} = \frac{0.15}{2\sqrt{0.18}} \approx 0.1768
$$

Because the primary excitation $f_1 = 0.60\,\text{Hz}$ ($\omega_1 = 3.7699\,\text{rad/s}$) sits right next to torsional resonance ($f_n = 0.5627\,\text{Hz}$), the mechanical impedance $Z(j\omega) = c_t + j(\omega I_{zz} - k_t/\omega)$ is very small at $f_1$ ($|Z(j\omega_1)| \approx 0.1596\,\text{N}\cdot\text{m}\cdot\text{s/rad}$), yielding a large steady-state velocity amplitude $|\Omega_1| = 1.2 / 0.1596 \approx 7.52\,\text{rad/s}$—matching the verified peak angular velocity **`7.4414 rad/s`**! Meanwhile, the $3.0\,\text{Hz}$ harmonic ($\omega_2 = 18.8496\,\text{rad/s}$) sits well above resonance ($|Z(j\omega_2)| \approx 2.188\,\text{N}\cdot\text{m}\cdot\text{s/rad}$), adding a crisp $\approx 0.19\,\text{rad/s}$ ripple on top of the main waveform.

### First-Order Low-Pass Filter Analysis (`lowpass_omega`)

In `msim-gui`, the `low_pass` block with time constant $T = 0.12\,\text{s}$ and step size $\Delta t = 0.005\,\text{s}$ outputs $x_n$ ($x_0 = 0$) and updates via the backward-Euler recurrence:

$$
x_{n+1} = x_n + \frac{\Delta t}{T + \Delta t}(u_n - x_n) = x_n + 0.04\,(u_n - x_n)
$$

Its continuous-time counterpart $H(j\omega) = \frac{1}{1 + j\omega T}$ has $-3\,\text{dB}$ cutoff frequency:

$$
f_c = \frac{1}{2\pi T} = \frac{1}{2\pi(0.12)} \approx \mathbf{1.3263\,\text{Hz}}
$$

which sits cleanly between the two excitation tones ($0.60\,\text{Hz} < f_c < 3.0\,\text{Hz}$):

| Tone | Frequency $f$ | Normalized $\omega T$ | Gain $|H(j\omega)|$ | Attenuation (dB) | Phase Lag $\angle H(j\omega)$ |
|---|---|---|---|---|---|
| **Fundamental drive** | `0.60 Hz` | `0.4524` | `0.9111` | `-0.81 dB` *(passed)* | `-24.3°` ($\approx 0.113\,\text{s}$ lag) |
| **High-freq ripple** | `3.00 Hz` | `2.2619` | `0.4043` | `-7.86 dB` *(suppressed ~60%)* | `-66.2°` |

This immediately explains why `lowpass_omega` RMS drops cleanly from `4.0074` to `3.5186` (ratio `0.878`, reflecting both the $0.911$ fundamental gain, ripple suppression, and startup transient) and peaks drop from `7.4414` to `6.6584 rad/s`.

### Exact Verification of Running Lua Analytics & Nonlinear Blocks

1. **Lua Running RMS & Running Peak (`rms_peak_lua`):**
   Over all $N = 801$ recorded samples ($k = 1, \dots, 801$), the Lua script computes:

$$
y_1[N] = \sqrt{\frac{1}{N}\sum_{i=1}^{N} \omega_i^2}, \qquad y_2[N] = \max_{1 \le i \le N} |\omega_i|
$$

   Comparing the final Lua outputs at $t = 4.0\,\text{s}$ directly against `analysis.signal` statistics for `flywheel.velocity.phi`:
   - `block.rms_peak_lua.value1` (End) = **`4.0074`** $\equiv$ `flywheel.velocity.phi` (RMS) = **`4.0074`** *(exact match to 4 decimal places!)*.
   - `block.rms_peak_lua.value2` (End) = **`7.4414`** $\equiv$ $\max(|-7.0084|, |7.4414|)$ = **`7.4414`** *(exact match to 4 decimal places!)*.
2. **Dead Zone (`deadband`, $[-0.25, +0.25]$):**
   Applies $y = u - \operatorname{clamp}(u, -0.25, +0.25)$, shifting positive extrema down by `0.25` and negative extrema up by `0.25`:
   - Min: $-6.2843 + 0.25 = \mathbf{-6.0343}$ *(exact match!)*.
   - Max: $6.6584 - 0.25 = \mathbf{6.4084}$ *(exact match!)*.
   - End: $6.4059 - 0.25 = \mathbf{6.1559}$ *(exact match!)*.
3. **Hysteresis Relay (`hysteresis_relay`, $\pm 0.4 \to \pm 1$):**
   Because the output is always either `-1.0` or `+1.0`, $|y(t)|^2 \equiv 1$ at every sample, yielding exact verified **`RMS = 1.0000`**.
4. **Gated Switch (`mode_switch`) & Transport Delay (`delayed_signal`):**
   `delayed_signal` buffers `lowpass_omega` by $0.15\,\text{s}$ ($30$ steps). At $t = 4.0\,\text{s}$, `gate_pulse = 0 < 0.5`, so `mode_switch` routes `u3 = delayed_signal` and its final value (`6.2859`) matches `delayed_signal` (`6.2859`) identically!

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the example:** Load **File > Examples > Diagrams & Analysis > Signal Filtering & Lua Analytics** (`assets/examples/diagrams/signal_filtering_and_scripting.msim`).
2. **Walk the signal graph in the Diagram tab:**
   - Switch to the **Diagram** tab and press **`F`** to frame all 18 nodes.
   - Trace the fan-out from `omega_src` into `lowpass_omega` and `rms_peak_lua`, and then the fan-out from `lowpass_omega` into `accel_est`, `angle_est`, `deadband`, `hysteresis_relay`, `delayed_signal`, and `mode_switch`.
   - Select `rms_peak_lua` and inspect its inline Lua source code and `output_width = 2` setting right in the **Properties** inspector.
3. **Run (`F5`) & Inspect Plot 1 + Scope:**
   - Press **`F5`** to run the $4.0\,\text{s}$ simulation.
   - Look at **Plot 1** (`Raw vs Low-Pass Filtered Velocity`):
     - Blue (`Raw Omega`): shows the $0.6\,\text{Hz}$ resonant oscillation carrying small $3.0\,\text{Hz}$ ripples.
     - Orange (`Filtered Omega`): smoother, slightly phase-lagged curve with the $3.0\,\text{Hz}$ ripple attenuated.
     - Green (`Running RMS (Lua)`): climbs smoothly from `0` and settles toward the exact steady-run RMS **`4.0074 rad/s`**.
   - Open `pipeline_scope` (in the Diagram or bottom **Scope** tab) to inspect all four channels simultaneously: note the square $\pm 1$ transitions of `hysteresis_relay` and the sharp vertical steps in `mode_switch` every $1.0\,\text{s}$ as `gate_pulse` toggles between live and $0.15\,\text{s}$-delayed signals.
4. **Compare Calculus Estimates in Plot 2:**
   - Open **Plot 2** (**Results > New plot**) and overlay `flywheel.position.phi` against `block.angle_est.value` to see how the low-pass filter's $24.3^\circ$ phase lag propagates into the integrated angle estimate (`1.2382 rad` vs. `0.4237 rad` at $t = 4.0\,\text{s}$).

---

## 6. Verified Simulation Results

Verified via headless execution (`msim-editor --headless`):

- **Execution:** `state = finished`, `800 / 800` steps (`final_time = 4.0 s`), `801` samples, `0` invalid samples, `88` recorded signals, `0` errors/warnings.
- **Constraint accuracy (final step):** Max position residual $= 0$, max velocity residual $= 0$.
- **Energy summary (`analysis.energy`):** `KE: 0 -> 1.8322 J` ($\frac{1}{2}(0.12)(5.526)^2 = 1.8322\,\text{J}$, exact match!), `PE: 0 -> 0 J`, `balance_drift = 3.322465 J` *(driven by `harmonic_torque` work minus `return_torsion` spring storage and damping)*.

### Key Recorded Signals

| Signal | Unit | Start ($t=0$) | End ($t=4\,\text{s}$) | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `flywheel.position.phi` | rad | `0.0000` | `1.2382` | `-1.9210` | `1.7742` | `-0.0446` | `1.0445` |
| `flywheel.velocity.phi` | rad/s | `0.0000` | `5.5260` | `-7.0084` | `7.4414` | `0.3126` | `4.0074` |
| `block.ref_sine.value` | — | `0.0000` | `0.5878` | `-1.0000` | `1.0000` | `0.1202` | `0.7179` |
| `block.gate_pulse.value` | — | `0.0000` | `0.0000` | `0.0000` | `1.0000` | `0.4994` | `0.7067` |
| `block.omega_src.value` | — | `0.0000` | `5.5260` | `-7.0084` | `7.4414` | `0.3126` | `4.0074` |
| `block.lowpass_omega.value` | — | `0.0000` | `6.4059` | `-6.2843` | `6.6584` | `0.1138` | `3.5186` |
| `block.accel_est.value` | — | `0.0000` | `-6.6404` | `-23.1278` | `25.1730` | `1.5995` | `12.6791` |
| `block.angle_est.value` | — | `0.0000` | `0.4237` | `-1.7457` | `1.6176` | `-0.0596` | `0.9476` |
| `block.deadband.value` | — | `0.0000` | `6.1559` | `-6.0343` | `6.4084` | `0.0851` | `3.3137` |
| `block.hysteresis_relay.value` | — | `-1.0000` | `1.0000` | `-1.0000` | `1.0000` | `0.0537` | `1.0000` |
| `block.delayed_signal.value` | — | `0.0000` | `6.2859` | `-6.2843` | `6.2859` | `-0.1317` | `3.2820` |
| `block.mode_switch.value` | — | `0.0000` | `6.2859` | `-6.2843` | `6.2859` | `-0.5276` | `3.4139` |
| `block.rms_peak_lua.value1` | — | `0.0000` | **`4.0074`** | `0.0000` | `4.0074` | `2.4877` | `2.7136` |
| `block.rms_peak_lua.value2` | — | `0.0000` | **`7.4414`** | `0.0000` | `7.4414` | `4.8121` | `5.2772` |

---

## 7. Experiments to Try

1. **Extend `rms_peak_lua` to a 3-Output Crest-Factor Monitor:** Change `rms_peak_lua`'s `output_width` from `2` to `3` and update its `return` line to:
   ```lua
   local rms = math.sqrt(s.sum_sq / s.count)
   local crest = rms > 1e-9 and (s.peak / rms) or 0.0
   return {rms, s.peak, crest}
   ```
   Re-run and plot `block.rms_peak_lua.value3`—verify that the crest factor (`peak / RMS`) settles near `7.4414 / 4.0074 ≈ 1.857` (higher than a pure sine wave's $\sqrt{2} \approx 1.414$ because of the transient ramp-up and $3\,\text{Hz}$ ripple!).
2. **Sweep the Low-Pass Cutoff Frequency:** Enable **Hold** on **Plot 1**, then change `lowpass_omega`'s `time_constant` from `0.12 s` ($f_c = 1.33\,\text{Hz}$) to `0.02 s` ($f_c = 7.96\,\text{Hz}$, passes both tones with minimal lag) and `0.50 s` ($f_c = 0.32\,\text{Hz}$, heavily attenuates even the $0.6\,\text{Hz}$ fundamental). Compare the resulting curves directly in **Plot 1** and in **Spectrum**!
3. **Compare Raw vs. Filtered Differentiation Noise:** Wire a second `derivative` block directly from `omega_src` (bypassing `lowpass_omega`) and plot it alongside `block.accel_est.value` and `flywheel.acceleration.phi`. Notice how the $3.0\,\text{Hz}$ ripple is amplified $5\times$ relative to the $0.6\,\text{Hz}$ tone when differentiated raw ($d/dt$ multiplies each harmonic by $2\pi f$), showing why practical estimators always low-pass filter before differentiating.

---

**Related Documentation:**
- [Node Diagram, Signal Blocks, Vectors & Closed-Loop Control](../../diagram-and-blocks.md)
- [Simulation, Playback, Plots, FFT Spectrum & Matrices](../../simulation-and-analysis.md)
- [Scripting & Automation](../../scripting-and-automation.md)
- Previous example: [Sensors, Trails & Pose States](sensors_trails_and_states.md)
