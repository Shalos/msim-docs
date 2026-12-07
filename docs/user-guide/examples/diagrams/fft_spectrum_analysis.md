# FFT Spectrum Analysis

| Property | Value |
|---|---|
| **Example File** | `assets/examples/diagrams/fft_spectrum_analysis.msim` |
| **Category** | Diagrams & Analysis |
| **Mode / Analysis** | Planar (`2D`) / Dynamic (Y-up, MKS units, angle display in degrees) |
| **Verified Topology** | 3 bodies (`9` coordinates), 2 prismatic joints, 3 linear spring-dampers, `7` constraint equations, **2 DOF** |
| **Duration & Step Size** | $t_{\text{end}} = 5.0\,\text{s}$, $\Delta t = 0.005\,\text{s}$ (`1000` steps, `1001` recorded samples) |
| **Gravity & Stabilization** | Gravity Force entity $[0, -9.81, 0]\,\text{m/s}^2$; Baumgarte stabilization ON ($\alpha = 10$, $\beta = 10$) |
| **Key Features** | Two-DOF coupled linear oscillator exciting both normal modes simultaneously, 1 Saved Plot (`Coupled Mass Displacements`), preconfigured Hann-windowed FFT Spectrum (`editor.spectrum`) with DC mean removal |

---

## 1. Physical Overview & Feature Focus

This example uses a textbook **2-DOF symmetric coupled mass-spring-damper system** to showcase frequency-domain vibration analysis in `msim-gui`'s **Spectrum** panel alongside time-domain plotting.

Two identical $1.5\,\text{kg}$ linear carriages (`mass1` and `mass2`) ride horizontally along a $2\,\text{m}$ rail via prismatic guides. Three collinear linear spring-dampers anchor the carriages to the left and right stops ($k = 45\,\text{N/m}$) and couple them together ($k_c = 30\,\text{N/m}$). At $t = 0$, `mass2` sits at its static equilibrium position ($x_2 = +0.45\,\text{m}$) while `mass1` is displaced $+0.10\,\text{m}$ to the right of its equilibrium ($x_1 = -0.35\,\text{m}$ vs. $x_{1,\text{eq}} = -0.45\,\text{m}$) and released from rest.

Because this asymmetric initial condition projects equally onto both the **in-phase (symmetric)** and **out-of-phase (antisymmetric)** normal modes, the resulting time-domain response exhibits classic **beating** as energy trades back and forth between `mass1` and `mass2`, while the **Spectrum** panel cleanly splits the motion into two sharp spectral peaks!

In `msim-gui`, this model demonstrates the frequency-analysis and plotting tools documented in [Simulation, Playback, Plots, FFT Spectrum & Matrices](../../simulation-and-analysis.md) (and pairs cleanly with the signal-processing workflows in [Node Diagram, Signal Blocks, Vectors & Closed-Loop Control](../../diagram-and-blocks.md)):

1. **Preconfigured FFT Spectrum (`editor.spectrum`):** Opening the model restores the **Spectrum** panel pointed at `mass1.position.x` with a `hann` window and **Remove DC mean** enabled so the $-0.45\,\text{m}$ static equilibrium offset does not swamp the $0\,\text{Hz}$ bin.
2. **Saved Time-Series Overlay (`editor.plots`):** **Plot 1** overlays `mass1.position.x` and `mass2.position.x` versus `time` so you can watch beating and phase reversals directly beside the FFT peaks.
3. **Full Linear Energy Accounting:** Because all three dampers are linear `SpringDamper` elements, `analysis.energy` tracks elastic, kinetic, and dissipated energy to parts-per-million precision (`balance_drift = 1.19e-6 J`).

---

## 2. Mechanical Plant Anatomy

The document contains **9 entities** in total: 3 bodies, 2 prismatic joints, 3 linear spring-dampers, and 1 gravity force entity.

### Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Equilibrium Pos $x_{\text{eq}}$ (m) | Initial Offset $u(0)$ (m) | Initial Velocity | Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | `1.0` | `[1.0, 1.0, 1.0]` | `[0, 0, 0]` | — | — | $\mathbf{0}$ | `meshes/linear_rail_2m.glb` |
| `mass1` | No | `1.5` | `[1.0, 1.0, 0.04]` | `[-0.35, 0, 0]` | `-0.45` | `+0.10` | $\mathbf{0}$ | `meshes/linear_carriage.glb` |
| `mass2` | No | `1.5` | `[1.0, 1.0, 0.04]` | `[0.45, 0, 0]` | `+0.45` | `0.00` | $\mathbf{0}$ | `meshes/linear_carriage.glb` |

*(All three bodies start at $\phi = 0^\circ$, $q = [1, 0, 0, 0]$, with `gravity = true`.)*

### Joints

| Name | Type | Body $i$ | Body $j$ | Local $\mathbf{p}_i$ (m) | Local $\mathbf{q}_i$ (m) | Local $\mathbf{p}_j$ (m) | Local $\mathbf{q}_j$ (m) | Equations Removed |
|---|---|---|---|---|---|---|---|---|
| `guide_1` | `prismatic` | `ground` | `mass1` | `[-1.35, 0, 0]` | `[-0.35, 0, 0]` | `[0, 0, 0]` | `[1, 0, 0]` | 2 ($y = 0$, $\phi = 0$) |
| `guide_2` | `prismatic` | `ground` | `mass2` | `[-0.55, 0, 0]` | `[0.45, 0, 0]` | `[0, 0, 0]` | `[1, 0, 0]` | 2 ($y = 0$, $\phi = 0$) |

### Linear Spring-Dampers

| Name | Body $i$ | Body $j$ | Local $\mathbf{p}_i$ (m) | Local $\mathbf{p}_j$ (m) | Stiffness $k$ (N/m) | Damping $c$ (N·s/m) | Free Length $l_0$ (m) | Initial Length $l(0)$ (m) | Initial Extension $\Delta l(0)$ (m) |
|---|---|---|---|---|---|---|---|---|---|
| `spring_left` | `ground` | `mass1` | `[-0.95, 0, 0]` | `[0, 0, 0]` | `45.0` | `0.08` | `0.50` | `0.60` | `+0.10` (tension) |
| `spring_coupling` | `mass1` | `mass2` | `[0, 0, 0]` | `[0, 0, 0]` | `30.0` | `0.05` | `0.90` | `0.80` | `-0.10` (compression) |
| `spring_right` | `ground` | `mass2` | `[0.95, 0, 0]` | `[0, 0, 0]` | `45.0` | `0.08` | `0.50` | `0.50` | `0.00` (unstretched) |

*(All three spring-dampers have `actuator_force = 0` and `enabled = true`.)*

### Force Elements

| Name | Type | Parameters |
|---|---|---|
| `gravity` | `gravity` | `enabled = true`, `acceleration = [0, -9.81, 0] m/s²` *(reacted vertically by `guide_1` and `guide_2`)* |

### DOF Accounting (`sim.validate`)

- **Generalized coordinates:** 3 planar bodies $\times$ 3 coordinates $(x, y, \phi) = 9$.
- **Constraint equations:** 3 ground constraints + 4 from 2 prismatic joints (`guide_1`, `guide_2`) + 0 drivers $= 7$.
- **Degrees of freedom:** $9 - 7 = \mathbf{2\text{ DOF}}$ (horizontal displacements $x_1, x_2$).
- **Initial residuals:** `initial_constraint_error = 0`, `initial_velocity_error = 0` (`valid = true`, 0 errors, 0 warnings).

---

## 3. Diagram, Signal Pipeline & Analysis Configuration

This example uses **0 signal blocks**, **0 user parameters**, and **0 diagram groups**. Its analysis setup lives in `editor.plots` and `editor.spectrum`.

### Saved Plot 1 — `"Coupled Mass Displacements"`

- **X-Axis:** `time`
- **Display Options:** `grid = true`, `equal = false`, `log_x = false`, `log_y = false`, `hold = false`, `fit = true`

| Curve # | Label | Signal | Color |
|---|---|---|---|
| 1 | `Mass 1 x (m)` | `mass1.position.x` | `#4da3ff` |
| 2 | `Mass 2 x (m)` | `mass2.position.x` | `#ff9e4a` |

### Saved FFT Spectrum Configuration (`editor.spectrum`)

| Setting | Value | Purpose |
|---|---|---|
| `signal` | `mass1.position.x` | Analyzes horizontal displacement of carriage 1 |
| `expression` | `""` *(empty)* | Uses direct recorded channel (not a derived formula) |
| `window` | `hann` | Hann tapering window (coherent gain $= 0.5$) suppressing spectral leakage |
| `remove_mean` | `true` | Subtracts the $-0.4492\,\text{m}$ mean offset before FFT so DC does not obscure the low-frequency modal peaks |
| `from` / `to` | `0.0` / `0.0` | `to <= from` instructs `msim-gui` to transform the entire recording ($[0, 5.0]\,\text{s}$, $N = 1001$ samples) |
| `log_x` / `log_y` | `false` / `false` | Linear frequency (Hz) and linear single-sided amplitude (m) axes |

### Analysis Pipeline Overview

```mermaid
flowchart LR
    SIM["2-DOF Coupled Oscillator (dt=0.005 s, T=5.0 s, N=1001)"]
    REC["Recorded Signals (104 channels)"]
    P1["Plot 1: Coupled Mass Displacements (mass1.x, mass2.x vs time)"]
    DC["Remove Mean (-0.4492 m)"]
    WIN["Hann Window (coherent gain = 0.5)"]
    FFT["Single-Sided FFT (fs=200 Hz, df=0.1998 Hz)"]
    SPEC["Spectrum Panel (Peaks: 0.7992 Hz & 1.3986 Hz)"]

    SIM --> REC
    REC --> P1
    REC -- "mass1.position.x" --> DC
    DC --> WIN
    WIN --> FFT
    FFT --> SPEC
```

---

## 4. Governing Equations & Analytical Verification

### Static Equilibrium & Initial Modal Decomposition

The distance between the left and right rail anchors is $0.95 - (-0.95) = 1.90\,\text{m}$, which equals the exact sum of the three free lengths: $l_{0,\text{left}} + l_{0,\text{coupling}} + l_{0,\text{right}} = 0.50 + 0.90 + 0.50 = 1.90\,\text{m}$. Therefore all three springs are simultaneously stress-free at:

$$
x_{1,\text{eq}} = -0.45\,\text{m}, \qquad x_{2,\text{eq}} = +0.45\,\text{m}
$$

Defining displacements from equilibrium $u_1 = x_1 - x_{1,\text{eq}}$ and $u_2 = x_2 - x_{2,\text{eq}}$, the initial state is $u_1(0) = +0.10\,\text{m}$, $u_2(0) = 0\,\text{m}$, $\dot{u}_1(0) = \dot{u}_2(0) = 0$. Initial elastic energy is:

$$
V_e(0) = \frac{1}{2} k (0.10)^2 + \frac{1}{2} k_c (-0.10)^2 + 0 = \frac{1}{2}(45)(0.01) + \frac{1}{2}(30)(0.01) = 0.225 + 0.150 = 0.375\,\text{J}
$$

which matches the verified `analysis.energy` starting value (`Elastic: 0.375 J`) identically!

### Equations of Motion & Exact Normal-Mode Frequencies

With $m_1 = m_2 = m = 1.5\,\text{kg}$, $k = 45\,\text{N/m}$, $k_c = 30\,\text{N/m}$, $c = 0.08\,\text{N}\cdot\text{s/m}$, and $c_c = 0.05\,\text{N}\cdot\text{s/m}$, Newton's second law along the horizontal rail gives:

$$
\begin{bmatrix} m & 0 \\ 0 & m \end{bmatrix} \begin{bmatrix} \ddot{u}_1 \\ \ddot{u}_2 \end{bmatrix}
+ \begin{bmatrix} c + c_c & -c_c \\ -c_c & c + c_c \end{bmatrix} \begin{bmatrix} \dot{u}_1 \\ \dot{u}_2 \end{bmatrix}
+ \begin{bmatrix} k + k_c & -k_c \\ -k_c & k + k_c \end{bmatrix} \begin{bmatrix} u_1 \\ u_2 \end{bmatrix}
= \begin{bmatrix} 0 \\ 0 \end{bmatrix}
$$

Because both $\mathbf{M}$ and $\mathbf{K}$ (and $\mathbf{C}$) are symmetric $2 \times 2$ Toeplitz matrices, they are simultaneously diagonalized by the symmetric and antisymmetric mode shapes $\boldsymbol{\psi}_1 = [1, 1]^T$ and $\boldsymbol{\psi}_2 = [1, -1]^T$:

1. **Mode 1 — In-Phase (Symmetric) Mode, $\boldsymbol{\psi}_1 = [1, 1]^T$:**
   Both carriages move together ($u_1 = u_2$), leaving `spring_coupling` at constant length so only the outer springs $k$ restore the motion:

$$
\omega_1 = \sqrt{\frac{k}{m}} = \sqrt{\frac{45}{1.5}} = \sqrt{30} \approx 5.4772\,\text{rad/s} \implies f_1 = \frac{\omega_1}{2\pi} \approx \mathbf{0.8717\,\text{Hz}}
$$

$$
\zeta_1 = \frac{c}{2\sqrt{k m}} = \frac{0.08}{2\sqrt{67.5}} \approx 0.00487 \implies f_{d,1} = f_1\sqrt{1 - \zeta_1^2} \approx 0.8717\,\text{Hz}
$$

2. **Mode 2 — Out-of-Phase (Antisymmetric) Mode, $\boldsymbol{\psi}_2 = [1, -1]^T$:**
   The carriages move oppositely ($u_2 = -u_1$), stretching and compressing `spring_coupling` by $2 u_1$ so the effective stiffness per mass is $k + 2 k_c = 45 + 60 = 105\,\text{N/m}$:

$$
\omega_2 = \sqrt{\frac{k + 2 k_c}{m}} = \sqrt{\frac{105}{1.5}} = \sqrt{70} \approx 8.3666\,\text{rad/s} \implies f_2 = \frac{\omega_2}{2\pi} \approx \mathbf{1.3316\,\text{Hz}}
$$

$$
\zeta_2 = \frac{c + 2 c_c}{2\sqrt{(k + 2 k_c) m}} = \frac{0.18}{2\sqrt{157.5}} \approx 0.00717 \implies f_{d,2} = f_2\sqrt{1 - \zeta_2^2} \approx 1.3316\,\text{Hz}
$$

Decomposing the initial displacement into these two modes shows equal $0.05\,\text{m}$ excitation of both modes:

$$
\begin{bmatrix} u_1(0) \\ u_2(0) \end{bmatrix} = \begin{bmatrix} 0.10 \\ 0 \end{bmatrix} = 0.05 \begin{bmatrix} 1 \\ 1 \end{bmatrix} + 0.05 \begin{bmatrix} 1 \\ -1 \end{bmatrix}
$$

### Comparing Analytical Frequencies to the Verified Hann FFT Peaks

With $N = 1001$ samples at sampling frequency $f_s = 1/\Delta t = 200\,\text{Hz}$, the discrete Fourier transform (DFT) places frequency bins on a uniform grid spaced by:

$$
\Delta f = \frac{f_s}{N} = \frac{200}{1001} = 0.1998\,\text{Hz}
$$

| Normal Mode | Exact Analytical $f_d$ | Fractional Bin $f_d / \Delta f$ | Nearest DFT Bin $k$ | Verified FFT Peak $k\,\Delta f$ | Bin Quantization Offset | Verified Hann Peak Amp |
|---|---|---|---|---|---|---|
| **Mode 1 (In-Phase)** | `0.8717 Hz` | `4.363` | **Bin 4** | **`0.7992 Hz`** | `-0.0725 Hz` ($<\Delta f/2$) | `0.0422 m` |
| **Mode 2 (Out-of-Phase)** | `1.3316 Hz` | `6.665` | **Bin 7** | **`1.3986 Hz`** | `+0.0670 Hz` ($<\Delta f/2$) | `0.0395 m` |

> [!TIP]
> **Why do the FFT peaks land at `0.7992 Hz` and `1.3986 Hz` instead of `0.8717 Hz` and `1.3316 Hz`?**
> This is the classic **picket-fence effect** of finite-length DFTs! Over $T = 5.0\,\text{s}$, the discrete bin spacing is $\Delta f \approx 0.20\,\text{Hz}$, so any true tone falls within $\pm \Delta f/2 \approx \pm 0.10\,\text{Hz}$ of its nearest bin (`4 * 0.1998 = 0.7992 Hz` and `7 * 0.1998 = 1.3986 Hz`). Both off-bin scalloping and light viscous decay over the $5\,\text{s}$ window also explain why the Hann-windowed peak amplitudes (`0.0422 m` and `0.0395 m`) sit just below the initial $0.050\,\text{m}$ modal amplitudes (with Mode 2 slightly lower than Mode 1 because $\zeta_2 > \zeta_1$). See **Experiment 1** below to sharpen $\Delta f$ fourfold!

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the example:** Choose **File > Examples > Diagrams & Analysis > FFT Spectrum Analysis** (`assets/examples/diagrams/fft_spectrum_analysis.msim`).
2. **Inspect the plant in the 3D Viewport:** Observe the two carriages (`mass1` in blue, `mass2` in amber) mounted on the $2\,\text{m}$ rail with `mass1` noticeably offset toward the center (`spring_left` stretched, `spring_coupling` compressed).
3. **Run the simulation (`F5`):**
   - Watch the carriages trade oscillatory energy back and forth over the $5.0\,\text{s}$ run as the two normal modes beat in and out of phase.
   - In **Plot 1** (`Coupled Mass Displacements`), notice `mass1.position.x` oscillating around `-0.45 m` and `mass2.position.x` oscillating around `+0.45 m` with modulated envelopes.
4. **Inspect the Spectrum tab:**
   - Click the **Spectrum** tab in the bottom dock. It is preconfigured for `mass1.position.x`, `window = hann`, and **Remove DC mean** checked.
   - Read the header diagnostics (`samples = 1001`, `resolution = 0.1998 Hz`, `coherent_gain = 0.5`) and zoom the frequency axis to `[0, 3] Hz` to clearly inspect the two twin peaks at **`0.7992 Hz`** (amplitude `0.0422 m`) and **`1.3986 Hz`** (amplitude `0.0395 m`).
5. **Verify modal decomposition directly in Spectrum using `{signal}` expressions:**
   - In the **Spectrum** panel's expression input, enter `{mass1.position.x} + {mass2.position.x}` to isolate the **symmetric mode**—watch the `1.3986 Hz` peak completely vanish, leaving only the `0.7992 Hz` peak!
   - Then enter `{mass1.position.x} - {mass2.position.x}` to isolate the **antisymmetric mode**—the `0.7992 Hz` peak vanishes and only `1.3986 Hz` remains!

---

## 6. Verified Simulation Results

Verified via headless execution (`msim-editor --headless`):

- **Execution:** `state = finished`, `1000 / 1000` steps (`final_time = 5.0 s`), `1001` samples, `0` invalid samples, `104` recorded signals, `0` errors/warnings.
- **Constraint accuracy (final step):** Max position residual $= 2.0583 \times 10^{-19}$, max velocity residual $= 1.0300 \times 10^{-18}$.
- **Energy balance (`analysis.energy`):**
  - Kinetic energy: $0 \to 0.1522\,\text{J}$
  - Potential energy: $0 \to 0.0018\,\text{J}$
  - Elastic energy: $0.3750 \to 0.0770\,\text{J}$
  - Total mechanical energy: $0.3750 \to 0.2311\,\text{J}$
  - Dissipated energy (linear dampers): $0 \to 0.1439\,\text{J}$
  - External work: $0 \to -2.9695 \times 10^{-17}\,\text{J}$
  - **Energy balance drift:** **`1.1937e-06 J`** ($0.2311 + 0.1439 = 0.3750\,\text{J}$ conserved to 6 significant figures!).
- **FFT verification (`analysis.fft`):** `samples = 1001`, `resolution = 0.1998 Hz`, `window = hann`, `coherent_gain = 0.5`; detected peaks:
  - Peak 1: **`f = 0.7992 Hz`** (`amp = 0.0422`, `bin = 4`)
  - Peak 2: **`f = 1.3986 Hz`** (`amp = 0.0395`, `bin = 7`)

### Key Recorded Signals

| Signal | Unit | Start ($t=0$) | End ($t=5\,\text{s}$) | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `mass1.position.x` | m | `-0.3500` | `-0.4975` | `-0.5302` | `-0.3500` | `-0.4492` | `0.4515` |
| `mass1.velocity.x` | m/s | `0.0000` | `0.0742` | `-0.6533` | `0.6179` | `-0.0294` | `0.3214` |
| `mass2.position.x` | m | `0.4500` | `0.4435` | `0.3690` | `0.5450` | `0.4522` | `0.4543` |
| `mass2.velocity.x` | m/s | `0.0000` | `-0.4444` | `-0.6059` | `0.6428` | `-0.0015` | `0.3055` |
| `spring_left.spring_damper.length` | m | `0.6000` | `0.4525` | `0.4198` | `0.6000` | `0.5008` | `0.5030` |
| `spring_left.spring_damper.force` | N | `-4.5000` | `2.1330` | `-4.5000` | `3.6085` | `-0.0350` | `2.0791` |
| `spring_coupling.spring_damper.length` | m | `0.8000` | `0.9410` | `0.8000` | `0.9978` | `0.9014` | `0.9035` |
| `spring_coupling.spring_damper.force` | N | `3.0000` | `-1.2046` | `-2.9333` | `3.0000` | `-0.0435` | `1.8473` |
| `spring_right.spring_damper.length` | m | `0.5000` | `0.5065` | `0.4050` | `0.5810` | `0.4978` | `0.4997` |
| `spring_right.spring_damper.force` | N | `0.0000` | `-0.3287` | `-3.6437` | `4.2761` | `0.1003` | `1.9622` |

---

## 7. Experiments to Try

1. **Refine Frequency Resolution to Match Exact Eigenfrequencies:** Open **Model > Solver** and increase `end_time` from `5.0 s` to `20.0 s` (`4000` steps). Re-run (`F5`) and inspect **Spectrum**: the DFT bin width drops from `0.1998 Hz` to `0.0500 Hz`, snapping the two peaks right onto **`0.85–0.90 Hz`** and **`1.35 Hz`** (and at `end_time = 40 s`, $\Delta f = 0.025\,\text{Hz}$, resolving `0.875 Hz` and `1.325 Hz` within $0.007\,\text{Hz}$ of theory!).
2. **Compare All 5 FFT Window Functions & Mean Removal:** Without re-running, switch the **Spectrum** window dropdown among `rectangular`, `hann`, `hamming`, `blackman`, and `flat_top` (and toggle **Log Y** on) to inspect the classic trade-off between main-lobe width and sidelobe leakage. Then uncheck **Remove DC mean** to see the giant $0.45\,\text{m}$ DC spike appear at $0\,\text{Hz}$ and leak into adjacent bins.
3. **Excite Pure Individual Normal Modes:** Change `mass2`'s initial X position from `0.45` to `0.55` (so both `mass1` and `mass2` start displaced $+0.10\,\text{m}$ in the same direction) and re-run—`spring_coupling` stays inert and only the symmetric mode ($\approx 0.87\,\text{Hz}$) appears in the FFT! Then change `mass2` to `0.35` (displaced $-0.10\,\text{m}$, opposite `mass1`) and verify that only the antisymmetric mode ($\approx 1.33\,\text{Hz}$) is excited.

---

**Related Documentation:**
- [Simulation, Playback, Plots, FFT Spectrum & Matrices](../../simulation-and-analysis.md)
- [Node Diagram, Signal Blocks, Vectors & Closed-Loop Control](../../diagram-and-blocks.md)
- Previous example: [Phase Portrait & Saved Plots](phase_portrait_and_plots.md)
- Next example: [Sensors, Trails & Pose States](sensors_trails_and_states.md)
