# Lecture 2: Planar Holonomic & Driving Constraints (2D)

> **Learning Objectives**
>
> By the end of this lecture, you will be able to:
> 1. Differentiate a general holonomic constraint $\mathbf{C}(\mathbf{q}, t) = \mathbf{0}$ to obtain the velocity equation $\mathbf{C}_{\mathbf{q}}\dot{\mathbf{q}} = -\mathbf{C}_t$ and the acceleration equation $\mathbf{C}_{\mathbf{q}}\ddot{\mathbf{q}} = \boldsymbol{\gamma}$.
> 2. Apply the planar Grübler–Kutzbach mobility formula and recognize when a mechanism is kinematically driven ($M = 0$), dynamic ($M > 0$), or redundantly constrained.
> 3. Derive $\mathbf{C}$, $\mathbf{C}_{\mathbf{q}}$, $\mathbf{C}_t$, $\mathbf{C}_{tt}$, and $\boldsymbol{\gamma}$ from first principles for every 2D joint and driver in `msim::planar` (`fixed`, `revolute`, `prismatic`, and `X/Y/RzDriverJoint`).
> 4. Assemble the complete $12\times 12$ constraint Jacobian and acceleration right-hand side for a planar slider-crank mechanism and inspect its block sparsity.

---

## 1. The Holonomic Constraint Formalism

In Cartesian maximal coordinates, a planar system of $n_b$ rigid bodies has $B = 3n_b$ generalized coordinates $\mathbf{q} \in \mathbb{R}^{3n_b}$. Mechanical joints and motion actuators restrict the allowable motion by imposing $J$ scalar **holonomic constraint equations** (algebraic relations among positions and possibly time):

$$
\mathbf{C}(\mathbf{q}, t) = \begin{bmatrix} C_1(\mathbf{q}, t) \\ C_2(\mathbf{q}, t) \\ \vdots \\ C_J(\mathbf{q}, t) \end{bmatrix} = \mathbf{0}
$$

- A constraint that has no explicit time dependence ($\mathbf{C} = \mathbf{C}(\mathbf{q})$, $\partial\mathbf{C}/\partial t = \mathbf{0}$) is called **scleronomic** (all physical joints: fixed, revolute, prismatic).
- A constraint that depends explicitly on time ($\partial\mathbf{C}/\partial t \neq \mathbf{0}$) is called **rheonomic** (kinematic drivers prescribing a coordinate trajectory $F(t)$).

### 1.1 Velocity and Acceleration Constraint Equations

Because $\mathbf{C}(\mathbf{q}(t), t) = \mathbf{0}$ must hold identically for all time $t$, its first and second total time derivatives must also vanish identically.

**First time derivative (Velocity constraint):** Applying the chain rule gives:

$$
\dot{\mathbf{C}}(\mathbf{q}, \dot{\mathbf{q}}, t) = \frac{d}{dt}\mathbf{C}(\mathbf{q}, t) = \mathbf{C}_{\mathbf{q}}(\mathbf{q}, t)\dot{\mathbf{q}} + \mathbf{C}_t(\mathbf{q}, t) = \mathbf{0}
$$

where the $J \times B$ **constraint Jacobian matrix** $\mathbf{C}_{\mathbf{q}}$ has $(r, c)$ entry $\partial C_r / \partial q_c$, and $\mathbf{C}_t = \partial\mathbf{C}/\partial t \in \mathbb{R}^J$ is the explicit partial time derivative. Moving $\mathbf{C}_t$ to the right-hand side produces a **linear** algebraic system in the generalized velocities $\dot{\mathbf{q}}$:

$$
\mathbf{C}_{\mathbf{q}}\dot{\mathbf{q}} = -\mathbf{C}_t \equiv \boldsymbol{\nu}
$$

**Second time derivative (Acceleration constraint):** Differentiating $\mathbf{C}_{\mathbf{q}}\dot{\mathbf{q}} + \mathbf{C}_t = \mathbf{0}$ with respect to time once more yields:

$$
\ddot{\mathbf{C}} = \mathbf{C}_{\mathbf{q}}\ddot{\mathbf{q}} + \left(\mathbf{C}_{\mathbf{q}}\dot{\mathbf{q}}\right)_{\mathbf{q}}\dot{\mathbf{q}} + 2\mathbf{C}_{\mathbf{q}t}\dot{\mathbf{q}} + \mathbf{C}_{tt} = \mathbf{0}
$$

Moving all velocity-dependent and explicit-time terms to the right-hand side produces a **linear** algebraic system in the generalized accelerations $\ddot{\mathbf{q}}$ with the *exact same* coefficient matrix $\mathbf{C}_{\mathbf{q}}$:

$$
\mathbf{C}_{\mathbf{q}}\ddot{\mathbf{q}} = \boldsymbol{\gamma} \equiv -\left(\mathbf{C}_{\mathbf{q}}\dot{\mathbf{q}}\right)_{\mathbf{q}}\dot{\mathbf{q}} - 2\mathbf{C}_{\mathbf{q}t}\dot{\mathbf{q}} - \mathbf{C}_{tt}
$$

> **Practical Derivation Trick:** Never try to form the 3rd-order tensor $(\mathbf{C}_{\mathbf{q}}\dot{\mathbf{q}})_{\mathbf{q}}$ directly! Instead, differentiate each scalar constraint equation $C_r(\mathbf{q}, t) = 0$ directly twice with respect to time using the point kinematics from Lecture 1. Collect all terms linear in $\ddot{\mathbf{q}}$ on the left-hand side — their coefficients automatically give row $r$ of $\mathbf{C}_{\mathbf{q}}$ — and move every remaining term (quadratic in $\dot{\mathbf{q}}$ or explicit in $t$) to the right-hand side to obtain $\gamma_r$ directly!

### 1.2 Grübler–Kutzbach Mobility Formula (Planar)

If all $J$ constraint equations are independent ($\operatorname{rank}(\mathbf{C}_{\mathbf{q}}) = J$), the number of independent **degrees of freedom (DOF)** or **mobility** $M$ of the planar mechanism is:

$$
M = B - J = 3 n_b - J
$$

Because ground is modeled as an ordinary body (`ID = 0`) restrained by a 3-equation `fixed` joint, separating ground out gives the classical Grübler–Kutzbach formula with $n_{\text{moving}} = n_b - 1$ moving bodies and $J_{\text{internal}} = J - 3$:

$$
M = 3(n_b - 1) - J_{\text{internal}}
$$

Three regimes govern how `msim-core` analyzes the model:

- **$M > 0$ ($J < B$):** Under-constrained mechanical system — requires **dynamic analysis** (`SetSolver(true)`, Lectures 5–6).
- **$M = 0$ ($J = B$, $\det\mathbf{C}_{\mathbf{q}} \neq 0$):** Kinematically driven mechanism — solvable by **kinematic analysis** (`SetSolver(false)`, Lecture 4) *or* by dynamic analysis (which recovers the same motion while simultaneously computing driver effort torques).
- **$M < 0$ ($J > B$) or $\operatorname{rank}(\mathbf{C}_{\mathbf{q}}) < J$:** Over-constrained or singular configuration — redundant constraints make $\mathbf{C}_{\mathbf{q}}$ row-rank deficient (causing LU/Cholesky to report a singular matrix unless eliminated).

### 1.3 `msim::planar` Assembly Convention

Every 2D joint inherits from `msim::planar::JointData<T>` (`msim-core/include/msim/2D/jointdata2d.h`) and assigns a captureless lambda to its function pointer `CalcMatrices(SysData, ISData, JointInfo)`. During assembly, `ISData.dex` starts at `0`, and each joint writes exclusively into rows `[dex, dex + jointdof - 1]` and exclusively into the column blocks of `Bodyi` (columns `3*i .. 3*i + 2`) and `Bodyj` (columns `3*j .. 3*j + 2`), advancing `dex += jointdof`. Because `InitializeSpaceData` zero-initializes `Cq`, `Ct`, and `Ctt`, unwritten entries remain `+0.0` throughout the simulation — an invariant relied upon by both the sparse Schur solver and the unit test suite (`test_invariants`).

---

## 2. Exact Derivations of Every 2D Joint & Driver

### 2.1 Ground / Fixed Joint — `msim::planar::fixed<T>`

**Source:** `msim-core/include/msim/2D/constraints/fixed2d.h` | **Rows (`jointdof`):** $3$ | **DOF Removed:** $3$

A fixed joint locks body $i$ completely to its initial defined pose $(\mathbf{R}_{i,0}, \phi_{i,0}) = (\texttt{Bodies[i].Position}, \texttt{Bodies[i].RZRotation})$:

$$
\mathbf{C}^{\text{fix}}(\mathbf{q}_i) = \begin{bmatrix} x_i - x_{i,0} \\ y_i - y_{i,0} \\ \phi_i - \phi_{i,0} \end{bmatrix} = \mathbf{0}
$$

Differentiating once and twice with respect to time gives $\dot{\mathbf{q}}_i = \mathbf{0}$ and $\ddot{\mathbf{q}}_i = \mathbf{0}$, so:

$$
\mathbf{C}_{\mathbf{q}_i}^{\text{fix}} = \mathbf{I}_3 = \begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \\ 0 & 0 & 1 \end{bmatrix}, \qquad
\mathbf{C}_t^{\text{fix}} = \mathbf{0}, \qquad
\mathbf{C}_{tt}^{\text{fix}} = \mathbf{0}, \qquad
\boldsymbol{\gamma}^{\text{fix}} = \mathbf{0}
$$

> **Theory-to-Code Mapping:** Notice that `fixed<T>` holds the body at its **initial pose** $(\mathbf{R}_{i,0}, \phi_{i,0})$ rather than forcing it to the global origin $(0, 0, 0)$ (fixed in C7). Furthermore, at `SimBegin()`, if body $i$ is held by `planar::fixed<double>` and starts with zero velocity (`Velocity == (0,0)` and `RZVelocity == 0`), **C12 fixed-body elimination** (`recordFreeSystem`) removes body $i$'s 3 columns and its fixed joint's 3 rows from all linear solves, guaranteeing bit-constant pose (`+0.0` drift) while `EvaluateResults()` recovers its exact ground reaction forces from static equilibrium!

---

### 2.2 Revolute (Pin) Joint — `msim::planar::revolute<T>`

**Source:** `msim-core/include/msim/2D/constraints/revolute2d.h` | **Rows (`jointdof`):** $2$ | **DOF Removed:** $2$ (leaves 1 relative rotation)

A planar revolute joint forces point $P_i$ (at local coordinates $\mathbf{P}_i = \mathbf{s}'_i$ on body $i$) to remain permanently coincident with point $P_j$ (at local coordinates $\mathbf{P}_j = \mathbf{s}'_j$ on body $j$).

#### Position Constraint $\mathbf{C}$

Equating the global positions $\mathbf{r}_i^P = \mathbf{r}_j^P$ from Lecture 1 gives two scalar equations:

$$
\mathbf{C}^{\text{rev}}(\mathbf{q}_i, \mathbf{q}_j) = \mathbf{R}_i + \mathbf{A}_i \mathbf{P}_i - \mathbf{R}_j - \mathbf{A}_j \mathbf{P}_j = \mathbf{0}
$$

#### Velocity Constraint & Jacobian $\mathbf{C}_{\mathbf{q}}$

Differentiating once using $\dot{\mathbf{A}}_k = \dot{\phi}_k \mathbf{B}_k$:

$$
\dot{\mathbf{C}}^{\text{rev}} = \dot{\mathbf{R}}_i + \dot{\phi}_i \mathbf{B}_i \mathbf{P}_i - \dot{\mathbf{R}}_j - \dot{\phi}_j \mathbf{B}_j \mathbf{P}_j = \mathbf{0}
$$

Collecting coefficients of $[\dot{\mathbf{R}}_i^T, \dot{\phi}_i \mid \dot{\mathbf{R}}_j^T, \dot{\phi}_j]^T$ immediately gives the $2\times 3$ Jacobian blocks:

$$
\mathbf{C}_{\mathbf{q}_i}^{\text{rev}} = \begin{bmatrix} \mathbf{I}_2 & \mathbf{B}_i \mathbf{P}_i \end{bmatrix}, \qquad
\mathbf{C}_{\mathbf{q}_j}^{\text{rev}} = \begin{bmatrix} -\mathbf{I}_2 & -\mathbf{B}_j \mathbf{P}_j \end{bmatrix}
$$

and $\mathbf{C}_t^{\text{rev}} = \mathbf{0}$, $\mathbf{C}_{tt}^{\text{rev}} = \mathbf{0}$.

#### Acceleration Constraint & Right-Hand Side $\boldsymbol{\gamma}$

Differentiating once more using $\ddot{\mathbf{A}}_k = \ddot{\phi}_k \mathbf{B}_k - \dot{\phi}_k^2 \mathbf{A}_k$:

$$
\ddot{\mathbf{C}}^{\text{rev}} = \ddot{\mathbf{R}}_i + \ddot{\phi}_i \mathbf{B}_i \mathbf{P}_i - \dot{\phi}_i^2 \mathbf{A}_i \mathbf{P}_i - \ddot{\mathbf{R}}_j - \ddot{\phi}_j \mathbf{B}_j \mathbf{P}_j + \dot{\phi}_j^2 \mathbf{A}_j \mathbf{P}_j = \mathbf{0}
$$

Moving the centripetal terms to the right-hand side yields:

$$
\mathbf{C}_{\mathbf{q}_i}^{\text{rev}}\ddot{\mathbf{q}}_i + \mathbf{C}_{\mathbf{q}_j}^{\text{rev}}\ddot{\mathbf{q}}_j = \boldsymbol{\gamma}^{\text{rev}} = \dot{\phi}_i^2 \mathbf{A}_i \mathbf{P}_i - \dot{\phi}_j^2 \mathbf{A}_j \mathbf{P}_j
$$

> **Theory-to-Code Mapping (`revolute2d.h`):** The lambda precomputes `AiPi = Ai * JointInfo.Pi` and `AjPj = Aj * JointInfo.Pj` once, reusing them in both `C` (`Ri + AiPi - Rj - AjPj`) and `Qd` (`AiPi * wi * wi - AjPj * wj * wj`). Notice the reaction force sign: because $-\mathbf{C}_{\mathbf{q}}^T\boldsymbol{\lambda}$ applies $-\boldsymbol{\lambda}$ to body $i$ and $+\boldsymbol{\lambda}$ to body $j$, the multiplier vector $\boldsymbol{\lambda} \in \mathbb{R}^2$ equals the world-frame pin force exerted **by body $i$ onto body $j$**, accompanied by reaction torques $-(\mathbf{B}_i\mathbf{P}_i)^T\boldsymbol{\lambda} = -(\mathbf{A}_i\mathbf{P}_i \times \boldsymbol{\lambda})_z$ on body $i$ and $+(\mathbf{A}_j\mathbf{P}_j \times \boldsymbol{\lambda})_z$ on body $j$!

---

### 2.3 Prismatic (Translational / Slider) Joint — `msim::planar::prismatic<T>`

**Source:** `msim-core/include/msim/2D/constraints/prismatic2d.h` | **Rows (`jointdof`):** $2$ | **DOF Removed:** $2$ (leaves 1 relative translation)

A planar prismatic joint restricts body $j$ to slide without rotating along a straight guide axis fixed in body $i$. The guide line on body $i$ passes through two distinct local points $\mathbf{P}_i$ and $\mathbf{Q}_i$, defining the slide direction $\mathbf{Q}_i - \mathbf{P}_i$. A local point $\mathbf{P}_j$ on body $j$ must remain on that line, and the relative angle $\phi_i - \phi_j$ must stay locked to its initial difference $\theta_i - \theta_j = \texttt{Bodies[i].RZRotation} - \texttt{Bodies[j].RZRotation}$.

#### Constructing the Guide-Line Normal

Rotate the local guide direction $\mathbf{Q}_i - \mathbf{P}_i$ by $+90^\circ$ in body $i$'s local frame to obtain a constant body-fixed normal vector $\mathbf{h}_i$, then map it to the global frame:

$$
\mathbf{h}_i = \mathbf{A}(90^\circ)(\mathbf{Q}_i - \mathbf{P}_i), \qquad
\mathbf{H}_i = \mathbf{A}_i \mathbf{h}_i
$$

Define the global point-to-point connecting vector from $P_j$ to $P_i$:

$$
\mathbf{R}_{ij} = \mathbf{R}_i + \mathbf{A}_i \mathbf{P}_i - \mathbf{R}_j - \mathbf{A}_j \mathbf{P}_j
$$

#### Position Constraints $\mathbf{C}$

Point $P_j$ lies on the guide line through $P_i$ and $Q_i$ if and only if the connecting vector is orthogonal to the guide normal $\mathbf{H}_i$. Together with the relative angle lock, the two scalar constraints are:

$$
C_1^{\text{pris}} = \mathbf{H}_i^T \left(\mathbf{R}_i + \mathbf{A}_i \mathbf{Q}_i - \mathbf{R}_j - \mathbf{A}_j \mathbf{P}_j\right) = 0
$$

$$
C_2^{\text{pris}} = \phi_i - \phi_j - (\theta_i - \theta_j) = 0
$$

*(Note: when $\mathbf{h}_i$ is an exact $90^\circ$ rotation of $\mathbf{Q}_i - \mathbf{P}_i$, we have $\mathbf{H}_i^T\mathbf{A}_i(\mathbf{Q}_i - \mathbf{P}_i) = \mathbf{h}_i^T(\mathbf{Q}_i - \mathbf{P}_i) = 0$, so $C_1^{\text{pris}} = \mathbf{H}_i^T \mathbf{R}_{ij}$ identically!)*

#### Step-by-Step Velocity & Jacobian Derivation

Row 2 differentiates trivially to $\dot{\phi}_i - \dot{\phi}_j = 0$, giving $[0, 0, 1 \mid 0, 0, -1]$.

For Row 1, note that $\mathbf{R}_i + \mathbf{A}_i\mathbf{Q}_i - \mathbf{R}_j - \mathbf{A}_j\mathbf{P}_j = \mathbf{R}_{ij} + \mathbf{A}_i(\mathbf{Q}_i - \mathbf{P}_i)$, whose dot product with $\mathbf{H}_i = \mathbf{A}_i\mathbf{h}_i$ differs from $\mathbf{H}_i^T\mathbf{R}_{ij}$ by the **constant** $\mathbf{h}_i^T(\mathbf{Q}_i - \mathbf{P}_i)$ (whose time derivative is identically zero regardless of the angle used to construct $\mathbf{h}_i$!). Differentiating $C_1^{\text{pris}} = \mathbf{H}_i^T \mathbf{R}_{ij} + \text{const}$ by the product rule:

$$
\dot{C}_1^{\text{pris}} = \dot{\mathbf{H}}_i^T \mathbf{R}_{ij} + \mathbf{H}_i^T \dot{\mathbf{R}}_{ij} = 0
$$

Substitute $\dot{\mathbf{H}}_i = \dot{\phi}_i \mathbf{B}_i \mathbf{h}_i$ and $\dot{\mathbf{R}}_{ij} = \dot{\mathbf{R}}_i + \dot{\phi}_i \mathbf{B}_i \mathbf{P}_i - \dot{\mathbf{R}}_j - \dot{\phi}_j \mathbf{B}_j \mathbf{P}_j$:

$$
\dot{C}_1^{\text{pris}} = \mathbf{H}_i^T \dot{\mathbf{R}}_i + \left(\mathbf{R}_{ij}^T \mathbf{B}_i \mathbf{h}_i + \mathbf{H}_i^T \mathbf{B}_i \mathbf{P}_i\right)\dot{\phi}_i - \mathbf{H}_i^T \dot{\mathbf{R}}_j - \left(\mathbf{H}_i^T \mathbf{B}_j \mathbf{P}_j\right)\dot{\phi}_j = 0
$$

Reading off the coefficients of $\dot{\mathbf{q}}_i$ and $\dot{\mathbf{q}}_j$ gives the exact $2\times 3$ Jacobian blocks:

$$
\mathbf{C}_{\mathbf{q}_i}^{\text{pris}} = \begin{bmatrix}
H_{i,x} & H_{i,y} & \mathbf{R}_{ij}^T \mathbf{B}_i \mathbf{h}_i + \mathbf{H}_i^T \mathbf{B}_i \mathbf{P}_i \\
0 & 0 & 1
\end{bmatrix}, \qquad
\mathbf{C}_{\mathbf{q}_j}^{\text{pris}} = \begin{bmatrix}
-H_{i,x} & -H_{i,y} & -\mathbf{H}_i^T \mathbf{B}_j \mathbf{P}_j \\
0 & 0 & -1
\end{bmatrix}
$$

*(Observe the neat algebraic identity: $\mathbf{H}_i^T\mathbf{B}_i\mathbf{P}_i = \mathbf{h}_i^T(\mathbf{A}_i^T\mathbf{B}_i)\mathbf{P}_i$ is independent of $\phi_i$ because $\mathbf{A}_i^T\mathbf{B}_i$ is a constant $2\times 2$ skew-symmetric matrix!)*

#### Step-by-Step Acceleration & $\boldsymbol{\gamma}$ Derivation

Differentiating $\dot{C}_1^{\text{pris}} = \dot{\mathbf{H}}_i^T \mathbf{R}_{ij} + \mathbf{H}_i^T \dot{\mathbf{R}}_{ij} = 0$ one more time gives:

$$
\ddot{C}_1^{\text{pris}} = \ddot{\mathbf{H}}_i^T \mathbf{R}_{ij} + 2\dot{\mathbf{H}}_i^T \dot{\mathbf{R}}_{ij} + \mathbf{H}_i^T \ddot{\mathbf{R}}_{ij} = 0
$$

Substitute the three building blocks:
- $\ddot{\mathbf{H}}_i = \ddot{\phi}_i \mathbf{B}_i\mathbf{h}_i - \dot{\phi}_i^2 \mathbf{H}_i$
- $\dot{\mathbf{H}}_i = \dot{\phi}_i \mathbf{B}_i\mathbf{h}_i$, $\dot{\mathbf{R}}_{ij} = \dot{\mathbf{R}}_i - \dot{\mathbf{R}}_j + \dot{\phi}_i \mathbf{B}_i\mathbf{P}_i - \dot{\phi}_j \mathbf{B}_j\mathbf{P}_j$
- $\ddot{\mathbf{R}}_{ij} = \ddot{\mathbf{R}}_i + \ddot{\phi}_i \mathbf{B}_i\mathbf{P}_i - \dot{\phi}_i^2 \mathbf{A}_i\mathbf{P}_i - \ddot{\mathbf{R}}_j - \ddot{\phi}_j \mathbf{B}_j\mathbf{P}_j + \dot{\phi}_j^2 \mathbf{A}_j\mathbf{P}_j$

Now expand the velocity-only terms carefully, using $\mathbf{B}_i^T\mathbf{B}_i = \mathbf{I}_2$ and $\mathbf{H}_i^T\mathbf{A}_i\mathbf{P}_i = \mathbf{h}_i^T\mathbf{A}_i^T\mathbf{A}_i\mathbf{P}_i = \mathbf{h}_i^T\mathbf{P}_i$:

1. From $\ddot{\mathbf{H}}_i^T \mathbf{R}_{ij}$: $-\dot{\phi}_i^2 \mathbf{R}_{ij}^T \mathbf{H}_i$
2. From $2\dot{\mathbf{H}}_i^T \dot{\mathbf{R}}_{ij}$:
   $$
   2\dot{\phi}_i(\mathbf{B}_i\mathbf{h}_i)^T(\dot{\mathbf{R}}_i - \dot{\mathbf{R}}_j) + 2\dot{\phi}_i^2 \underbrace{(\mathbf{B}_i\mathbf{h}_i)^T(\mathbf{B}_i\mathbf{P}_i)}_{\mathbf{h}_i^T\mathbf{P}_i} - 2\dot{\phi}_i\dot{\phi}_j(\mathbf{B}_i\mathbf{h}_i)^T(\mathbf{B}_j\mathbf{P}_j)
   $$
3. From $\mathbf{H}_i^T \ddot{\mathbf{R}}_{ij}$: $-\dot{\phi}_i^2 \underbrace{\mathbf{H}_i^T\mathbf{A}_i\mathbf{P}_i}_{\mathbf{h}_i^T\mathbf{P}_i} + \dot{\phi}_j^2 \mathbf{H}_i^T\mathbf{A}_j\mathbf{P}_j$

Combining the $\dot{\phi}_i^2 \mathbf{h}_i^T\mathbf{P}_i$ terms ($+2 - 1 = +1$) and moving all velocity terms to the right-hand side (negating every sign!) yields the exact acceleration RHS:

$$
\gamma_1^{\text{pris}} = -2\dot{\phi}_i(\mathbf{B}_i\mathbf{h}_i)^T(\dot{\mathbf{R}}_i - \dot{\mathbf{R}}_j) - \dot{\phi}_i^2\left(\mathbf{P}_i^T\mathbf{h}_i - \mathbf{R}_{ij}^T\mathbf{H}_i\right) + 2\dot{\phi}_j\dot{\phi}_i(\mathbf{B}_i\mathbf{h}_i)^T(\mathbf{B}_j\mathbf{P}_j) - \dot{\phi}_j^2 \mathbf{H}_i^T\mathbf{A}_j\mathbf{P}_j
$$

$$
\gamma_2^{\text{pris}} = 0
$$

> **Implementation Notes on `prismatic2d.h`:**
>
> - **Fix B37 (v0.4.0):** Early code omitted the final term $-\dot{\phi}_j^2 \mathbf{H}_i^T\mathbf{A}_j\mathbf{P}_j$ (matching an error in thesis prose Eq. 3.39, though MATLAB `BuildQd2D.m` had it). Whenever body $j$ had a nonzero offset $\mathbf{P}_j$ and rotated alongside body $i$, $\gamma_1$ was incomplete; v0.4.0 restored the exact term.
> - **Open Bug C13 (`msim-core/docs/bugs.md`):** Line 56 of `prismatic2d.h` constructs the normal rotation using `ml::toRotationMatrix(90.0 * 3.14 / 180.0)`, which rotates $\mathbf{Q}_i - \mathbf{P}_i$ by $1.57\,\text{rad}$ instead of $\pi/2 \approx 1.5707963\,\text{rad}$ ($7.96\times 10^{-4}\,\text{rad} \approx 0.0456^\circ$ short of $90^\circ$). As a result, a guided slider drifts laterally by $\approx 7.96\times 10^{-4}$ units per unit of travel along $\mathbf{Q}_i - \mathbf{P}_i$. Notice, however, that because $\mathbf{h}_i^T(\mathbf{Q}_i - \mathbf{P}_i)$ is constant in time, the Jacobian `Cq` and acceleration RHS `Qd` (computed with $\mathbf{R}_{ij}$) remain **exact** analytical derivatives of `C(dex)` (computed with $\mathbf{Q}_i$), as confirmed by finite-difference tests in `test_constraints`.

---

### 2.4 Planar Driving Constraints — `XDriverJoint`, `YDriverJoint`, `RzDriverJoint`

**Source:** `msim-core/include/msim/2D/constraints/driver2d.h` | **Rows (`jointdof`):** $1$ | **DOF Removed:** $1$

A driving (rheonomic) constraint prescribes a single generalized coordinate $q_c \in \{x_i, y_i, \phi_i\}$ of body $i$ to follow a user-supplied smooth time history $F(t)$ with supplied derivatives $\dot{F}(t)$ and $\ddot{F}(t)$:

$$
C^{\text{drv}}(\mathbf{q}_i, t) = q_c - F(t) = 0
$$

Differentiating once and twice with respect to time gives:

$$
\dot{C}^{\text{drv}} = \dot{q}_c - \dot{F}(t) = 0 \implies C_t^{\text{drv}} = -\dot{F}(t), \qquad \nu^{\text{drv}} = +\dot{F}(t)
$$

$$
\ddot{C}^{\text{drv}} = \ddot{q}_c - \ddot{F}(t) = 0 \implies C_{tt}^{\text{drv}} = -\ddot{F}(t), \qquad \gamma^{\text{drv}} = +\ddot{F}(t)
$$

The Jacobian row contains a single `1` in column `3*i + c` ($c \in \{0, 1, 2\}$) and zeros everywhere else.

#### Plain Function-Pointer vs. Context-Callback Variants (v0.7.0)

In `msim::planar::JointData<T>`, the driver function pointers are stored in a zero-overhead `union` alongside `void* Context`:

- **Stateless function pointers (`CreateDriver(bodyi, Ft, Fdt, Fddt)`):** Invokes `double (*Ft)(double t)` (and `Fdt`, `Fddt`) via the constructor's captureless lambda.
- **Stateful context callbacks (`CreateDriver(bodyi, FtCtx, FdtCtx, FddtCtx, void* context)`):** Swaps `CalcMatrices` to `DriverType<double>::CalcContextMatrices`, invoking `double (*FtContext)(double t, void* ctx)` (and `FdtContext`, `FddtContext`). This enables stateful C++ motion profiles, `msim-gui` spline/signal drivers, and arbitrary Python callables in `msim_core_py` without global state or heap allocation inside the solver loop.

---

## 3. Complete Summary Table of 2D Constraints in `msim::planar`

| Class | Header | Rows | `C` ($\mathbf{\Phi}$) | `Cq` on Body $i$ (`3i..3i+2`) | `Cq` on Body $j$ (`3j..3j+2`) | `Ct` | `Qd` ($\boldsymbol{\gamma}$) |
|---|---|---|---|---|---|---|---|
| `fixed<T>` | `fixed2d.h` | 3 | $[\mathbf{R}_i - \mathbf{R}_{i,0};\; \phi_i - \phi_{i,0}]$ | $\mathbf{I}_3$ | — | $\mathbf{0}$ | $\mathbf{0}$ |
| `revolute<T>` | `revolute2d.h` | 2 | $\mathbf{R}_i + \mathbf{A}_i\mathbf{P}_i - \mathbf{R}_j - \mathbf{A}_j\mathbf{P}_j$ | $[\mathbf{I}_2,\; \mathbf{B}_i\mathbf{P}_i]$ | $[-\mathbf{I}_2,\; -\mathbf{B}_j\mathbf{P}_j]$ | $\mathbf{0}$ | $\dot{\phi}_i^2\mathbf{A}_i\mathbf{P}_i - \dot{\phi}_j^2\mathbf{A}_j\mathbf{P}_j$ |
| `prismatic<T>` | `prismatic2d.h` | 2 | $[\mathbf{H}_i^T(\mathbf{R}_i+\mathbf{A}_i\mathbf{Q}_i-\mathbf{R}_j-\mathbf{A}_j\mathbf{P}_j);\; \phi_i-\phi_j-(\theta_i-\theta_j)]$ | $\begin{bmatrix}\mathbf{H}_i^T & \mathbf{R}_{ij}^T\mathbf{B}_i\mathbf{h}_i+\mathbf{H}_i^T\mathbf{B}_i\mathbf{P}_i \\ \mathbf{0}^T & 1\end{bmatrix}$ | $\begin{bmatrix}-\mathbf{H}_i^T & -\mathbf{H}_i^T\mathbf{B}_j\mathbf{P}_j \\ \mathbf{0}^T & -1\end{bmatrix}$ | $\mathbf{0}$ | $[\gamma_1^{\text{pris}};\; 0]$ (see §2.3) |
| `XDriverJoint<T>` | `driver2d.h` | 1 | $x_i - F(t)$ | $[1, 0, 0]$ | — | $-\dot{F}(t)$ | $+\ddot{F}(t)$ |
| `YDriverJoint<T>` | `driver2d.h` | 1 | $y_i - F(t)$ | $[0, 1, 0]$ | — | $-\dot{F}(t)$ | $+\ddot{F}(t)$ |
| `RzDriverJoint<T>` | `driver2d.h` | 1 | $\phi_i - F(t)$ | $[0, 0, 1]$ | — | $-\dot{F}(t)$ | $+\ddot{F}(t)$ |

---

## 4. Worked Classroom Example: Planar Slider-Crank Assembly

Let us assemble the full constraint system of `ModelCrankSlider` (from `msim-core/src/models.cpp`), a classic 4-body kinematically driven slider-crank mechanism:

```mermaid
flowchart LR
    B0["Body 0: Ground<br/>fixed (3 rows)"] ---|"J1: Revolute (2 rows)"| B1["Body 1: Crank<br/>J5: RzDriver (1 row)"]
    B1 ---|"J2: Revolute (2 rows)"| B2["Body 2: Connecting Rod"]
    B2 ---|"J3: Revolute (2 rows)"| B3["Body 3: Slider"]
    B0 ---|"J4: Prismatic along X-axis (2 rows)"| B3
```

### 4.1 Body & Constraint Accounting (DOF Check)

| Body ID | Name | Initial Pose $(x_0, y_0, \phi_0)$ | Coordinate Columns |
|---|---|---|---|
| `0` | Ground | $(0, 0, 0)$ | `0, 1, 2` |
| `1` | Crank (`link1`) | $(0, 0.5, 90^\circ)$ | `3, 4, 5` |
| `2` | Connecting Rod (`link2`) | $(1.93649, 0.5, 345.52^\circ)$ | `6, 7, 8` |
| `3` | Slider (`link3`) | $(3.87298, 0, 0^\circ)$ | `9, 10, 11` |

Total body coordinates: $B = 3 \times 4 = 12$.

| Joint Index | Type | Connected Bodies | Rows (`dex`) | Equation Count |
|---|---|---|---|---|
| `J0` | `fixed` | Body 0 | `0..2` | 3 |
| `J1` | `revolute` | Body 0 – Body 1 | `3..4` | 2 |
| `J2` | `revolute` | Body 1 – Body 2 | `5..6` | 2 |
| `J3` | `revolute` | Body 2 – Body 3 | `7..8` | 2 |
| `J4` | `prismatic` | Body 0 – Body 3 | `9..10` | 2 |
| `J5` | `RzDriverJoint` | Body 1 ($\phi_1(t) = 5t$) | `11` | 1 |

Total constraint equations: $J = 3 + 2 + 2 + 2 + 2 + 1 = 12$.

Grübler–Kutzbach check:

$$
M = B - J = 12 - 12 = 0
$$

Because $M = 0$ and the Jacobian is nonsingular away from top/bottom dead-center singularities (when crank length $<$ rod length, no dead-center lock occurs), the mechanism is kinematically determinate at every instant $t$.

### 4.2 Block Structure of the $12\times 12$ Constraint Jacobian $\mathbf{C}_{\mathbf{q}}$

Grouping the 12 columns into the four $3$-column body blocks $[\mathbf{q}_0 \mid \mathbf{q}_1 \mid \mathbf{q}_2 \mid \mathbf{q}_3]$ reveals the hallmark **block-sparse structure** of maximal Cartesian coordinates:

$$
\mathbf{C}_{\mathbf{q}} =
\begin{array}{c|cccc}
\text{Joint (Rows)} & \mathbf{q}_0 \text{ (0..2)} & \mathbf{q}_1 \text{ (3..5)} & \mathbf{q}_2 \text{ (6..8)} & \mathbf{q}_3 \text{ (9..11)} \\ \hline
\text{J0: Fixed (0..2)} & \mathbf{I}_3 & \mathbf{0} & \mathbf{0} & \mathbf{0} \\
\text{J1: Rev 0–1 (3..4)} & [\mathbf{I}_2,\; \mathbf{B}_0\mathbf{P}_0^{(1)}] & [-\mathbf{I}_2,\; -\mathbf{B}_1\mathbf{P}_1^{(1)}] & \mathbf{0} & \mathbf{0} \\
\text{J2: Rev 1–2 (5..6)} & \mathbf{0} & [\mathbf{I}_2,\; \mathbf{B}_1\mathbf{P}_1^{(2)}] & [-\mathbf{I}_2,\; -\mathbf{B}_2\mathbf{P}_2^{(2)}] & \mathbf{0} \\
\text{J3: Rev 2–3 (7..8)} & \mathbf{0} & \mathbf{0} & [\mathbf{I}_2,\; \mathbf{B}_2\mathbf{P}_2^{(3)}] & [-\mathbf{I}_2,\; -\mathbf{B}_3\mathbf{P}_3^{(3)}] \\
\text{J4: Pris 0–3 (9..10)} & \mathbf{C}_{\mathbf{q}_0}^{\text{pris}} & \mathbf{0} & \mathbf{0} & \mathbf{C}_{\mathbf{q}_3}^{\text{pris}} \\
\text{J5: RzDrv 1 (11)} & \mathbf{0} & [0,\; 0,\; 1] & \mathbf{0} & \mathbf{0}
\end{array}
$$

And the $12\times 1$ right-hand-side vectors are:

$$
\mathbf{C}_t = \begin{bmatrix} \mathbf{0}_{11\times 1} \\ -5 \end{bmatrix}, \qquad
\boldsymbol{\gamma} = \begin{bmatrix}
\mathbf{0}_{3\times 1} \\
\dot{\phi}_0^2\mathbf{A}_0\mathbf{P}_0^{(1)} - \dot{\phi}_1^2\mathbf{A}_1\mathbf{P}_1^{(1)} \\
\dot{\phi}_1^2\mathbf{A}_1\mathbf{P}_1^{(2)} - \dot{\phi}_2^2\mathbf{A}_2\mathbf{P}_2^{(2)} \\
\dot{\phi}_2^2\mathbf{A}_2\mathbf{P}_2^{(3)} - \dot{\phi}_3^2\mathbf{A}_3\mathbf{P}_3^{(3)} \\
\gamma_1^{\text{pris}} \\
0 \\
0
\end{bmatrix}
$$

*(Note: because the crank driver has constant angular velocity $\phi_1(t) = 5t$, $\ddot{F}(t) = 0$ so row 11 of $\boldsymbol{\gamma}$ is $0$!)*

### 4.3 Observing C12 Static Elimination on This Matrix

Look at block column $\mathbf{q}_0$ and block row `J0` in the matrix above:

1. Ground (body `0`) is held by `fixed` (`J0`) and starts at rest ($\dot{\mathbf{q}}_0 = \mathbf{0}$).
2. Therefore $\Delta\mathbf{q}_0 = \mathbf{0}$ in Newton–Raphson and $\ddot{\mathbf{q}}_0 = \mathbf{0}$ in dynamics!
3. Deleting rows `0..2` and columns `0..2` (C12 `recordFreeSystem` in `msim-core`) immediately shrinks the $12\times 12$ linear system to a $9\times 9$ system over the three moving bodies alone — and in every row where $\mathbf{q}_0$ appeared, $\dot{\phi}_0 = 0$ and $\dot{\mathbf{R}}_0 = \mathbf{0}$, simplifying $\mathbf{C}_{\mathbf{q}}$ and $\boldsymbol{\gamma}$ cleanly without any approximation!

---

**Previous:** [Lecture 1: Rigid-Body Kinematics & Euler Parameters](01-rigid-body-kinematics.md) | **Next Lecture:** [Lecture 3: Spatial Constraint Primitives, 3D Joints & Drivers](03-spatial-constraints.md)
