# Lecture 3: Spatial Constraint Primitives, 3D Joints & Drivers

> **Learning Objectives**
>
> By the end of this lecture, you will be able to:
> 1. Explain why 3D multibody constraints are constructed from **dot-product perpendicular primitives** rather than cross-product parallel conditions.
> 2. Derive the position residual $\mathbf{C}$, compact **6-quasi-velocity Jacobian** $\mathbf{C}_{\mathbf{q}}$, and acceleration right-hand side $\boldsymbol{\gamma}$ for the three spatial primitives (`sphericalRows`, `perpendicular1Rows`, `perpendicular2Rows`).
> 3. Compose all **7 spatial joints** (`fixed`, `spherical`, `revolute`, `cylindrical`, `prismatic`, `distance`, `universal`) and **6 spatial drivers** (`X/Y/ZDriverJoint`, `E1/E2/E3DriverJoint`) in `msim::spatial` from these building blocks.
> 4. Prove the exact Euler-parameter acceleration identity $\ddot{\mathbf{p}} = \frac{1}{2}\mathbf{L}^T\dot{\boldsymbol{\omega}}' - \frac{1}{4}\|\boldsymbol{\omega}'\|^2\mathbf{p}$ underlying `E1/E2/E3DriverJoint`.
> 5. Explain why `msim-core`'s 6-quasi-velocity architecture eliminates the 7th Euler-parameter normalization constraint $\mathbf{p}^T\mathbf{p} - 1 = 0$.

---

## 1. Modular Constraint Philosophy & Quasi-Velocity Jacobians

### 1.1 Why Dot Products Beat Cross Products

Suppose we wish to force a body-fixed unit vector $\mathbf{s}_j = \mathbf{A}_j\mathbf{s}'_j$ on body $j$ to stay **parallel** to a body-fixed axis $\mathbf{s}_i = \mathbf{A}_i\mathbf{s}'_i$ on body $i$ (as required by revolute, cylindrical, and prismatic joints). Physically, aligning two unit vectors in $\mathbb{R}^3$ removes **2 rotational degrees of freedom**.

A naive formulation would write the cross-product condition $\mathbf{s}_i \times \mathbf{s}_j = \mathbf{0}$. That yields **3 scalar equations** for only **2 independent restrictions** — the three rows are linearly dependent whenever the joint is assembled, making the constraint Jacobian $\mathbf{C}_{\mathbf{q}}$ permanently rank-deficient!

Instead, following Nikravesh, Haug, and Lankarani (and John Dye's 2011 thesis), we construct two local unit vectors $\mathbf{w}'_i, \mathbf{v}'_i$ fixed in body $i$ that are mutually orthogonal and perpendicular to $\mathbf{s}'_i$, and impose **two independent scalar dot-product equations**:

$$
(\mathbf{A}_i \mathbf{w}'_i)^T (\mathbf{A}_j \mathbf{s}'_j) = 0, \qquad (\mathbf{A}_i \mathbf{v}'_i)^T (\mathbf{A}_j \mathbf{s}'_j) = 0
$$

Because $(\mathbf{w}'_i, \mathbf{v}'_i, \hat{\mathbf{s}}'_i)$ spans $\mathbb{R}^3$, forcing $\mathbf{A}_j\mathbf{s}'_j$ to be orthogonal to both $\mathbf{A}_i\mathbf{w}'_i$ and $\mathbf{A}_i\mathbf{v}'_i$ forces it to lie strictly along $\mathbf{A}_i\hat{\mathbf{s}}'_i$ using **exactly 2 linearly independent rows**.

### 1.2 Spatial Mobility Formula

In `msim::spatial`, each body $i \in \{0, \dots, n_b - 1\}$ has 6 velocity degrees of freedom (`BodyDOFd` $= 6 n_b$). With $J$ independent scalar constraint equations, the spatial Grübler–Kutzbach mobility formula is:

$$
M = 6 n_b - J = 6(n_b - 1) - J_{\text{internal}}
$$

where the 6 constraints of a `fixed` joint on ground (`ID = 0`) account for the $-6$ term.

### 1.3 Differentiating Constraints with Respect to 6 Quasi-Velocities

In Lecture 1, we showed that `msim::spatial` stores 7 position coordinates per body ($\mathbf{q}_i = [\mathbf{R}_i^T, \mathbf{p}_i^T]^T$) but 6 **quasi-velocities** per body:

$$
\mathbf{v}_i = \begin{bmatrix} \dot{\mathbf{R}}_i \\ \boldsymbol{\omega}'_i \end{bmatrix} \in \mathbb{R}^6, \qquad
\dot{\mathbf{v}}_i = \begin{bmatrix} \ddot{\mathbf{R}}_i \\ \dot{\boldsymbol{\omega}}'_i \end{bmatrix} \in \mathbb{R}^6
$$

Correspondingly, an infinitesimal **virtual displacement** of body $i$ is $[\delta\mathbf{R}_i^T,\; \delta\boldsymbol{\pi}'^T_i]^T \in \mathbb{R}^6$, where $\delta\boldsymbol{\pi}'_i$ is the infinitesimal rotation vector expressed in body $i$'s local frame (matching $\boldsymbol{\omega}'_i\,dt$). For any constant body-fixed vector $\mathbf{s}'_i$ with global image $\mathbf{s}_i = \mathbf{A}_i\mathbf{s}'_i$:

$$
\dot{\mathbf{s}}_i = \mathbf{A}_i\tilde{\boldsymbol{\omega}}'_i\mathbf{s}'_i = -\mathbf{A}_i\tilde{\mathbf{s}}'_i\boldsymbol{\omega}'_i
\qquad \Longleftrightarrow \qquad
\delta\mathbf{s}_i = -\mathbf{A}_i\tilde{\mathbf{s}}'_i\,\delta\boldsymbol{\pi}'_i
$$

$$
\ddot{\mathbf{s}}_i = -\mathbf{A}_i\tilde{\mathbf{s}}'_i\dot{\boldsymbol{\omega}}'_i + \mathbf{A}_i\tilde{\boldsymbol{\omega}}'_i\tilde{\boldsymbol{\omega}}'_i\mathbf{s}'_i
$$

This single formula makes computing spatial constraint Jacobians remarkably clean: differentiate any constraint $\mathbf{C}(\mathbf{q}, t) = \mathbf{0}$ once with respect to time, collect the coefficients of $\mathbf{v}_i = [\dot{\mathbf{R}}_i^T, \boldsymbol{\omega}'^T_i]^T$ and $\mathbf{v}_j = [\dot{\mathbf{R}}_j^T, \boldsymbol{\omega}'^T_j]^T$ to obtain the $J \times 6 n_b$ Jacobian $\mathbf{C}_{\mathbf{q}}$, and differentiate once more to move all quadratic angular-velocity terms into $\boldsymbol{\gamma}$ (`ISData.Qd`)!

---

## 2. The Four Spatial Building Blocks (`primitives.h`)

All composite 3D joints in `msim-core` are built from four template helpers in `msim-core/include/msim/3D/constraints/primitives.h`:

> **Notation Note for §§2–3:** To match the C++ parameter names in `primitives.h` and the joint headers (`Pi`, `Pj`, `a`, `b`, `s`, `w`, `v`), Sections 2 and 3 drop primes on local body-fixed joint geometry vectors ($\mathbf{P}_i, \mathbf{P}_j, \mathbf{a}, \mathbf{b}, \mathbf{s}_i, \mathbf{w}_i, \mathbf{v}_i$ are all constant body-frame vectors, while their global images are written explicitly as $\mathbf{A}_i\mathbf{P}_i$, $\mathbf{A} = \mathbf{A}_i\mathbf{a}$, $\mathbf{B} = \mathbf{A}_j\mathbf{b}$, etc.). Angular velocities $\boldsymbol{\omega}'_i, \boldsymbol{\omega}'_j$ retain primes throughout.

```mermaid
flowchart TD
    PP["perpendicularPair(s, w, v)<br/>Right-handed orthonormal triad"]
    SPH["sphericalRows (3 eqs)<br/>Point coincidence"]
    P1["perpendicular1Rows (1 eq)<br/>(Ai*a)^T (Aj*b) = 0"]
    P2["perpendicular2Rows (1 eq)<br/>(Ai*a)^T d_ij = 0"]

    SPH --> J_SPH["spherical (3)"]
    SPH --> J_REV["revolute (5)"]
    P1 --> J_REV
    PP --> J_REV

    P2 --> J_CYL["cylindrical (4)"]
    P1 --> J_CYL
    PP --> J_CYL

    P2 --> J_PRIS["prismatic (5)"]
    P1 --> J_PRIS
    PP --> J_PRIS

    SPH --> J_UNI["universal (4)"]
    P1 --> J_UNI
```

### 2.1 Orthonormal Basis Construction — `perpendicularPair(s, w, v)`

Given an arbitrary nonzero body-frame axis vector $\mathbf{s} \in \mathbb{R}^3$, `perpendicularPair` constructs two mutually orthogonal unit vectors $\mathbf{w}, \mathbf{v}$ perpendicular to $\mathbf{s}$ so that $(\mathbf{w}, \mathbf{v}, \hat{\mathbf{s}})$ is a right-handed orthonormal triad:

1. Compute $b = \max(|s_x|, |s_y|, |s_z|)$. If $b = 0$, return $\mathbf{w} = \mathbf{v} = \mathbf{0}$ (writing zero rows so the solver cleanly flags a singular matrix).
2. Scale $\mathbf{r} = \mathbf{s}/b$ (eliminating overflow/underflow for very large or tiny axis vectors) and normalize $\hat{\mathbf{u}} = \mathbf{r}/\|\mathbf{r}\|_2$.
3. Select the coordinate unit vector $\mathbf{e}_k \in \{\hat{\mathbf{i}}, \hat{\mathbf{j}}, \hat{\mathbf{k}}\}$ corresponding to the **smallest** $|\hat{u}_k|$. Because $\hat{u}_x^2 + \hat{u}_y^2 + \hat{u}_z^2 = 1$, the smallest component satisfies $|\hat{u}_k| \le 1/\sqrt{3}$, which guarantees:
   $$
   \|\hat{\mathbf{u}} \times \mathbf{e}_k\|_2 = \sqrt{1 - \hat{u}_k^2} \ge \sqrt{\frac{2}{3}} \approx 0.8165
   $$
   Thus the cross product **never degenerates** for any $\mathbf{s} \neq \mathbf{0}$! *(This replaces the 2011 thesis's `twoperpvect3D.m`, which could degenerate along specific directions.)*
4. Set $\mathbf{c} = \tilde{\hat{\mathbf{u}}}\mathbf{e}_k$, $\mathbf{w} = \mathbf{c}/\|\mathbf{c}\|_2$, and $\mathbf{v} = \tilde{\hat{\mathbf{u}}}\mathbf{w}$.

---

### 2.2 Primitive 1: Point Coincidence — `sphericalRows` (3 Equations)

Constrains point $\mathbf{P}_i$ fixed in body $i$ to coincide with point $\mathbf{P}_j$ fixed in body $j$.

#### Position Constraint $\mathbf{C}$

$$
\mathbf{\Phi}^{\text{sph}} = \mathbf{R}_i + \mathbf{A}_i \mathbf{P}_i - \mathbf{R}_j - \mathbf{A}_j \mathbf{P}_j = \mathbf{0} \in \mathbb{R}^3
$$

#### Velocity & Jacobian $\mathbf{C}_{\mathbf{q}}$

Differentiating once using $\dot{\mathbf{s}}_k = -\mathbf{A}_k\tilde{\mathbf{P}}_k\boldsymbol{\omega}'_k$:

$$
\dot{\mathbf{\Phi}}^{\text{sph}} = \dot{\mathbf{R}}_i - \mathbf{A}_i\tilde{\mathbf{P}}_i\boldsymbol{\omega}'_i - \dot{\mathbf{R}}_j + \mathbf{A}_j\tilde{\mathbf{P}}_j\boldsymbol{\omega}'_j = \mathbf{0}
$$

Therefore, the $3\times 6$ Jacobian blocks on body $i$ (cols `6*i..6*i+5`) and body $j$ (cols `6*j..6*j+5`) are:

$$
\mathbf{\Phi}_{\mathbf{q}_i}^{\text{sph}} = \begin{bmatrix} \mathbf{I}_3 & -\mathbf{A}_i\tilde{\mathbf{P}}_i \end{bmatrix}, \qquad
\mathbf{\Phi}_{\mathbf{q}_j}^{\text{sph}} = \begin{bmatrix} -\mathbf{I}_3 & +\mathbf{A}_j\tilde{\mathbf{P}}_j \end{bmatrix}
$$

#### Acceleration & Right-Hand Side $\boldsymbol{\gamma}$

Differentiating once more using $\ddot{\mathbf{s}}_k = -\mathbf{A}_k\tilde{\mathbf{P}}_k\dot{\boldsymbol{\omega}}'_k + \mathbf{A}_k\tilde{\boldsymbol{\omega}}'_k\tilde{\boldsymbol{\omega}}'_k\mathbf{P}_k$:

$$
\ddot{\mathbf{\Phi}}^{\text{sph}} = \ddot{\mathbf{R}}_i - \mathbf{A}_i\tilde{\mathbf{P}}_i\dot{\boldsymbol{\omega}}'_i + \mathbf{A}_i\tilde{\boldsymbol{\omega}}'_i\tilde{\boldsymbol{\omega}}'_i\mathbf{P}_i - \ddot{\mathbf{R}}_j + \mathbf{A}_j\tilde{\mathbf{P}}_j\dot{\boldsymbol{\omega}}'_j - \mathbf{A}_j\tilde{\boldsymbol{\omega}}'_j\tilde{\boldsymbol{\omega}}'_j\mathbf{P}_j = \mathbf{0}
$$

Moving the centripetal terms to the right-hand side gives:

$$
\boldsymbol{\gamma}^{\text{sph}} = -\mathbf{A}_i\tilde{\boldsymbol{\omega}}'_i\tilde{\boldsymbol{\omega}}'_i\mathbf{P}_i + \mathbf{A}_j\tilde{\boldsymbol{\omega}}'_j\tilde{\boldsymbol{\omega}}'_j\mathbf{P}_j
$$

---

### 2.3 Primitive 2: Orthogonal Axes (Dot-1) — `perpendicular1Rows` (1 Equation)

Constrains a constant vector $\mathbf{a}$ fixed in body $i$ to remain perpendicular to a constant vector $\mathbf{b}$ fixed in body $j$. Define their global images and time derivatives:

$$
\mathbf{A} \equiv \mathbf{A}_i\mathbf{a}, \qquad \mathbf{B} \equiv \mathbf{A}_j\mathbf{b}, \qquad
\dot{\mathbf{A}} = \mathbf{A}_i\tilde{\boldsymbol{\omega}}'_i\mathbf{a} = -\mathbf{A}_i\tilde{\mathbf{a}}\boldsymbol{\omega}'_i, \qquad
\dot{\mathbf{B}} = \mathbf{A}_j\tilde{\boldsymbol{\omega}}'_j\mathbf{b} = -\mathbf{A}_j\tilde{\mathbf{b}}\boldsymbol{\omega}'_j
$$

#### Position Constraint $C$

$$
\Phi^{\perp 1} = \mathbf{A}^T \mathbf{B} = (\mathbf{A}_i\mathbf{a})^T(\mathbf{A}_j\mathbf{b}) = 0
$$

#### Velocity & Jacobian $\mathbf{C}_{\mathbf{q}}$

By the product rule:

$$
\dot{\Phi}^{\perp 1} = \dot{\mathbf{A}}^T\mathbf{B} + \mathbf{A}^T\dot{\mathbf{B}} = \mathbf{B}^T(-\mathbf{A}_i\tilde{\mathbf{a}}\boldsymbol{\omega}'_i) + \mathbf{A}^T(-\mathbf{A}_j\tilde{\mathbf{b}}\boldsymbol{\omega}'_j) = 0
$$

Translation does not affect relative orientation, so the translational columns vanish identically, leaving the $1\times 6$ Jacobian blocks:

$$
\mathbf{\Phi}_{\mathbf{q}_i}^{\perp 1} = \begin{bmatrix} \mathbf{0}_{1\times 3} & -\mathbf{B}^T\mathbf{A}_i\tilde{\mathbf{a}} \end{bmatrix}, \qquad
\mathbf{\Phi}_{\mathbf{q}_j}^{\perp 1} = \begin{bmatrix} \mathbf{0}_{1\times 3} & -\mathbf{A}^T\mathbf{A}_j\tilde{\mathbf{b}} \end{bmatrix}
$$

#### Acceleration & Right-Hand Side $\boldsymbol{\gamma}$

Differentiating once more:

$$
\ddot{\Phi}^{\perp 1} = \ddot{\mathbf{A}}^T\mathbf{B} + 2\dot{\mathbf{A}}^T\dot{\mathbf{B}} + \mathbf{A}^T\ddot{\mathbf{B}} = 0
$$

Substituting $\ddot{\mathbf{A}} = -\mathbf{A}_i\tilde{\mathbf{a}}\dot{\boldsymbol{\omega}}'_i + \mathbf{A}_i\tilde{\boldsymbol{\omega}}'_i\tilde{\boldsymbol{\omega}}'_i\mathbf{a}$ and $\ddot{\mathbf{B}} = -\mathbf{A}_j\tilde{\mathbf{b}}\dot{\boldsymbol{\omega}}'_j + \mathbf{A}_j\tilde{\boldsymbol{\omega}}'_j\tilde{\boldsymbol{\omega}}'_j\mathbf{b}$, then moving every velocity-only term to the right-hand side yields:

$$
\gamma^{\perp 1} = -2\dot{\mathbf{A}}^T\dot{\mathbf{B}} - \mathbf{B}^T\mathbf{A}_i\tilde{\boldsymbol{\omega}}'_i\tilde{\boldsymbol{\omega}}'_i\mathbf{a} - \mathbf{A}^T\mathbf{A}_j\tilde{\boldsymbol{\omega}}'_j\tilde{\boldsymbol{\omega}}'_j\mathbf{b}
$$

---

### 2.4 Primitive 3: Axis Orthogonal to Connecting Vector (Dot-2) — `perpendicular2Rows` (1 Equation)

Constrains a constant vector $\mathbf{a}$ fixed in body $i$ to remain perpendicular to the point-to-point connecting vector $\mathbf{d}_{ij}$ running from point $\mathbf{P}_i$ on body $i$ to point $\mathbf{P}_j$ on body $j$:

$$
\mathbf{d}_{ij} \equiv \mathbf{R}_j + \mathbf{A}_j\mathbf{P}_j - \mathbf{R}_i - \mathbf{A}_i\mathbf{P}_i
$$

Define $\mathbf{A} = \mathbf{A}_i\mathbf{a}$, $\dot{\mathbf{A}} = \mathbf{A}_i\tilde{\boldsymbol{\omega}}'_i\mathbf{a}$, and the velocity and centripetal parts of $\mathbf{d}_{ij}$:

$$
\dot{\mathbf{d}}_{ij} = \dot{\mathbf{R}}_j + \mathbf{A}_j\tilde{\boldsymbol{\omega}}'_j\mathbf{P}_j - \dot{\mathbf{R}}_i - \mathbf{A}_i\tilde{\boldsymbol{\omega}}'_i\mathbf{P}_i, \qquad
\mathbf{e} \equiv \mathbf{A}_j\tilde{\boldsymbol{\omega}}'_j\tilde{\boldsymbol{\omega}}'_j\mathbf{P}_j - \mathbf{A}_i\tilde{\boldsymbol{\omega}}'_i\tilde{\boldsymbol{\omega}}'_i\mathbf{P}_i
$$

#### Position Constraint $C$

$$
\Phi^{\perp 2} = \mathbf{A}^T\mathbf{d}_{ij} = (\mathbf{A}_i\mathbf{a})^T\mathbf{d}_{ij} = 0
$$

#### Velocity & Jacobian $\mathbf{C}_{\mathbf{q}}$

Differentiating by the product rule:

$$
\dot{\Phi}^{\perp 2} = \dot{\mathbf{A}}^T\mathbf{d}_{ij} + \mathbf{A}^T\dot{\mathbf{d}}_{ij}
= \mathbf{d}_{ij}^T(-\mathbf{A}_i\tilde{\mathbf{a}}\boldsymbol{\omega}'_i) + \mathbf{A}^T\left(\dot{\mathbf{R}}_j - \mathbf{A}_j\tilde{\mathbf{P}}_j\boldsymbol{\omega}'_j - \dot{\mathbf{R}}_i + \mathbf{A}_i\tilde{\mathbf{P}}_i\boldsymbol{\omega}'_i\right) = 0
$$

Now observe the elegant cancellation on the last term for body $i$ using $\mathbf{A}_i^T\mathbf{A}_i = \mathbf{I}_3$:

$$
\mathbf{A}^T \mathbf{A}_i \tilde{\mathbf{P}}_i = (\mathbf{A}_i\mathbf{a})^T \mathbf{A}_i \tilde{\mathbf{P}}_i = \mathbf{a}^T (\mathbf{A}_i^T\mathbf{A}_i) \tilde{\mathbf{P}}_i = \mathbf{a}^T \tilde{\mathbf{P}}_i
$$

Collecting the coefficients of $[\dot{\mathbf{R}}_i^T, \boldsymbol{\omega}'^T_i]$ and $[\dot{\mathbf{R}}_j^T, \boldsymbol{\omega}'^T_j]$ gives the exact $1\times 6$ Jacobian blocks implemented in `primitives.h:151-159`:

$$
\mathbf{\Phi}_{\mathbf{q}_i}^{\perp 2} = \begin{bmatrix} -\mathbf{A}^T & -\mathbf{d}_{ij}^T\mathbf{A}_i\tilde{\mathbf{a}} + \mathbf{a}^T\tilde{\mathbf{P}}_i \end{bmatrix}, \qquad
\mathbf{\Phi}_{\mathbf{q}_j}^{\perp 2} = \begin{bmatrix} +\mathbf{A}^T & -\mathbf{A}^T\mathbf{A}_j\tilde{\mathbf{P}}_j \end{bmatrix}
$$

#### Acceleration & Right-Hand Side $\boldsymbol{\gamma}$

Differentiating once more:

$$
\ddot{\Phi}^{\perp 2} = \ddot{\mathbf{A}}^T\mathbf{d}_{ij} + 2\dot{\mathbf{A}}^T\dot{\mathbf{d}}_{ij} + \mathbf{A}^T\ddot{\mathbf{d}}_{ij} = 0
$$

Since $\ddot{\mathbf{A}} = -\mathbf{A}_i\tilde{\mathbf{a}}\dot{\boldsymbol{\omega}}'_i + \mathbf{A}_i\tilde{\boldsymbol{\omega}}'_i\tilde{\boldsymbol{\omega}}'_i\mathbf{a}$ and $\ddot{\mathbf{d}}_{ij} = (\text{acceleration terms}) + \mathbf{e}$, moving all velocity-only terms to the right-hand side yields:

$$
\gamma^{\perp 2} = -\left(\mathbf{d}_{ij}^T\mathbf{A}_i\tilde{\boldsymbol{\omega}}'_i\tilde{\boldsymbol{\omega}}'_i\mathbf{a} + 2\dot{\mathbf{A}}^T\dot{\mathbf{d}}_{ij} + \mathbf{A}^T\mathbf{e}\right)
$$

> **Performance Note (v0.6.0 Shared-Product Overloads):** In `primitives.h`, each row helper provides a fast overload that accepts shared sub-expressions (`Aj*Wj`, `Ai*a`, `Aj*b`, `d`, `dd`, `e`) precomputed once by the owning joint. Because `A*B*x` associates as `(A*B)*x`, passing precomputed `AjWj = Aj * Wj` preserves exact IEEE-754 operation order — giving **bit-for-bit identical** results while avoiding redundant $3\times 3$ matrix multiplications across a 4- or 5-row joint.

---

## 3. Complete Catalog of All 7 Spatial Joints in `msim::spatial`

| Joint Class | Header | Rows (`jointdof`) | DOF Remaining | Geometric Composition |
|---|---|---|---|---|
| `fixed<T>` | `fixed.h` | 6 | 0 | Locks $\mathbf{R}_i = \mathbf{R}_{i,0}$ and $\mathbf{e}_i = \mathbf{e}_{i,0}$ ($\mathbf{C}_{\mathbf{q}_i} = \mathbf{I}_6$) |
| `spherical<T>` | `spherical.h` | 3 | 3 | 1× `sphericalRows(Pi, Pj)` |
| `revolute<T>` | `revolute.h` | 5 | 1 | 1× `sphericalRows(Pi, Pj)` + 2× `perpendicular1Rows` ($\mathbf{w}_i\perp\mathbf{s}_j$, $\mathbf{v}_i\perp\mathbf{s}_j$) |
| `cylindrical<T>` | `cylindrical.h` | 4 | 2 | 2× `perpendicular2Rows` ($\mathbf{w}_i\perp\mathbf{d}_{ij}$, $\mathbf{v}_i\perp\mathbf{d}_{ij}$) + 2× `perpendicular1Rows` ($\mathbf{w}_i\perp\mathbf{s}_j$, $\mathbf{v}_i\perp\mathbf{s}_j$) |
| `prismatic<T>` | `prismatic.h` | 5 | 1 | 4× `cylindrical` rows + 1× `perpendicular1Rows` ($\mathbf{v}_i\perp\mathbf{h}_j$) |
| `distance<T>` | `distance.h` | 1 | 5 | $\mathbf{d}_{ij}^T\mathbf{d}_{ij} - L^2 = 0$ (massless link) |
| `universal<T>` | `universal.h` | 4 | 2 | 1× `sphericalRows(Pi, Pj)` + 1× `perpendicular1Rows` ($\mathbf{s}_i\perp\mathbf{s}_j$) |

### 3.1 Fixed Joint — `msim::spatial::fixed<T>` (`fixed.h`, 6 Rows)

Locks body $i$ (`Bodyj = 0`) to its initial defined pose `Bodies[i].Position` ($\mathbf{R}_{i,0}$) and `Bodies[i].ErulerP` ($[e_{0,0}, e_{1,0}, e_{2,0}, e_{3,0}]^T$):

$$
\mathbf{\Phi}^{\text{fix}} = \begin{bmatrix} x_i - x_{i,0} \\ y_i - y_{i,0} \\ z_i - z_{i,0} \\ e_{1,i} - e_{1,i,0} \\ e_{2,i} - e_{2,i,0} \\ e_{3,i} - e_{3,i,0} \end{bmatrix} = \mathbf{0}, \qquad
\mathbf{\Phi}_{\mathbf{q}_i}^{\text{fix}} = \mathbf{I}_6, \qquad
\boldsymbol{\gamma}^{\text{fix}} = \mathbf{0}
$$

> **Subtlety on Rows 3–5:** Notice that rows 3–5 evaluate the vector-part Euler-parameter residual $\mathbf{e}_i - \mathbf{e}_{i,0}$ while writing $\mathbf{I}_3$ (rather than $\frac{1}{2}(e_0\mathbf{I}_3 + \tilde{\mathbf{e}})$) in the $\boldsymbol{\omega}'_i$ columns. Under Baumgarte stabilization, this enforces $\dot{\boldsymbol{\omega}}'_i = -2\alpha\boldsymbol{\omega}'_i - \beta^2(\mathbf{e}_i - \mathbf{e}_{i,0})$, which has the exact same zero-velocity null space ($\boldsymbol{\omega}'_i = \mathbf{0}$) and exact static equilibrium at $\mathbf{e}_i = \mathbf{e}_{i,0}$. Better still, whenever body $i$ starts at rest (`Velocity == 0` and `AngularVelocity == 0`), **C12 static elimination** removes body $i$ and all 6 rows of its fixed joint from the linear solve entirely, guaranteeing bit-constant pose (`+0.0` drift) while recovering exact reaction forces and moments in `EvaluateResults()`.

### 3.2 Spherical (Ball-and-Socket) Joint — `msim::spatial::spherical<T>` (`spherical.h`, 3 Rows)

Implements the three `sphericalRows` equations (§2.2) directly, constraining $\mathbf{P}_i$ on body $i$ to coincide with $\mathbf{P}_j$ on body $j$ while leaving all 3 relative rotational DOFs free. The Lagrange multiplier vector $\boldsymbol{\lambda} \in \mathbb{R}^3$ is the world-frame reaction force exerted by body $i$ **on body $j$**.

### 3.3 Revolute (Hinge) Joint — `msim::spatial::revolute<T>` (`revolute.h`, 5 Rows)

Removes 3 translations and 2 rotations, leaving 1 relative rotation about a shared hinge axis. Given common point $(\mathbf{P}_i, \mathbf{P}_j)$ and second axis points $(\mathbf{Q}_i, \mathbf{Q}_j)$, define local axis vectors $\mathbf{s}_i = \mathbf{P}_i - \mathbf{Q}_i$ and $\mathbf{s}_j = \mathbf{P}_j - \mathbf{Q}_j$ (kept unnormalized as in `MotionSim`), construct $(\mathbf{w}_i, \mathbf{v}_i) = \texttt{perpendicularPair}(\mathbf{s}_i)$, and assemble:

- **Rows `dex .. dex+2`:** `sphericalRows(Pi, Pj)` — pins the two hinge points together.
- **Row `dex+3`:** `perpendicular1Rows(wi, sj)` — $(\mathbf{A}_i\mathbf{w}_i)^T(\mathbf{A}_j\mathbf{s}_j) = 0$.
- **Row `dex+4`:** `perpendicular1Rows(vi, sj)` — $(\mathbf{A}_i\mathbf{v}_i)^T(\mathbf{A}_j\mathbf{s}_j) = 0$.

If $\mathbf{Q}_i = \mathbf{P}_i$, then $\mathbf{s}_i = \mathbf{0} \implies \mathbf{w}_i = \mathbf{v}_i = \mathbf{0}$, writing zero rows so the linear solver flags a singular Jacobian.

### 3.4 Cylindrical Joint — `msim::spatial::cylindrical<T>` (`cylindrical.h`, 4 Rows)

Allows simultaneous sliding along and rotation about a shared axis (2 DOF remaining). Using $\mathbf{s}_i = \mathbf{P}_i - \mathbf{Q}_i$, $\mathbf{s}_j = \mathbf{P}_j - \mathbf{Q}_j$, and $(\mathbf{w}_i, \mathbf{v}_i) = \texttt{perpendicularPair}(\mathbf{s}_i)$:

- **Rows `dex+0, dex+1`:** `perpendicular2Rows(wi, Pi, Pj)` and `perpendicular2Rows(vi, Pi, Pj)` — forces the point-to-point vector $\mathbf{d}_{ij}$ to stay collinear with axis $\mathbf{s}_i$ (removing 2 transverse translations).
- **Rows `dex+2, dex+3`:** `perpendicular1Rows(wi, sj)` and `perpendicular1Rows(vi, sj)` — forces axis $\mathbf{s}_j$ to stay parallel to axis $\mathbf{s}_i$ (removing 2 tilts).

### 3.5 Prismatic (Translational) Joint — `msim::spatial::prismatic<T>` (`prismatic.h`, 5 Rows)

Adds 1 rotational lock to the 4 cylindrical rows to leave 1 pure translational DOF along the slide axis. To lock relative roll at the bodies' **defined initial orientations** $\mathbf{A}_{i0} = \mathbf{A}(\mathbf{p}_{i,0})$ and $\mathbf{A}_{j0} = \mathbf{A}(\mathbf{p}_{j,0})$, `prismatic.h` maps body $i$'s transverse basis vector $\mathbf{w}_i$ into body $j$'s local frame at $t = 0$:

$$
\mathbf{h}_j = \mathbf{A}_{j0}^T \mathbf{A}_{i0} \mathbf{w}_i
$$

and appends a 5th row:

- **Rows `dex+0 .. dex+3`:** identical to `cylindrical`.
- **Row `dex+4`:** `perpendicular1Rows(vi, hj)` — $(\mathbf{A}_i\mathbf{v}_i)^T(\mathbf{A}_j\mathbf{h}_j) = 0$.

Verify that this locks twist cleanly: at initial pose, $(\mathbf{A}_{i0}\mathbf{v}_i)^T(\mathbf{A}_{j0}\mathbf{h}_j) = (\mathbf{A}_{i0}\mathbf{v}_i)^T(\mathbf{A}_{i0}\mathbf{w}_i) = \mathbf{v}_i^T\mathbf{w}_i = 0$. When the 4 cylindrical rows hold and body $j$ rotates by angle $\Delta\theta$ about the slide axis $\hat{\mathbf{s}}_i$, $(\mathbf{A}_i\mathbf{v}_i)^T(\mathbf{A}_j\mathbf{h}_j) = \sin(\Delta\theta) = 0$, locking $\Delta\theta = 0$! *(This resolves two bugs present in the 2011 MATLAB `MotionSim` code, where `BuildC3D.m` reused a prior joint's axis and `BuildCq3D.m` mixed a global vector into local coordinates.)*

### 3.6 Distance (Spherical–Spherical / Massless Link) Joint — `msim::spatial::distance<T>` (`distance.h`, 1 Row)

Maintains a constant Euclidean distance $L = \texttt{JointInfo.L} > 0$ between point $\mathbf{P}_i$ on body $i$ and point $\mathbf{P}_j$ on body $j$ (modeling a rigid massless tie rod with spherical ends, removing 1 DOF). Let $\mathbf{d} = \mathbf{R}_j + \mathbf{A}_j\mathbf{P}_j - \mathbf{R}_i - \mathbf{A}_i\mathbf{P}_i$.

#### Position Constraint

Using squared distance avoids square roots and division by $\|\mathbf{d}\|$:

$$
\Phi^{\text{dist}} = \mathbf{d}^T\mathbf{d} - L^2 = 0
$$

#### Velocity & Jacobian $\mathbf{C}_{\mathbf{q}}$

Differentiating once gives $\dot{\Phi}^{\text{dist}} = 2\mathbf{d}^T\dot{\mathbf{d}} = 0$, where $\dot{\mathbf{d}} = \dot{\mathbf{R}}_j - \mathbf{A}_j\tilde{\mathbf{P}}_j\boldsymbol{\omega}'_j - \dot{\mathbf{R}}_i + \mathbf{A}_i\tilde{\mathbf{P}}_i\boldsymbol{\omega}'_i$:

$$
\mathbf{\Phi}_{\mathbf{q}_i}^{\text{dist}} = \begin{bmatrix} -2\mathbf{d}^T & +2\mathbf{d}^T\mathbf{A}_i\tilde{\mathbf{P}}_i \end{bmatrix}, \qquad
\mathbf{\Phi}_{\mathbf{q}_j}^{\text{dist}} = \begin{bmatrix} +2\mathbf{d}^T & -2\mathbf{d}^T\mathbf{A}_j\tilde{\mathbf{P}}_j \end{bmatrix}
$$

#### Acceleration & Right-Hand Side $\boldsymbol{\gamma}$

Differentiating once more gives $\ddot{\Phi}^{\text{dist}} = 2\dot{\mathbf{d}}^T\dot{\mathbf{d}} + 2\mathbf{d}^T\ddot{\mathbf{d}} = 0$. Substituting the centripetal part of $\ddot{\mathbf{d}}$ and moving all velocity terms to the RHS yields:

$$
\gamma^{\text{dist}} = -2\dot{\mathbf{d}}^T\dot{\mathbf{d}} - 2\mathbf{d}^T\left(\mathbf{A}_j\tilde{\boldsymbol{\omega}}'_j\tilde{\boldsymbol{\omega}}'_j\mathbf{P}_j - \mathbf{A}_i\tilde{\boldsymbol{\omega}}'_i\tilde{\boldsymbol{\omega}}'_i\mathbf{P}_i\right)
$$

*(Singularity note: if $L = 0$ or the two points ever coincide so $\mathbf{d} = \mathbf{0}$, the entire Jacobian row vanishes.)*

### 3.7 Universal (Hooke / Cardan) Joint — `msim::spatial::universal<T>` (`universal.h`, 4 Rows)

Recommended as future work in Chapter 6 of the 2011 thesis and fully implemented in `msim-core` (exercised in the built-in `cardan_shaft` and `spatial_slidercrank` models), a universal joint connects two shafts through a rigid cross whose yoke arms $\mathbf{s}_i = \mathbf{P}_i - \mathbf{Q}_i$ (on body $i$) and $\mathbf{s}_j = \mathbf{P}_j - \mathbf{Q}_j$ (on body $j$) intersect at the cross center $(\mathbf{P}_i, \mathbf{P}_j)$ and remain permanently perpendicular (leaving 2 rotational DOFs):

- **Rows `dex+0 .. dex+2`:** `sphericalRows(Pi, Pj)` — keeps the cross center coincident.
- **Row `dex+3`:** `perpendicular1Rows(si, sj)` — $(\mathbf{A}_i\mathbf{s}_i)^T(\mathbf{A}_j\mathbf{s}_j) = 0$ keeps the two yoke axes orthogonal.

---

## 4. Spatial Driving Constraints (`driver.h`)

All six spatial drivers in `msim-core/include/msim/3D/constraints/driver.h` contribute `jointdof = 1`, act on `Bodyi` (`Bodyj = 0`), and support both plain `(Ft, Fdt, Fddt)` function pointers and v0.7.0 `CalcContextMatrices` callbacks (`void* Context`).

### 4.1 Translational Drivers — `XDriverJoint`, `YDriverJoint`, `ZDriverJoint`

For axis $k \in \{0, 1, 2\}$ ($x, y, z$):

$$
\Phi = R_{i,k} - F(t) = 0, \qquad
\mathbf{\Phi}_{\mathbf{q}_i} = \mathbf{e}_k^T \text{ (i.e., } \texttt{Cq(dex, 6*i + k) = 1}\text{)}, \qquad
C_t = -\dot{F}(t), \qquad
C_{tt} = -\ddot{F}(t), \qquad
\gamma = +\ddot{F}(t)
$$

*(Fixes B38 and B39 corrected early bugs in `XDriverJoint` where the column index was `i * 7` instead of `i * 6` and `Qd` had the wrong sign.)*

### 4.2 Euler-Parameter Drivers — `E1DriverJoint`, `E2DriverJoint`, `E3DriverJoint`

Prescribing an orientation component directly in Euler parameters uses the constraint ($k \in \{1, 2, 3\}$):

$$
\Phi = e_{k,i} - F(t) = 0
$$

Because `msim::spatial` differentiates constraints with respect to the **body-frame angular velocity** $\boldsymbol{\omega}'_i$ rather than $\dot{\mathbf{p}}_i$, we must apply the chain rule through Lecture 1's kinematic differential equation $\dot{\mathbf{p}}_i = \frac{1}{2}\mathbf{L}_i^T\boldsymbol{\omega}'_i$!

#### Exact Jacobian Row Derivation

Recall from Lecture 1:

$$
\dot{\mathbf{p}} = \begin{bmatrix} \dot{e}_0 \\ \dot{e}_1 \\ \dot{e}_2 \\ \dot{e}_3 \end{bmatrix}
= \frac{1}{2}\mathbf{L}^T\boldsymbol{\omega}'
= \frac{1}{2}\begin{bmatrix}
-e_1 & -e_2 & -e_3 \\
 e_0 & -e_3 &  e_2 \\
 e_3 &  e_0 & -e_1 \\
-e_2 &  e_1 &  e_0
\end{bmatrix}\begin{bmatrix} \omega'_x \\ \omega'_y \\ \omega'_z \end{bmatrix}
$$

Notice that the bottom $3\times 3$ block of $\frac{1}{2}\mathbf{L}^T$ is $\frac{1}{2}(e_0\mathbf{I}_3 + \tilde{\mathbf{e}})$. Differentiating $\Phi = e_k - F(t) = 0$ once gives $\dot{e}_k - \dot{F}(t) = 0$, so $C_t = -\dot{F}(t)$ and the three angular columns (`6*i + 3..5`) of $\mathbf{C}_{\mathbf{q}}$ are precisely **row $k$ of $\frac{1}{2}\mathbf{L}^T$**:

| Driver Class | Constraint $\Phi$ | Jacobian Row on $\boldsymbol{\omega}'_i$ (`6*i + 3, 4, 5`) |
|---|---|---|
| `E1DriverJoint` | $e_1 - F(t) = 0$ | $\left[\; +\tfrac{1}{2}e_0,\;\; -\tfrac{1}{2}e_3,\;\; +\tfrac{1}{2}e_2 \;\right]$ |
| `E2DriverJoint` | $e_2 - F(t) = 0$ | $\left[\; +\tfrac{1}{2}e_3,\;\; +\tfrac{1}{2}e_0,\;\; -\tfrac{1}{2}e_1 \;\right]$ |
| `E3DriverJoint` | $e_3 - F(t) = 0$ | $\left[\; -\tfrac{1}{2}e_2,\;\; +\tfrac{1}{2}e_1,\;\; +\tfrac{1}{2}e_0 \;\right]$ |

#### Exact Acceleration RHS $\gamma$ Proof

Now differentiate $\dot{\mathbf{p}} = \frac{1}{2}\mathbf{L}(\mathbf{p})^T\boldsymbol{\omega}'$ once more with respect to time:

$$
\ddot{\mathbf{p}} = \frac{1}{2}\mathbf{L}^T\dot{\boldsymbol{\omega}}' + \frac{1}{2}\dot{\mathbf{L}}^T\boldsymbol{\omega}'
$$

Let us evaluate the velocity-quadratic term $\frac{1}{2}\dot{\mathbf{L}}^T\boldsymbol{\omega}'$ using $\dot{e}_0 = -\frac{1}{2}\mathbf{e}^T\boldsymbol{\omega}'$ and $\dot{\mathbf{e}} = \frac{1}{2}(\mathbf{e}\times\boldsymbol{\omega}' + e_0\boldsymbol{\omega}')$:

- **Scalar ($e_0$) component:**
  $$
  -\frac{1}{2}\dot{\mathbf{e}}^T\boldsymbol{\omega}' = -\frac{1}{4}\left(\underbrace{(\mathbf{e}\times\boldsymbol{\omega}')^T\boldsymbol{\omega}'}_{0} + e_0\|\boldsymbol{\omega}'\|^2\right) = -\frac{1}{4}\|\boldsymbol{\omega}'\|^2 e_0
  $$
- **Vector ($\mathbf{e}$) components:** Using the BAC–CAB identity $(\mathbf{e}\times\boldsymbol{\omega}')\times\boldsymbol{\omega}' = (\mathbf{e}^T\boldsymbol{\omega}')\boldsymbol{\omega}' - \|\boldsymbol{\omega}'\|^2\mathbf{e}$:
  $$
  \frac{1}{2}\left(\dot{\mathbf{e}}\times\boldsymbol{\omega}' + \dot{e}_0\boldsymbol{\omega}'\right)
  = \frac{1}{4}\left((\mathbf{e}\times\boldsymbol{\omega}')\times\boldsymbol{\omega}' + e_0\underbrace{(\boldsymbol{\omega}'\times\boldsymbol{\omega}')}_{\mathbf{0}} - (\mathbf{e}^T\boldsymbol{\omega}')\boldsymbol{\omega}'\right)
  = -\frac{1}{4}\|\boldsymbol{\omega}'\|^2\mathbf{e}
  $$

Combining both blocks proves the remarkable exact identity:

$$
\ddot{\mathbf{p}} = \frac{1}{2}\mathbf{L}^T\dot{\boldsymbol{\omega}}' - \frac{1}{4}\|\boldsymbol{\omega}'\|^2\mathbf{p}
$$

Taking component $k \in \{1, 2, 3\}$ in $\ddot{\Phi} = \ddot{e}_k - \ddot{F}(t) = 0$ and moving the quadratic velocity term and $-\ddot{F}(t)$ to the right-hand side yields the exact formula implemented in `driver.h` (lines 209, 274, 339):

$$
\frac{1}{2}(\mathbf{L}^T)_{k,:}\,\dot{\boldsymbol{\omega}}' = \gamma^{\text{Ek}} = \ddot{F}(t) + \frac{1}{4}\left({\omega'_x}^2 + {\omega'_y}^2 + {\omega'_z}^2\right)e_k
$$

> **Singularity & Historical Notes:**
> - **Parametrization limit:** For a single-axis rotation about axis $k$, $e_k = \sin(\theta/2)$ has $de_k/d\theta = \frac{1}{2}\cos(\theta/2) = \frac{1}{2}e_0 = 0$ at $\theta = \pi$. At that half-turn, the entire Jacobian row vanishes and the linear solver reports a singular matrix; callers must keep $|F(t)| < 1$.
> - **Upgrade over 2011 `MotionSim`:** The MATLAB thesis prototype placed a literal `1` at column $\omega'_k$ and set $\gamma = \ddot{F}$, which is inconsistent with the gradient of $C = e_k - F(t)$ and drifts at large angles. `msim-core`'s exact $\frac{1}{2}(\mathbf{L}^T)_{k,:}$ Jacobian and $+\frac{1}{4}\|\boldsymbol{\omega}'\|^2 e_k$ term are exact for arbitrary 3D rotations.

---

## 5. Why `msim-core` Does Not Need the 7th Euler-Parameter Normalization Constraint

In Section 3.6.1.6 of John Dye's 2011 thesis (and in pure Euler-parameter textbooks such as Shabana and Nikravesh's kinematic formulation), every spatial body $i$ carries an explicit scalar normalization constraint:

$$
\Phi_i^{\text{EP}} = \mathbf{p}_i^T\mathbf{p}_i - 1 = 0, \qquad
\mathbf{\Phi}_{\mathbf{q}_i}^{\text{EP}} = \begin{bmatrix} \mathbf{0}_{1\times 3} & 2\mathbf{p}_i^T \end{bmatrix}, \qquad
\gamma_i^{\text{EP}} = -2\dot{\mathbf{p}}_i^T\dot{\mathbf{p}}_i
$$

Why was that constraint mandatory in the thesis's `KinematicSim3D.m`, yet **completely absent** from `msim-core`?

| Mechanism | Pure 7-Coord Velocity Formulation (Thesis `KinematicSim3D.m`) | 6-Quasi-Velocity Formulation (`msim::spatial` Dynamics) |
|---|---|---|
| Velocity unknowns per body | 7 ($\dot{\mathbf{R}}_i \in \mathbb{R}^3$, $\dot{\mathbf{p}}_i \in \mathbb{R}^4$) | **6** ($\dot{\mathbf{R}}_i \in \mathbb{R}^3$, $\boldsymbol{\omega}'_i \in \mathbb{R}^3$) |
| Can $\dot{\mathbf{p}}_i$ point off $S^3$? | **Yes** — an unconstrained $\dot{\mathbf{p}}_i \in \mathbb{R}^4$ has a radial component along $\mathbf{p}_i$ unless constrained by $2\mathbf{p}_i^T\dot{\mathbf{p}}_i = 0$ | **No** — $\dot{\mathbf{p}}_i = \frac{1}{2}\mathbf{L}_i^T\boldsymbol{\omega}'_i$ satisfies $\mathbf{p}_i^T\dot{\mathbf{p}}_i = \frac{1}{2}(\mathbf{L}_i\mathbf{p}_i)^T\boldsymbol{\omega}'_i \equiv 0$ identically! |
| Extra rows & multipliers | $+n_b$ constraint rows, $+n_b$ Lagrange multipliers | **$0$ extra rows**, **$0$ extra multipliers** |
| Mass matrix | State-dependent $4\times 4$ $\mathbf{J}^*_i = 4\mathbf{L}_i^T\mathbf{I}'_i\mathbf{L}_i$ (rank 3 — requires $\Phi^{\text{EP}}$ to make the KKT matrix nonsingular!) | Constant, diagonal, strictly positive-definite $3\times 3$ $\mathbf{I}'_i = \operatorname{diag}(I_{xx}, I_{yy}, I_{zz})$ |

By parameterizing velocities directly in the 3-dimensional Lie algebra $\mathfrak{so}(3)$ ($\boldsymbol{\omega}'_i \in \mathbb{R}^3$) instead of ambient $\mathbb{R}^4$ ($\dot{\mathbf{p}}_i$), `msim-core` removes all $n_b$ normalization constraints and their Lagrange multipliers at the source — shrinking both the KKT system and the Schur complement $\mathbf{W}$ while naturally preserving $\|\mathbf{p}_i\|_2 = 1$ to better than $10^{-8}$ under RK4.

---

**Previous:** [Lecture 2: Planar Holonomic & Driving Constraints (2D)](02-planar-constraints.md) | **Next Lecture:** [Lecture 4: Kinematic Analysis & Inverse Dynamics](04-kinematic-analysis.md)
