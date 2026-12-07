# Lecture 5: Multibody Dynamics, Quasi-Velocities & Force Elements

*Part of the [`msim-core` Theory & Engine Course](index.md) · Previous: [Lecture 4: Kinematic Analysis & Inverse Dynamics](04-kinematic-analysis.md) · Next: [Lecture 6: DAE Solvers, Stabilization & Schur Reduction](06-dae-solvers-and-stabilization.md)*

---

## 1. Learning Objectives & Context

In [Lecture 4](04-kinematic-analysis.md), every degree of freedom was prescribed by kinematic drivers, leaving zero net degrees of freedom ($\mathrm{DOF} = 0$) and turning motion analysis into a sequence of algebraic position, velocity, and acceleration solves. Real mechanical systems—pendulums, linkages under gravity, vehicle suspensions, robotic manipulators, and spinning gyroscopes—have **positive degrees of freedom** ($\mathrm{DOF} > 0$). Their motion is not prescribed; it emerges from Newton–Euler dynamics driven by applied forces, compliant elements, and kinematic joint constraints.

By the end of this lecture, you will be able to:

1. Derive the constrained equations of motion from **D'Alembert's principle of virtual work** and **Lagrange multipliers** in both planar (2D) and spatial (3D) settings.
2. Derive the **spatial Newton–Euler rotational equations** in body-fixed principal coordinates, including the quadratic gyroscopic torque $\tilde{\boldsymbol{\omega}}'_i \mathbf{J}'_i \boldsymbol{\omega}'_i$.
3. Explain—both mathematically and architecturally—why the textbook 7-coordinate Euler-parameter inertia matrix $\mathbf{J}^*_i = 4\mathbf{L}_i^T \mathbf{J}'_i \mathbf{L}_i$ is structurally singular, and why `msim-core` adopts the **6-quasi-velocity formulation** ($\mathbf{v}_i = [\dot{\mathbf{R}}_i^T, {\boldsymbol{\omega}'_i}^T]^T$) with direct quaternion integration $\dot{\mathbf{p}}_i = \frac{1}{2}\mathbf{L}_i^T \boldsymbol{\omega}'_i$.
4. Interpret the Lagrange multipliers $\boldsymbol{\lambda}$ physically and map $-\mathbf{C}_q^T \boldsymbol{\lambda}$ to per-joint reaction forces and moments.
5. Derive the exact generalized forces and moments of 2D and 3D **Spring–Damper–Actuator (SDA)** elements, verify their energy conservation, and trace how external forces (gravity, `msim-gui` force models, and flexible FEM couplings) enter the dynamic solver.

> **Theoretical Lineage:** This lecture follows Chapter 4 of John Dye's 2011 Wichita State University M.S. thesis (*Development and Application of Computational Dynamic and Kinematic Constrained Multi-Body System Simulations in Matlab*, advised by Dr. Hamid M. Lankarani), which builds on Nikravesh (1988, 2008), Lankarani's lecture notes (2010), Haug (1989), and Shabana (2010). Every equation is cross-referenced to its exact C++20 implementation in `msim-core` (`v0.7.1`).

---

## 2. First-Principles Derivation: Virtual Work & Constrained Equations of Motion

### 2.1 Unconstrained Planar Newton–Euler Equations

Consider a system of $n_b$ rigid bodies moving in the $xy$-plane. As established in [Lecture 1](01-rigid-body-kinematics.md), each body $i \in \{0, \dots, n_b - 1\}$ has its local origin placed at its **center of gravity (CG)** and is described by three Cartesian generalized coordinates:

$$
\mathbf{q}_i = \begin{bmatrix} x_i \\ y_i \\ \phi_i \end{bmatrix} \in \mathbb{R}^3, \qquad \dot{\mathbf{q}}_i = \begin{bmatrix} \dot{x}_i \\ \dot{y}_i \\ \dot{\phi}_i \end{bmatrix}, \qquad \ddot{\mathbf{q}}_i = \begin{bmatrix} \ddot{x}_i \\ \ddot{y}_i \\ \ddot{\phi}_i \end{bmatrix}
$$

Because the body frame origin coincides with the CG, translational and rotational inertia decouple completely. Newton's second law for translation and Euler's law for planar rotation about the $+z$-axis yield:

$$
m_i \ddot{x}_i = F_{x,i}, \qquad m_i \ddot{y}_i = F_{y,i}, \qquad J_i \ddot{\phi}_i = \tau_{z,i}
$$

where $m_i$ is the mass, $J_i$ is the centroidal mass moment of inertia about the $z$-axis, $\mathbf{F}_i = [F_{x,i}, F_{y,i}]^T$ is the net externally applied force in the global frame, and $\tau_{z,i}$ is the net externally applied moment about the CG. In matrix form for body $i$:

$$
\mathbf{M}_i \ddot{\mathbf{q}}_i = \mathbf{Q}_{e,i}, \qquad \mathbf{M}_i = \begin{bmatrix} m_i & 0 & 0 \\ 0 & m_i & 0 \\ 0 & 0 & J_i \end{bmatrix}, \qquad \mathbf{Q}_{e,i} = \begin{bmatrix} F_{x,i} \\ F_{y,i} \\ \tau_{z,i} \end{bmatrix}
$$

Assembling all $n_b$ bodies into global vectors of dimension $B = 3 n_b$ gives the unconstrained equations of motion:

$$
\mathbf{M}\ddot{\mathbf{q}} = \mathbf{Q}_e, \qquad \mathbf{M} = \operatorname{diag}(\mathbf{M}_0, \mathbf{M}_1, \dots, \mathbf{M}_{n_b - 1}) \in \mathbb{R}^{B \times B}
$$

### 2.2 D'Alembert's Principle of Virtual Work & Lagrange Multipliers

Now couple the bodies with $J$ scalar holonomic kinematic constraints:

$$
\mathbf{C}(\mathbf{q}, t) = \mathbf{0} \in \mathbb{R}^J
$$

Let $\delta\mathbf{q} \in \mathbb{R}^B$ be an infinitesimal **virtual displacement**—a hypothetical perturbation of the configuration at a *frozen* instant of time ($\delta t = 0$). For $\delta\mathbf{q}$ to be **kinematically admissible** (consistent with all joints), the first-order variation of $\mathbf{C}(\mathbf{q}, t)$ must vanish:

$$
\delta\mathbf{C} = \frac{\partial \mathbf{C}}{\partial \mathbf{q}}\,\delta\mathbf{q} = \mathbf{C}_q\,\delta\mathbf{q} = \mathbf{0}
$$

Assuming ideal (workless) kinematic joints, the constraint reaction forces $\mathbf{Q}_c$ perform **zero net virtual work** along every kinematically admissible virtual displacement:

$$
\delta W_c = \delta\mathbf{q}^T \mathbf{Q}_c = 0 \qquad \forall\,\delta\mathbf{q} \in \ker(\mathbf{C}_q)
$$

By **D'Alembert's principle**, the total virtual work of the inertial forces ($-\mathbf{M}\ddot{\mathbf{q}}$), externally applied forces ($\mathbf{Q}_e$), and constraint forces ($\mathbf{Q}_c$) vanishes for every virtual displacement. Restricting to admissible $\delta\mathbf{q} \in \ker(\mathbf{C}_q)$ eliminates $\mathbf{Q}_c$:

$$
\delta\mathbf{q}^T \left(\mathbf{M}\ddot{\mathbf{q}} - \mathbf{Q}_e\right) = 0 \qquad \forall\,\delta\mathbf{q} \text{ such that } \mathbf{C}_q\,\delta\mathbf{q} = \mathbf{0}
$$

Now invoke the Fundamental Theorem of Linear Algebra: the orthogonal complement of the null space $\ker(\mathbf{C}_q)$ is the row space $\operatorname{range}(\mathbf{C}_q^T)$. Because $(\mathbf{M}\ddot{\mathbf{q}} - \mathbf{Q}_e)$ is orthogonal to every vector in $\ker(\mathbf{C}_q)$, it must lie in $\operatorname{range}(\mathbf{C}_q^T)$. Therefore, there exists a vector of **Lagrange multipliers** $\boldsymbol{\lambda} \in \mathbb{R}^J$ such that:

$$
\mathbf{M}\ddot{\mathbf{q}} - \mathbf{Q}_e = -\mathbf{C}_q^T \boldsymbol{\lambda}
$$

Rearranging yields the fundamental **constrained equations of motion** (Thesis Eq. 4.7):

$$
\mathbf{M}\ddot{\mathbf{q}} + \mathbf{C}_q^T \boldsymbol{\lambda} = \mathbf{Q}_e
$$

Comparing with Newton's law $\mathbf{M}\ddot{\mathbf{q}} = \mathbf{Q}_e + \mathbf{Q}_c$ immediately identifies the **generalized constraint force vector**:

$$
\mathbf{Q}_c = -\mathbf{C}_q^T \boldsymbol{\lambda}
$$

> **Sign Convention Check:** The minus sign in $\mathbf{Q}_c = -\mathbf{C}_q^T \boldsymbol{\lambda}$ is a deliberate convention shared by Nikravesh (1988), John Dye's 2011 thesis (Ch. 4.1.2), and `msim-core` (`include/msim/results.h`). Moving $+\mathbf{C}_q^T \boldsymbol{\lambda}$ to the left-hand side makes the augmented matrix **symmetric**, which is essential for the Schur complement factorization in [Lecture 6](06-dae-solvers-and-stabilization.md).

### 2.3 The Augmented System of Equations

We now have $B$ differential equations in $B + J$ unknowns ($\ddot{\mathbf{q}} \in \mathbb{R}^B$ and $\boldsymbol{\lambda} \in \mathbb{R}^J$). To close the system at the acceleration level, we append the $J$ twice-differentiated kinematic constraint equations derived in [Lecture 2](02-planar-constraints.md) and [Lecture 3](03-spatial-constraints.md):

$$
\mathbf{C}_q \ddot{\mathbf{q}} = \boldsymbol{\gamma} \equiv -(\mathbf{C}_q \dot{\mathbf{q}})_q \dot{\mathbf{q}} - 2\mathbf{C}_{qt}\dot{\mathbf{q}} - \mathbf{C}_{tt}
$$

Stacking both blocks produces the $(B + J) \times (B + J)$ **augmented KKT (Karush–Kuhn–Tucker) system** (Thesis Eq. 4.8):

$$
\begin{bmatrix}
\mathbf{M} & \mathbf{C}_q^T \\
\mathbf{C}_q & \mathbf{0}
\end{bmatrix}
\begin{bmatrix}
\ddot{\mathbf{q}} \\
\boldsymbol{\lambda}
\end{bmatrix}
=
\begin{bmatrix}
\mathbf{Q}_e \\
\boldsymbol{\gamma}
\end{bmatrix}
$$

In [Lecture 6](06-dae-solvers-and-stabilization.md), we will replace $\boldsymbol{\gamma}$ with the Baumgarte-stabilized right-hand side $\boldsymbol{\gamma}^*$ to prevent numerical constraint drift, and solve this saddle-point system efficiently via its Schur complement.

---

## 3. Spatial Newton–Euler Equations in Body-Local Coordinates

In three dimensions, translational dynamics remain identical in form to the planar case, while rotational dynamics acquire a nonlinear **gyroscopic coupling** term because the body-fixed inertia tensor rotates with the body.

### 3.1 Translational Equation (Global Frame)

For rigid body $i$ with mass $m_i$ and CG position $\mathbf{R}_i = [x_i, y_i, z_i]^T$ expressed in the global inertial frame:

$$
m_i \ddot{\mathbf{R}}_i = \mathbf{F}_i
$$

where $\mathbf{F}_i \in \mathbb{R}^3$ is the sum of all externally applied forces (gravity weight, spring–damper forces, actuator forces) expressed in global coordinates.

### 3.2 Rotational Equation (Body-Fixed Principal Axes)

In the global inertial frame, Euler's law of rotational motion states that the rate of change of angular momentum $\mathbf{H}_i = \mathbf{J}_i \boldsymbol{\omega}_i$ equals the net applied moment $\mathbf{n}_i$ about the CG:

$$
\frac{d}{dt}\left(\mathbf{J}_i \boldsymbol{\omega}_i\right) = \mathbf{n}_i
$$

Here $\mathbf{J}_i = \mathbf{A}_i \mathbf{J}'_i \mathbf{A}_i^T$ is **time-varying** in the global frame because the rotation matrix $\mathbf{A}_i(t)$ evolves continuously. Expressing the equation in the body-fixed frame avoids differentiating $\mathbf{J}_i$ directly. Substituting $\boldsymbol{\omega}_i = \mathbf{A}_i \boldsymbol{\omega}'_i$, $\mathbf{H}_i = \mathbf{A}_i \mathbf{J}'_i \boldsymbol{\omega}'_i$, and $\dot{\mathbf{A}}_i = \mathbf{A}_i \tilde{\boldsymbol{\omega}}'_i$:

$$
\frac{d}{dt}\left(\mathbf{A}_i \mathbf{J}'_i \boldsymbol{\omega}'_i\right) = \dot{\mathbf{A}}_i \mathbf{J}'_i \boldsymbol{\omega}'_i + \mathbf{A}_i \mathbf{J}'_i \dot{\boldsymbol{\omega}}'_i = \mathbf{A}_i \left(\mathbf{J}'_i \dot{\boldsymbol{\omega}}'_i + \tilde{\boldsymbol{\omega}}'_i \mathbf{J}'_i \boldsymbol{\omega}'_i\right) = \mathbf{n}_i
$$

Left-multiplying by $\mathbf{A}_i^T$ (orthogonal: $\mathbf{A}_i^T \mathbf{A}_i = \mathbf{I}_3$) gives **Euler's rotational equations in body-fixed coordinates** (Thesis Eq. 4.5):

$$
\mathbf{J}'_i \dot{\boldsymbol{\omega}}'_i + \tilde{\boldsymbol{\omega}}'_i \mathbf{J}'_i \boldsymbol{\omega}'_i = \mathbf{n}'_i
$$

where:

- $\boldsymbol{\omega}'_i = [\omega'_{x,i}, \omega'_{y,i}, \omega'_{z,i}]^T$ is the angular velocity expressed in body $i$'s local frame,
- $\mathbf{n}'_i = \mathbf{A}_i^T \mathbf{n}_i$ is the net externally applied torque expressed in body $i$'s local frame,
- $\mathbf{J}'_i = \operatorname{diag}(I_{xx,i}, I_{yy,i}, I_{zz,i})$ is the **constant diagonal** inertia tensor (assuming the body's local axes are aligned with its principal axes of inertia, so all products of inertia vanish), and
- $\tilde{\boldsymbol{\omega}}'_i \mathbf{J}'_i \boldsymbol{\omega}'_i = \boldsymbol{\omega}'_i \times (\mathbf{J}'_i \boldsymbol{\omega}'_i)$ is the **gyroscopic (Euler) torque**.

Moving the gyroscopic term to the right-hand side isolates the linear acceleration term $\mathbf{J}'_i \dot{\boldsymbol{\omega}}'_i$:

$$
\mathbf{J}'_i \dot{\boldsymbol{\omega}}'_i = \mathbf{n}'_i - \tilde{\boldsymbol{\omega}}'_i \mathbf{J}'_i \boldsymbol{\omega}'_i = \mathbf{A}_i^T \boldsymbol{\tau}_i + \mathbf{n}'_{\text{SDA}, i} - \tilde{\boldsymbol{\omega}}'_i \mathbf{J}'_i \boldsymbol{\omega}'_i
$$

Written out component-by-component for a principal-axis body, the gyroscopic RHS $-\tilde{\boldsymbol{\omega}}'_i \mathbf{J}'_i \boldsymbol{\omega}'_i$ is:

$$
-\tilde{\boldsymbol{\omega}}'_i \mathbf{J}'_i \boldsymbol{\omega}'_i =
\begin{bmatrix}
(I_{yy,i} - I_{zz,i})\,\omega'_{y,i}\,\omega'_{z,i} \\
(I_{zz,i} - I_{xx,i})\,\omega'_{z,i}\,\omega'_{x,i} \\
(I_{xx,i} - I_{yy,i})\,\omega'_{x,i}\,\omega'_{y,i}
\end{bmatrix}
$$

Notice an immediate physical check: for a spherically symmetric body ($I_{xx} = I_{yy} = I_{zz}$), all three components vanish identically. For an asymmetric body (such as a tennis racket or the `spatial_pendulum` in `msim-core`), this term drives precession, nutation, and the Dzhanibekov intermediate-axis instability.

> **Theory-to-Code Note (`msim::spatial::body` & Open Bug B43):** In `msim-core/include/msim/3D/Body.h`, each body stores `Mass` ($m_i$), `Inertia` ($[I_{xx,i}, I_{yy,i}, I_{zz,i}]^T$), `Forces` (world-frame $\mathbf{F}_i$), `Torques` (world-frame $\boldsymbol{\tau}_i$), and `AngularVelocity` (initial **body-frame** $\boldsymbol{\omega}'_{i,0}$). In `msim-core/src/3D/simenvironment.cpp` (`odefunspat`), the loop computing $\mathbf{A}_i^T \boldsymbol{\tau}_i - \tilde{\boldsymbol{\omega}}'_i \mathbf{J}'_i \boldsymbol{\omega}'_i$ currently starts at `idx = 1` rather than `idx = 0` (**Open Bug B43**). When body `0` is a fixed ground body (the standard convention in all built-in models), B43 has zero effect; if body `0` is a free spinning body, its `Torques` are interpreted in body coordinates and its gyroscopic term is omitted. See [Lecture 7](07-software-architecture-and-api.md#6-known-implementation-notes-and-edge-cases) for full details.

---

## 4. Pedagogical Masterclass: 7-Coordinate Euler-Parameter Formulation vs. Modern `msim-core` 6-Quasi-Velocity Formulation

One of the most illuminating architectural decisions in spatial multibody dynamics is how rotational velocities and accelerations are parameterized inside the equations of motion. Most graduate textbooks (Nikravesh 1988, Haug 1989, Shabana 2010) introduce **two** spatial formulations:

1. The **7-coordinate Euler-parameter velocity formulation** ($\dot{\mathbf{q}}_i = [\dot{\mathbf{R}}_i^T, \dot{\mathbf{p}}_i^T]^T$), and
2. The **6-quasi-velocity Newton–Euler formulation** ($\mathbf{v}_i = [\dot{\mathbf{R}}_i^T, {\boldsymbol{\omega}'_i}^T]^T$).

Understanding *why* the first leads to a singular $4\times 4$ inertia block and *how* the second eliminates that singularity makes the entire architecture of `msim-core` click into place.

### 4.1 Derivation of the 7-Coordinate Euler-Parameter Formulation

Suppose we insist on keeping $\mathbf{q}_i = [\mathbf{R}_i^T, \mathbf{p}_i^T]^T \in \mathbb{R}^7$ as both the position *and* velocity coordinate vector, so that $\dot{\mathbf{q}}_i = [\dot{\mathbf{R}}_i^T, \dot{\mathbf{p}}_i^T]^T$ and $\ddot{\mathbf{q}}_i = [\ddot{\mathbf{R}}_i^T, \ddot{\mathbf{p}}_i^T]^T$. Recall the Euler-parameter kinematic identities from [Lecture 1](01-rigid-body-kinematics.md):

$$
\boldsymbol{\omega}'_i = 2\mathbf{L}_i \dot{\mathbf{p}}_i, \qquad \delta\boldsymbol{\pi}'_i = 2\mathbf{L}_i \delta\mathbf{p}_i, \qquad \mathbf{L}_i \mathbf{p}_i = \mathbf{0}, \qquad \dot{\mathbf{L}}_i \dot{\mathbf{p}}_i = \mathbf{0}
$$

where $\delta\boldsymbol{\pi}'_i$ is the infinitesimal virtual rotation vector in body $i$'s local frame and $\mathbf{L}_i(\mathbf{p}_i) = [-\mathbf{e}_i,\; -\tilde{\mathbf{e}}_i + e_{0,i}\mathbf{I}_3] \in \mathbb{R}^{3\times 4}$. Differentiating $\boldsymbol{\omega}'_i = 2\mathbf{L}_i \dot{\mathbf{p}}_i$ with respect to time yields:

$$
\dot{\boldsymbol{\omega}}'_i = 2\dot{\mathbf{L}}_i \dot{\mathbf{p}}_i + 2\mathbf{L}_i \ddot{\mathbf{p}}_i = 2\mathbf{L}_i \ddot{\mathbf{p}}_i
$$

Substituting $\delta\boldsymbol{\pi}'_i = 2\mathbf{L}_i \delta\mathbf{p}_i$, $\boldsymbol{\omega}'_i = 2\mathbf{L}_i \dot{\mathbf{p}}_i$, and $\dot{\boldsymbol{\omega}}'_i = 2\mathbf{L}_i \ddot{\mathbf{p}}_i$ into the rotational virtual work statement $\delta{\boldsymbol{\pi}'_i}^T (\mathbf{J}'_i \dot{\boldsymbol{\omega}}'_i + \tilde{\boldsymbol{\omega}}'_i \mathbf{J}'_i \boldsymbol{\omega}'_i - \mathbf{n}'_i) = 0$ gives:

$$
\delta\mathbf{p}_i^T \left[ 4\mathbf{L}_i^T \mathbf{J}'_i \mathbf{L}_i\,\ddot{\mathbf{p}}_i + 2\mathbf{L}_i^T \tilde{\boldsymbol{\omega}}'_i \mathbf{J}'_i (2\mathbf{L}_i \dot{\mathbf{p}}_i) - 2\mathbf{L}_i^T \mathbf{n}'_i \right] = 0
$$

With $\mathbf{L}_i(\mathbf{p}_i) = [-\mathbf{e}_i,\; -\tilde{\mathbf{e}}_i + e_{0,i}\mathbf{I}_3]$ and $\boldsymbol{\omega}'_i = 2\mathbf{L}_i \dot{\mathbf{p}}_i$, direct multiplication yields $\mathbf{L}_i \dot{\mathbf{L}}_i^T = +\frac{1}{2}\tilde{\boldsymbol{\omega}}'_i$ (equivalently $\dot{\mathbf{L}}_i \mathbf{L}_i^T = -\frac{1}{2}\tilde{\boldsymbol{\omega}}'_i$). Left-multiplying by $\mathbf{L}_i^T$ and using $\mathbf{L}_i^T \mathbf{L}_i = \mathbf{I}_4 - \mathbf{p}_i \mathbf{p}_i^T$ together with $\dot{\mathbf{L}}_i \mathbf{p}_i = -\mathbf{L}_i \dot{\mathbf{p}}_i$ gives:

$$
\mathbf{L}_i^T \tilde{\boldsymbol{\omega}}'_i = 2\mathbf{L}_i^T \mathbf{L}_i \dot{\mathbf{L}}_i^T = 2\dot{\mathbf{L}}_i^T - 2\mathbf{p}_i(\dot{\mathbf{L}}_i \mathbf{p}_i)^T = 2\dot{\mathbf{L}}_i^T + \mathbf{p}_i {\boldsymbol{\omega}'_i}^T
$$

In virtual work, the $\mathbf{p}_i {\boldsymbol{\omega}'_i}^T$ component vanishes along admissible Euler-parameter variations ($\delta\mathbf{p}_i^T \mathbf{p}_i = 0$) and is absorbed into the normalization multiplier term $2\mathbf{p}_i \lambda_{p,i}$. The remaining left-hand-side gyroscopic term $4\mathbf{L}_i^T \tilde{\boldsymbol{\omega}}'_i \mathbf{J}'_i \mathbf{L}_i \dot{\mathbf{p}}_i$ therefore simplifies to $+8\dot{\mathbf{L}}_i^T \mathbf{J}'_i \mathbf{L}_i \dot{\mathbf{p}}_i = -8\dot{\mathbf{L}}_i^T \mathbf{J}'_i \dot{\mathbf{L}}_i \mathbf{p}_i$. Defining the **Euler-parameter inertia matrix** $\mathbf{J}^*_i \in \mathbb{R}^{4\times 4}$ and generalized torque $\mathbf{n}^*_i \in \mathbb{R}^4$:

$$
\mathbf{J}^*_i = 4\mathbf{L}_i^T \mathbf{J}'_i \mathbf{L}_i, \qquad \mathbf{n}^*_i = 2\mathbf{L}_i^T \mathbf{n}'_i
$$

and moving the gyroscopic term to the right-hand side, we arrive at the 4-coordinate Euler-parameter rotational equation of motion:

$$
\mathbf{J}^*_i \ddot{\mathbf{p}}_i + \mathbf{C}_{p,i}^T \boldsymbol{\lambda} + 2\mathbf{p}_i \lambda_{p,i} = \mathbf{n}^*_i + 8\dot{\mathbf{L}}_i^T \mathbf{J}'_i \dot{\mathbf{L}}_i \mathbf{p}_i = \mathbf{n}^*_i - 8\dot{\mathbf{L}}_i^T \mathbf{J}'_i \mathbf{L}_i \dot{\mathbf{p}}_i
$$

#### Why $\mathbf{J}^*_i$ Is Structurally Singular (and Computationally Expensive)

Multiply $\mathbf{J}^*_i$ on the right by the Euler-parameter vector $\mathbf{p}_i$:

$$
\mathbf{J}^*_i \mathbf{p}_i = 4\mathbf{L}_i^T \mathbf{J}'_i \underbrace{\left(\mathbf{L}_i \mathbf{p}_i\right)}_{\mathbf{0}} = \mathbf{0}
$$

Because $\mathbf{p}_i \neq \mathbf{0}$ (in fact $\|\mathbf{p}_i\|_2 = 1$), $\mathbf{p}_i$ always lies in the null space of $\mathbf{J}^*_i$! Consequently:

1. **$\mathbf{J}^*_i$ is strictly singular** ($\operatorname{rank}(\mathbf{J}^*_i) = 3 < 4$, $\det(\mathbf{J}^*_i) = 0$) at every instant of time.
2. **$\mathbf{M}^{-1}$ does not exist!** You cannot form the Schur complement $\mathbf{W} = \mathbf{C}_q \mathbf{M}^{-1} \mathbf{C}_q^T$ without first regularizing $\mathbf{J}^*_i$ or factoring the full indefinite $(7n_b + J + n_b) \times (7n_b + J + n_b)$ KKT matrix.
3. **Extra constraints and multipliers are mandatory:** Every single body requires an explicit unit-norm constraint $\Phi_{p,i} = \mathbf{p}_i^T \mathbf{p}_i - 1 = 0$ (contributing Jacobian row $2\mathbf{p}_i^T$, acceleration RHS $-2\dot{\mathbf{p}}_i^T\dot{\mathbf{p}}_i$, and an extra Lagrange multiplier $\lambda_{p,i}$) solely to supply the missing 4th dimension orthogonal to $\operatorname{range}(\mathbf{L}_i^T)$.
4. **Dense, state-dependent mass matrix:** $\mathbf{J}^*_i(\mathbf{p}_i)$ is a full $4\times 4$ matrix that changes at every RK4 stage and must be recomputed from scratch.

### 4.2 The Modern `msim-core` 6-Quasi-Velocity Formulation

Both John Dye's 2011 MATLAB dynamic solver (`DynamicSim3D.m` / `RKCalcDyn3D.m`) and modern `msim-core` (`msim::spatial`) avoid every single drawback of $\mathbf{J}^*_i$ by decoupling the **position parameterization** (7 Euler-parameter coordinates per body) from the **velocity parameterization** (6 quasi-velocities per body):

- **Position vector** (`coord.q`, dimension $7n_b$):
  $$
  \mathbf{q}_i = \begin{bmatrix} \mathbf{R}_i \\ \mathbf{p}_i \end{bmatrix} = \begin{bmatrix} x_i & y_i & z_i & e_{0,i} & e_{1,i} & e_{2,i} & e_{3,i} \end{bmatrix}^T \in \mathbb{R}^7
  $$
- **Quasi-velocity vector** (`coord.qd`, dimension $6n_b$):
  $$
  \mathbf{v}_i = \begin{bmatrix} \dot{\mathbf{R}}_i \\ \boldsymbol{\omega}'_i \end{bmatrix} = \begin{bmatrix} \dot{x}_i & \dot{y}_i & \dot{z}_i & \omega'_{x,i} & \omega'_{y,i} & \omega'_{z,i} \end{bmatrix}^T \in \mathbb{R}^6
  $$
- **Quasi-acceleration vector** (`ANS(0 .. 6n_b - 1)`, dimension $6n_b$):
  $$
  \dot{\mathbf{v}}_i = \begin{bmatrix} \ddot{\mathbf{R}}_i \\ \dot{\boldsymbol{\omega}}'_i \end{bmatrix} \in \mathbb{R}^6
  $$

Why are the components of $\boldsymbol{\omega}'_i$ called **quasi-velocities** (or non-holonomic generalized speeds)? Because there is *no* triplet of scalar angle coordinates whose time derivative equals $\boldsymbol{\omega}'_i$; instead, $\boldsymbol{\omega}'_i$ is related to the true coordinate derivative $\dot{\mathbf{p}}_i$ by the non-integrable kinematic differential equation:

$$
\dot{\mathbf{p}}_i = \frac{1}{2}\mathbf{L}_i(\mathbf{p}_i)^T \boldsymbol{\omega}'_i = \frac{1}{2}
\begin{bmatrix}
-e_{1,i} & -e_{2,i} & -e_{3,i} \\
e_{0,i} & -e_{3,i} & e_{2,i} \\
e_{3,i} & e_{0,i} & -e_{1,i} \\
-e_{2,i} & e_{1,i} & e_{0,i}
\end{bmatrix}
\begin{bmatrix}
\omega'_{x,i} \\
\omega'_{y,i} \\
\omega'_{z,i}
\end{bmatrix}
$$

And because every virtual displacement of body $i$ is parameterized by $\delta\mathbf{z}_i = [\delta\mathbf{R}_i^T, \delta{\boldsymbol{\pi}'_i}^T]^T \in \mathbb{R}^6$, the constraint Jacobian $\mathbf{C}_q \in \mathbb{R}^{J \times 6n_b}$ maps $\mathbf{v} \mapsto \dot{\mathbf{C}}$ directly via $\dot{\mathbf{C}} = \mathbf{C}_q \mathbf{v} + \mathbf{C}_t$ (as derived in [Lecture 3](03-spatial-constraints.md)).

Look at what happens to the constrained equations of motion:

$$
\underbrace{
\begin{bmatrix}
m_i \mathbf{I}_3 & \mathbf{0} \\
\mathbf{0} & \mathbf{J}'_i
\end{bmatrix}
}_{\mathbf{M}_i}
\begin{bmatrix}
\ddot{\mathbf{R}}_i \\
\dot{\boldsymbol{\omega}}'_i
\end{bmatrix}
+ \mathbf{C}_{q,i}^T \boldsymbol{\lambda}
=
\begin{bmatrix}
\mathbf{F}_i \\
\mathbf{A}_i^T \boldsymbol{\tau}_i + \mathbf{n}'_{\text{SDA}, i} - \tilde{\boldsymbol{\omega}}'_i \mathbf{J}'_i \boldsymbol{\omega}'_i
\end{bmatrix}
$$

Every advantage compounds simultaneously:

1. **Strictly diagonal, constant, positive-definite mass matrix:** $\mathbf{M} = \operatorname{diag}(m_0, m_0, m_0, I_{xx,0}, I_{yy,0}, I_{zz,0}, \dots) \in \mathbb{R}^{6n_b \times 6n_b}$. Inverting $\mathbf{M}$ takes $6n_b$ scalar reciprocals, directly enabling the SPD Schur complement solver $\mathbf{W} = \mathbf{C}_q \mathbf{M}^{-1} \mathbf{C}_q^T$ in [Lecture 6](06-dae-solvers-and-stabilization.md).
2. **No Euler-parameter normalization constraints in the KKT matrix:** Because $\mathbf{p}_i^T \dot{\mathbf{p}}_i = \frac{1}{2}(\mathbf{L}_i \mathbf{p}_i)^T \boldsymbol{\omega}'_i = 0$ identically, the continuous ODE preserves $\|\mathbf{p}_i\|_2 = 1$ automatically! Dropping $n_b$ velocity coordinates and $n_b$ normalization rows shrinks the augmented KKT dimension by $2 n_b$.
3. **Direct ODE state assembly:** Stacking $\mathbf{q} \in \mathbb{R}^{7n_b}$ and $\mathbf{v} \in \mathbb{R}^{6n_b}$ into a single $13 n_b$-dimensional state vector $\mathbf{Y}$ lets `ml::RK4::Step` integrate both positions and quasi-velocities in one pass:

$$
\mathbf{Y} = \begin{bmatrix} \mathbf{q} \\ \mathbf{v} \end{bmatrix} \in \mathbb{R}^{13 n_b}, \qquad
\dot{\mathbf{Y}} =
\begin{bmatrix}
\left\{\dot{\mathbf{R}}_i,\; \frac{1}{2}\mathbf{L}_i^T \boldsymbol{\omega}'_i\right\}_{i=0}^{n_b - 1} \\
\left\{\ddot{\mathbf{R}}_i,\; \dot{\boldsymbol{\omega}}'_i\right\}_{i=0}^{n_b - 1}
\end{bmatrix}
\in \mathbb{R}^{13 n_b}
$$

4. **Gyroscopic completeness over the 2011 MATLAB prototype:** While the thesis prose (Eq. 4.5) correctly derived $\mathbf{n}' = \mathbf{J}\dot{\boldsymbol{\omega}}' + \tilde{\boldsymbol{\omega}}'\mathbf{J}\boldsymbol{\omega}'$, the original MATLAB script `RKCalcDyn3D.m` omitted the $-\tilde{\boldsymbol{\omega}}'\mathbf{J}\boldsymbol{\omega}'$ term from `Qe`. Modern `msim-core` restores the exact gyroscopic torque inside `odefunspat` (`src/3D/simenvironment.cpp:151-167`, for $i \ge 1$).

### 4.3 Side-by-Side Comparison

| Property | 7-Coordinate Euler-Parameter Formulation ($\dot{\mathbf{p}}_i$) | `msim-core` 6-Quasi-Velocity Formulation ($\boldsymbol{\omega}'_i$) |
|---|---|---|
| Position coordinates / body | $7$ ($[\mathbf{R}_i; \mathbf{p}_i]$) | $7$ ($[\mathbf{R}_i; \mathbf{p}_i]$) |
| Velocity coordinates / body | $7$ ($[\dot{\mathbf{R}}_i; \dot{\mathbf{p}}_i]$) | $6$ ($[\dot{\mathbf{R}}_i; \boldsymbol{\omega}'_i]$) |
| ODE state vector $\mathbf{Y}$ size | $14 n_b$ | $13 n_b$ |
| Rotational inertia block | $\mathbf{J}^*_i = 4\mathbf{L}_i^T \mathbf{J}'_i \mathbf{L}_i$ ($4\times 4$, dense, state-dependent, **singular**) | $\mathbf{J}'_i = \operatorname{diag}(I_{xx}, I_{yy}, I_{zz})$ ($3\times 3$, **constant, diagonal, SPD**) |
| $\mathbf{M}^{-1}$ for Schur complement | Does not exist without regularization | Trivial ($6n_b$ scalar reciprocals) |
| Explicit $\mathbf{p}_i^T \mathbf{p}_i - 1 = 0$ rows | Required ($n_b$ extra rows + $n_b$ extra multipliers) | Not needed ($\mathbf{p}_i^T \dot{\mathbf{p}}_i = 0$ identically via $\dot{\mathbf{p}}_i = \frac{1}{2}\mathbf{L}_i^T \boldsymbol{\omega}'_i$) |
| Gyroscopic / quadratic inertia RHS | $+8\dot{\mathbf{L}}_i^T \mathbf{J}'_i \dot{\mathbf{L}}_i \mathbf{p}_i$ (equivalently $-8\dot{\mathbf{L}}_i^T \mathbf{J}'_i \mathbf{L}_i \dot{\mathbf{p}}_i$) | $-\tilde{\boldsymbol{\omega}}'_i \mathbf{J}'_i \boldsymbol{\omega}'_i$ |
| Constraint Jacobian $\mathbf{C}_q$ size | $(J + n_b) \times 7 n_b$ | $J \times 6 n_b$ |
| `msim-core` implementation | Not used in dynamics | `msim-core/src/3D/simenvironment.cpp` (`odefunspat`) |

---

## 5. Physical Meaning of Lagrange Multipliers & Joint Reaction Forces

Once the KKT system is solved for $\boldsymbol{\lambda} \in \mathbb{R}^J$, what do the numerical entries of $\boldsymbol{\lambda}$ physically represent?

Recall that the total generalized constraint force acting **on** the bodies is:

$$
\mathbf{Q}_c = -\mathbf{C}_q^T \boldsymbol{\lambda} \in \mathbb{R}^B
$$

Because every joint $k$ contributes a contiguous block of constraint rows $r_k \dots r_{k+1} - 1$ (recorded in `Results::JointRows`) and writes nonzero Jacobian entries *only* in the columns of its connected bodies `Bodyi` and `Bodyj`, the sum decomposes cleanly per joint:

$$
\mathbf{Q}_{c, i}^{(k)} = -\left(\mathbf{C}_{q, [r_k:r_{k+1}),\, i}\right)^T \boldsymbol{\lambda}_{[r_k:r_{k+1})}, \qquad
\mathbf{Q}_{c, j}^{(k)} = -\left(\mathbf{C}_{q, [r_k:r_{k+1}),\, j}\right)^T \boldsymbol{\lambda}_{[r_k:r_{k+1})}
$$

### Worked Verification: 3D Spherical Joint Reactions

Consider a 3D spherical joint (`msim::spatial::spherical`) connecting point $\mathbf{P}_i$ on body $i$ to point $\mathbf{P}_j$ on body $j$:

$$
\mathbf{\Phi}^{\text{sph}} = \mathbf{R}_i + \mathbf{A}_i \mathbf{P}_i - \mathbf{R}_j - \mathbf{A}_j \mathbf{P}_j = \mathbf{0}
$$

From [Lecture 3](03-spatial-constraints.md), its Jacobian blocks with respect to $[\dot{\mathbf{R}}_i, \boldsymbol{\omega}'_i]$ and $[\dot{\mathbf{R}}_j, \boldsymbol{\omega}'_j]$ are:

$$
\mathbf{\Phi}_{q, i} = \begin{bmatrix} \mathbf{I}_3 & -\mathbf{A}_i \tilde{\mathbf{P}}_i \end{bmatrix}, \qquad
\mathbf{\Phi}_{q, j} = \begin{bmatrix} -\mathbf{I}_3 & +\mathbf{A}_j \tilde{\mathbf{P}}_j \end{bmatrix}
$$

Computing $-\mathbf{\Phi}_{q,i}^T \boldsymbol{\lambda}$ and $-\mathbf{\Phi}_{q,j}^T \boldsymbol{\lambda}$ (using $\tilde{\mathbf{P}}^T = -\tilde{\mathbf{P}}$):

$$
\mathbf{Q}_{c, i}^{\text{sph}} =
-\begin{bmatrix} \mathbf{I}_3 \\ \tilde{\mathbf{P}}_i \mathbf{A}_i^T \end{bmatrix} \boldsymbol{\lambda}
=
\begin{bmatrix} -\boldsymbol{\lambda} \\ \mathbf{P}_i \times \left(\mathbf{A}_i^T (-\boldsymbol{\lambda})\right) \end{bmatrix}, \qquad
\mathbf{Q}_{c, j}^{\text{sph}} =
-\begin{bmatrix} -\mathbf{I}_3 \\ -\tilde{\mathbf{P}}_j \mathbf{A}_j^T \end{bmatrix} \boldsymbol{\lambda}
=
\begin{bmatrix} +\boldsymbol{\lambda} \\ \mathbf{P}_j \times \left(\mathbf{A}_j^T (+\boldsymbol{\lambda})\right) \end{bmatrix}
$$

Look at the beauty of this result:

1. **Newton's Third Law emerges automatically:** Body $j$ experiences global reaction force $+\boldsymbol{\lambda}$, and body $i$ experiences the equal-and-opposite reaction force $-\boldsymbol{\lambda}$. Thus, for a spherical (or 2D revolute) joint, $\boldsymbol{\lambda}$ *is* literally the world-frame reaction force exerted by body $i$ **on body $j$**!
2. **Exact moment transfer to each body's CG:** The rotational entries $\mathbf{P}_j \times (\mathbf{A}_j^T \boldsymbol{\lambda})$ and $\mathbf{P}_i \times (\mathbf{A}_i^T (-\boldsymbol{\lambda}))$ are the exact body-frame moments produced by those reaction forces acting at the joint attachment points $\mathbf{P}_j$ and $\mathbf{P}_i$.
3. **Generalization to all joints:** For a dot-product perpendicular row (e.g., in revolute, cylindrical, prismatic, or universal joints), $\lambda$ has units of torque per unit length (or torque, if unit vectors are used), and $-\mathbf{C}_{q}^T \boldsymbol{\lambda}$ automatically converts it into the physical reaction wrench (global force + local moment in 3D; global force + $z$-moment in 2D) at each body's origin!

> **Theory-to-Code Note (`Results::JointForces` & `ConstraintForces`):** When `Simulation::EvaluateResults()` is called, `msim::constraintForces` (`msim-core/src/evaluateresults.h`) computes each joint's row in `Results::JointForces` ($n_{\text{joints}} \times 6$ in 2D; $n_{\text{joints}} \times 12$ in 3D: body $i$'s wrench followed by body $j$'s wrench) and sums them into `Results::ConstraintForces`. For bodies held stationary by a `fixed` joint and eliminated from the linear solve (C12 optimization, [Lecture 6](06-dae-solvers-and-stabilization.md)), `msim::heldBodyReactions` reconstructs the exact fixed-joint reaction from static equilibrium $\boldsymbol{\lambda}_{\text{fix}} = \mathbf{Q}_e + \mathbf{F}_{\text{other joints}}$ so that $\mathbf{M}\dot{\mathbf{v}} = \text{AppliedForces} + \text{ConstraintForces}$ holds to machine precision in **every** coordinate.

---

## 6. Force Elements & Extensibility (Theory-to-Code Mapping)

In contrast to kinematic constraints (which remove degrees of freedom and add rows to $\mathbf{C}_q$), **force elements** remove *zero* degrees of freedom: they compute state-dependent forces and moments from $(\mathbf{q}, \mathbf{v}, t)$ and accumulate them directly into the right-hand side vector $\mathbf{Q}_e$.

### 6.1 Gravity and Constant Applied Body Loads

An important architectural detail of `msim-core` is that **there is no global gravity field inside `msim-core`**. Instead:

- Every 2D body (`msim::planar::body<T>`, `include/msim/2D/body2d.h`) stores constant world-frame `Forces` ($[F_x, F_y]^T$) and `Torque` ($\tau_z$).
- Every 3D body (`msim::spatial::body<T>`, `include/msim/3D/Body.h`) stores constant world-frame `Forces` ($[F_x, F_y, F_z]^T$) and `Torques` ($[\tau_x, \tau_y, \tau_z]^T$).
- Gravity is included explicitly by placing the body's weight vector—such as $(0, -m_i g)$ in 2D or $(0, 0, -m_i g)$ in 3D—into `body.Forces` (for example, `Pendulum.Forces = (0.0, 0.0, -19.6)` for $m = 2\text{ kg}$ in `ModelSpatialPendulumDynamic`).

At every RHS evaluation (`odefun` / `odefunspat`), `msim-core` copies each body's `Forces` and `Torque`/`Torques` into `ISData.Qe` before adding gyroscopic terms (3D) and spring–damper forces. Between steps, external callers can replace a body's load via `Simulation::SetBodyForce(id, force, torque)`:

> **Important API Rule (`include/msim/simulation.h:34-40`):** `SetBodyForce` **replaces** `body.Forces` and `body.Torque`/`Torques`—it does not add to them. Any caller updating external forces between steps (including `msim-gui`'s external force evaluator) must include the body's gravity weight inside every `SetBodyForce` call.

### 6.2 2D & 3D Spring–Damper–Actuator (SDA) Elements

`msim-core` provides native, stage-evaluated translational **Spring–Damper–Actuator (SDA)** elements in both 2D (`msim::planar::SpringDamper<T>`, `include/msim/2D/springdamper2d.h`) and 3D (`msim::spatial::SpringDamper<T>`, `include/msim/3D/springdamper.h`).

#### Kinematic Geometry

An SDA connects local attachment point $\mathbf{P}_i$ on body $i$ to local attachment point $\mathbf{P}_j$ on body $j$. Let the world-frame lever arms be:

$$
\mathbf{s}_i = \mathbf{A}_i \mathbf{P}_i, \qquad \mathbf{s}_j = \mathbf{A}_j \mathbf{P}_j
$$

The separation vector directed **from $P_i$ to $P_j$**, its scalar length $L$, and its unit direction vector $\mathbf{u}$ are:

$$
\mathbf{d} = \mathbf{R}_j + \mathbf{A}_j \mathbf{P}_j - \mathbf{R}_i - \mathbf{A}_i \mathbf{P}_i, \qquad L = \|\mathbf{d}\|_2 = \sqrt{\mathbf{d}^T \mathbf{d}}, \qquad \mathbf{u} = \frac{\mathbf{d}}{L}
$$

*(Edge case: if $L = 0$, the line of action $\mathbf{u}$ is undefined; `msim-core` returns immediately, adding zero force and moment.)*

Differentiating $\mathbf{d}$ with respect to time gives the relative velocity of $P_j$ with respect to $P_i$:

- **2D (`springdamper2d.h:57`):**
  $$
  \dot{\mathbf{d}} = \dot{\mathbf{R}}_j + \dot{\phi}_j \mathbf{B}_j \mathbf{P}_j - \dot{\mathbf{R}}_i - \dot{\phi}_i \mathbf{B}_i \mathbf{P}_i
  $$
- **3D (`springdamper.h:55`):**
  $$
  \dot{\mathbf{d}} = \dot{\mathbf{R}}_j + \mathbf{A}_j \tilde{\boldsymbol{\omega}}'_j \mathbf{P}_j - \dot{\mathbf{R}}_i - \mathbf{A}_i \tilde{\boldsymbol{\omega}}'_i \mathbf{P}_i
  $$

Differentiating $L^2 = \mathbf{d}^T \mathbf{d}$ gives $2L\dot{L} = 2\mathbf{d}^T \dot{\mathbf{d}}$, so the **axial lengthening rate** $\dot{L}$ is the projection of $\dot{\mathbf{d}}$ onto $\mathbf{u}$:

$$
\dot{L} = \mathbf{u}^T \dot{\mathbf{d}}
$$

#### Constitutive Force Law & Sign Conventions

An SDA is parameterized by free length $L_0$ (`FreeLength`), linear stiffness $k$ (`Stiffness`), viscous damping $c$ (`Damping`), and constant axial actuator force $f$ (`ActuatorForce`).

In `msim-core` (`springdamper2d.h:61`, `springdamper.h:59`), the scalar axial force $s$ uses the **compression-positive (push-apart) convention**:

$$
s = k(L_0 - L) - c\dot{L} + f, \qquad \mathbf{F} = s\,\mathbf{u}
$$

Let us check every sign physically, noting that $\mathbf{u}$ points from $P_i$ toward $P_j$ and $+\mathbf{F}$ is applied to **body $j$** while $-\mathbf{F}$ is applied to **body $i$**:

- **Compressed spring ($L < L_0$):** $k(L_0 - L) > 0 \implies +\mathbf{F}$ pushes body $j$ along $+\mathbf{u}$ (away from $i$) and $-\mathbf{F}$ pushes body $i$ along $-\mathbf{u}$ (away from $j$).
- **Stretched spring ($L > L_0$):** $k(L_0 - L) < 0 \implies$ pulls $P_i$ and $P_j$ together.
- **Separating points ($\dot{L} > 0$):** $-c\dot{L} < 0 \implies$ viscous damper opposes separation by pulling the points together.
- **Positive actuator ($f > 0$):** pushes the two attachment points apart (like an extending hydraulic strut).

> **Equivalence to Tension-Positive Notation:** Many textbooks define scalar tension $f_t = k(L - L_0) + c\dot{L} - f_a = -s$, applying $+f_t\mathbf{u}$ to body $i$ and $-f_t\mathbf{u}$ to body $j$. Because $(-s)\mathbf{u} = -\mathbf{F}$ on body $i$ and $-(-s)\mathbf{u} = +\mathbf{F}$ on body $j$, the two sign conventions produce **identical** physical forces on every body. Always remember when reading `Results::SpringDamperForce` that `msim-core` reports $s = k(L_0 - L) - c\dot{L} + f$ (positive in compression).

#### Virtual-Work Derivation of Moment Transfer

How do the world-frame forces $+\mathbf{F}$ at $P_j$ and $-\mathbf{F}$ at $P_i$ map into the generalized force vector $\mathbf{Q}_e$? Compute the virtual work $\delta W = \mathbf{F}^T \delta\mathbf{r}_j^P + (-\mathbf{F})^T \delta\mathbf{r}_i^P$:

- **In 2D:** Since $\delta\mathbf{r}_j^P = \delta\mathbf{R}_j + (\mathbf{B}_j \mathbf{P}_j)\,\delta\phi_j$ and $\mathbf{B}_j \mathbf{P}_j = [-s_{j,y}, s_{j,x}]^T$:
  $$
  \mathbf{F}^T (\mathbf{B}_j \mathbf{P}_j)\,\delta\phi_j = \left(s_{j,x} F_y - s_{j,y} F_x\right)\delta\phi_j = \left(\mathbf{s}_j \times \mathbf{F}\right)_z \delta\phi_j
  $$
  Therefore (`springdamper2d.h:66-71`):
  $$
  \begin{aligned}
  Q_{e, 3j} &\mathrel{+}= F_x, & Q_{e, 3j+1} &\mathrel{+}= F_y, & Q_{e, 3j+2} &\mathrel{+}= s_{j,x} F_y - s_{j,y} F_x \\
  Q_{e, 3i} &\mathrel{-}= F_x, & Q_{e, 3i+1} &\mathrel{-}= F_y, & Q_{e, 3i+2} &\mathrel{-}= s_{i,x} F_y - s_{i,y} F_x
  \end{aligned}
  $$

- **In 3D:** Since $\delta\mathbf{r}_j^P = \delta\mathbf{R}_j - \mathbf{A}_j \tilde{\mathbf{P}}_j\,\delta\boldsymbol{\pi}'_j$:
  $$
  \delta W_j = \mathbf{F}^T \delta\mathbf{R}_j + \mathbf{F}^T \left(-\mathbf{A}_j \tilde{\mathbf{P}}_j \delta\boldsymbol{\pi}'_j\right) = \mathbf{F}^T \delta\mathbf{R}_j + \left(\tilde{\mathbf{P}}_j \mathbf{A}_j^T \mathbf{F}\right)^T \delta\boldsymbol{\pi}'_j
  $$
  (using $(-\mathbf{A}_j \tilde{\mathbf{P}}_j)^T = -\tilde{\mathbf{P}}_j^T \mathbf{A}_j^T = +\tilde{\mathbf{P}}_j \mathbf{A}_j^T$). Therefore, the generalized moments in **body-local coordinates** are (`springdamper.h:63-71`):
  $$
  \mathbf{M}'_j = \mathbf{P}_j \times \left(\mathbf{A}_j^T \mathbf{F}\right) = \tilde{\mathbf{P}}_j \mathbf{A}_j^T \mathbf{F}, \qquad
  \mathbf{M}'_i = \mathbf{P}_i \times \left(\mathbf{A}_i^T \mathbf{F}\right) = \tilde{\mathbf{P}}_i \mathbf{A}_i^T \mathbf{F}
  $$
  accumulated as `Qe(6j + 0..2) += F`, `Qe(6j + 3..5) += Mj`, `Qe(6i + 0..2) -= F`, `Qe(6i + 3..5) -= Mi`. Because `odefunspat` calls `SpringDamper::AddForces` *after* the body-torque transform loop, 3D SDA moments are exact for all bodies including body `0`.

> **Evolution from the 2011 MATLAB Thesis (`SpringDamperDyn2D/3D.m`):** `msim-core` corrects four subtle energy-conservation defects present in the original MATLAB appendix scripts:
> 1. Includes body angular velocities ($\dot{\phi}_i, \dot{\phi}_j$) in 2D $\dot{\mathbf{d}}$.
> 2. Projects damping strictly onto the line of action ($-c(\mathbf{u}^T\dot{\mathbf{d}})\mathbf{u}$) rather than damping transverse velocity ($-c\dot{\mathbf{d}}$).
> 3. Applies actuator force $f$ along $\mathbf{u}$ rather than adding $f$ to every Cartesian component.
> 4. Uses world-rotated lever arms $\mathbf{A}_k \mathbf{P}_k$ in 2D and body-transformed force $\mathbf{A}_k^T \mathbf{F}$ in 3D, guaranteeing exact mechanical energy conservation ($T + V = \text{const}$ when $c = 0, f = 0$) for offset attachments on rotating bodies.

### 6.3 External Force Injection from `msim-gui` & Closed-Loop Controllers

`msim-core` deliberately keeps its built-in force library minimal—body forces/torques plus linear 2D/3D `SpringDamper` elements—to preserve a compact, deterministic, zero-dependency physics kernel. Richer physical force models in **`msim-gui`** are layered cleanly *outside* `msim-core` and coupled through `Simulation::SetBodyForce(id, force, torque)`:

- **Global gravity** ($m_i \mathbf{g}$ automatically accumulated per body),
- **Torsional spring–dampers** and **6-DOF bushings** (compliant joint elements),
- **Aerodynamic drag** (quadratic velocity drag),
- **Coulomb and viscous friction**,
- **Penalty contact & collision forces** (driven by Jolt Physics narrow-phase penetration depth and normal velocity), and
- **Closed-loop actuators** driven by visual signal-block diagrams (PID, filters, discrete controllers) or Lua scripts.

At each simulation step boundary, `msim-gui` queries the current body poses and velocities from `msim-core`, sums all active external wrenches (including gravity), and calls `sim->SetBodyForce(id, netForce, netTorque)` before advancing `sim->Step()`. See the [`msim-gui` Physics, Simulation Bridge & Signal Blocks](../msim-gui/simulation-physics-signals.md) chapter for the full architecture.

> **Numerical Coupling Distinction:** Native `msim-core` `SpringDamper` elements are evaluated at **all four RK4 stages** ($t$, $t+h/2$, $t+h/2$, $t+h$), giving full 4th-order accuracy for stiff springs such as the $160{,}000\text{ N/m}$ tire in `quarter_car`. External forces injected via `SetBodyForce` act as a **zero-order hold** across the step (`GetStepSize()`), which is accurate whenever the step size is small relative to the external force's natural time scale.

### 6.4 Multiphysics Extensibility: 2D FEM Flexible Beam and Pendulum Coupling

The additive structure of $\mathbf{Q}_e$ makes multibody dynamics remarkably extensible to multiphysics couplings. A notable demonstration from **Chapter 5.1.5** of John Dye's 2011 thesis coupled a rigid-body pendulum directly to a finite-element flexible structure inside the 2D dynamic solver:

- **Physical System:** A $3500\text{ kg}$, $2\text{ m}$ rigid pendulum pinned to the midpoint of a doubly-clamped horizontal beam modeled as **20 rigid nodal bodies** (with both end nodes fixed to ground).
- **Elastic Force Injection:** Adjacent nodal bodies were coupled by 2D Euler–Bernoulli frame/beam elements (Logan 2007; $E = 210\text{ MPa}$, $A = 0.1\text{ m}^2$, element length $L = 0.2\text{ m}$, $I = 10^{-6}\text{ m}^4$). At every dynamic RHS evaluation, the element nodal force vector $\mathbf{F}_{\text{elem}} = \mathbf{K}(\theta)\,\mathbf{d}_{\text{elem}}$ was evaluated using the $6\times 6$ transformed beam stiffness matrix (Thesis Eq. 5.2) and summed directly into $\mathbf{Q}_e$.
- **Physical & Numerical Lesson:** As the $3500\text{ kg}$ pendulum swung through bottom dead center, the flexible beam deflected by $\approx 0.1\text{ m}$ under the combined weight and centripetal load, then vibrated freely as the pendulum unloaded toward top dead center. However, the high axial and bending stiffness of the short beam elements created extreme **numerical stiffness**, forcing MATLAB's adaptive `ode45` to take tiny steps (hours of compute time and $>1\text{ GB}$ of saved states)—illustrating the fundamental stability limits of explicit Runge–Kutta methods that we analyze in [Lecture 6](06-dae-solvers-and-stabilization.md).

---

## 7. Theory-to-Code Cross-Reference

| Theoretical Concept | Formula | `msim-core` Location |
|---|---|---|
| Planar mass matrix $\mathbf{M}_i$ | $\operatorname{diag}(m_i, m_i, J_i)$ | `msim-core/src/2D/simenvironment2d.cpp` (`odefun`, written into `AugMat` diagonal) |
| Spatial mass/inertia matrix $\mathbf{M}_i$ | $\operatorname{diag}(m_i, m_i, m_i, I_{xx,i}, I_{yy,i}, I_{zz,i})$ | `msim-core/src/3D/simenvironment.cpp` (`odefunspat`, written into `AugMat` diagonal) |
| Quaternion rate kinematics | $\dot{\mathbf{p}}_i = \frac{1}{2}\mathbf{L}_i^T \boldsymbol{\omega}'_i$ | `msim-core/src/3D/simenvironment.cpp` (`odefunspat`, inline `const double L[12]`) |
| Spatial torque transform & gyroscopic RHS | $\mathbf{A}_i^T \boldsymbol{\tau}_i - \tilde{\boldsymbol{\omega}}'_i \mathbf{J}'_i \boldsymbol{\omega}'_i$ | `msim-core/src/3D/simenvironment.cpp` (`odefunspat`, `idx = 1..n_b-1`; see B43) |
| Generalized constraint forces | $\mathbf{Q}_c = -\mathbf{C}_q^T \boldsymbol{\lambda}$ | `msim-core/src/evaluateresults.h` (`msim::constraintForces`, `msim::heldBodyReactions`) |
| 2D Spring–Damper–Actuator | $s = k(L_0 - L) - c\dot{L} + f$, $\mathbf{F} = s\mathbf{u}$, $M_z = (\mathbf{A}\mathbf{P} \times \mathbf{F})_z$ | `msim-core/include/msim/2D/springdamper2d.h` (`AddForces`, `Evaluate`) |
| 3D Spring–Damper–Actuator | $s = k(L_0 - L) - c\dot{L} + f$, $\mathbf{M}' = \tilde{\mathbf{P}}(\mathbf{A}^T\mathbf{F})$ | `msim-core/include/msim/3D/springdamper.h` (`AddForces`, `Evaluate`) |
| External step-boundary wrench injection | Replaces `body.Forces`, `body.Torque`/`Torques` | `msim-core/include/msim/simulation.h` (`Simulation::SetBodyForce`) |
| Diagnostic force/reaction readout | `AppliedForces`, `ConstraintForces`, `JointForces`, `Lambda` | `msim-core/include/msim/results.h`, `src/2D/simresults2d.cpp`, `src/3D/simresults.cpp` |

---

## 8. Review Exercises

1. **Null-Space Proof:** Explicitly verify using the $3\times 4$ matrix $\mathbf{L}(\mathbf{p}) = [-\mathbf{e},\; -\tilde{\mathbf{e}} + e_0\mathbf{I}_3]$ that $\mathbf{L}\mathbf{p} = \mathbf{0}$, and conclude that both $\mathbf{J}^* = 4\mathbf{L}^T \mathbf{J}' \mathbf{L}$ is singular and $\frac{d}{dt}(\mathbf{p}^T\mathbf{p}) = 0$ along $\dot{\mathbf{p}} = \frac{1}{2}\mathbf{L}^T \boldsymbol{\omega}'$.
2. **Gyroscopic Sign Check:** A rigid brick with $I_{xx} = 1$, $I_{yy} = 2$, $I_{zz} = 3$ spins freely ($\boldsymbol{\tau} = \mathbf{0}$) with initial body angular velocity $\boldsymbol{\omega}' = [1, 0.1, 0]^T$. Compute the initial angular acceleration $\dot{\boldsymbol{\omega}}'$ from $\mathbf{J}'\dot{\boldsymbol{\omega}}' = -\tilde{\boldsymbol{\omega}}'\mathbf{J}'\boldsymbol{\omega}'$. Which axis accelerates?
3. **2D Revolute Reaction Sign:** For a 2D pendulum with ground as body `0` ($\mathbf{P}_0 = \mathbf{0}$) and link as body `1` ($\mathbf{P}_1 = [0, -L]^T$ at $\phi_1 = 0$), verify from $-\mathbf{C}_q^T \boldsymbol{\lambda}$ that a positive $\lambda_y > 0$ exerts an upward force $+\lambda_y$ on the pendulum and a downward force $-\lambda_y$ on the ground.
4. **Energy Conservation of SDA:** Show mathematically that for an undamped ($c = 0$), unactuated ($f = 0$) 3D `SpringDamper` with potential energy $V = \frac{1}{2}k(L - L_0)^2$, the power delivered to bodies $i$ and $j$ satisfies $\mathbf{F}^T\dot{\mathbf{r}}_j^P - \mathbf{F}^T\dot{\mathbf{r}}_i^P = -\frac{dV}{dt}$. Why did the 2011 MATLAB formula $\mathbf{M}_j = \mathbf{P}_j \times \mathbf{F}$ (without $\mathbf{A}_j^T$) break energy conservation when $\mathbf{A}_j \neq \mathbf{I}_3$?

---

*Previous: [Lecture 4: Kinematic Analysis & Inverse Dynamics](04-kinematic-analysis.md) · Next: [Lecture 6: DAE Solvers, Stabilization & Schur Reduction](06-dae-solvers-and-stabilization.md) · [Course Index](index.md)*
