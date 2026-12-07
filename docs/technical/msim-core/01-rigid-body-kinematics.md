# Lecture 1: Rigid-Body Kinematics, Coordinate Frames & Euler Parameters

> **Learning Objectives**
>
> By the end of this lecture, you will be able to:
> 1. Explain why general-purpose multibody engines adopt **Cartesian maximal coordinates** rather than minimal (joint-space) coordinates.
> 2. Derive planar point position, velocity, and acceleration equations using $\mathbf{A}(\phi)$ and $\mathbf{B}(\phi) = \partial\mathbf{A}/\partial\phi$, and trace them to `msim::planar::Coordinate`.
> 3. Prove why 3-angle Euler representations fail at gimbal lock and derive **Euler parameters** (unit quaternions) from Euler's Rotation Theorem.
> 4. Construct the $3\times 4$ matrices $\mathbf{G}(\mathbf{p})$ and $\mathbf{L}(\mathbf{p})$, prove their orthogonality and differential identities, derive $\mathbf{A} = \mathbf{G}\mathbf{L}^T$ (and its equivalence to Rodrigues' formula), and obtain $\boldsymbol{\omega}' = 2\mathbf{L}\dot{\mathbf{p}}$ and $\dot{\mathbf{p}} = \frac{1}{2}\mathbf{L}^T\boldsymbol{\omega}'$.
> 5. Derive spatial point kinematics in body-frame quasi-velocities and contrast the 7-velocity Euler-parameter formulation with `msim-core`'s **7-position / 6-quasi-velocity** architecture.

---

## 1. Why Cartesian Maximal Coordinates?

When modeling a mechanism with $n_b$ rigid bodies connected by joints, two classical coordinate philosophies exist:

1. **Minimal (Relative / Joint-Space) Coordinates:** Choose the smallest possible set of independent coordinates equal to the system's degrees of freedom (for example, one crank angle $\theta_1$ for a 1-DOF four-bar linkage). While this yields small dense ODEs for open kinematic trees (such as serial robot arms), closed kinematic loops require solving messy nonlinear loop-closure equations *inside* every equation of motion, and the mass matrix becomes a heavily coupled, configuration-dependent dense matrix whose symbolic derivation changes every time the mechanism topology changes.
2. **Cartesian Maximal (Absolute) Coordinates:** Assign every rigid body $i$ its own full set of unconstrained rigid-body coordinates relative to a single global inertial reference frame — **3 coordinates** in 2D ($x_i, y_i, \phi_i$) or **6 degrees of freedom** in 3D (represented by 7 position coordinates $\mathbf{R}_i, \mathbf{p}_i$ and 6 quasi-velocities $\dot{\mathbf{R}}_i, \boldsymbol{\omega}'_i$). Joints are then introduced as algebraic **constraint equations** $\mathbf{C}(\mathbf{q}, t) = \mathbf{0}$ coupling pairs of bodies.

`msim-core` (following Nikravesh, Haug, Lankarani, and Dye's 2011 thesis) uses **Cartesian maximal coordinates** for four compelling computational reasons:

- **Total Modularity:** Adding or removing a joint appends or deletes a few independent rows in $\mathbf{C}$ and $\mathbf{C}_{\mathbf{q}}$ without altering any other body or joint equation. Closed kinematic loops, multi-loop linkages, and redundant topologies require zero special-case code.
- **Trivial, Constant Mass Matrix:** Because each body's origin sits at its center of mass and its local axes align with its principal axes of inertia, the system mass matrix $\mathbf{M}$ is **strictly diagonal and constant**.
- **Natural Sparsity:** Every two-body joint touches at most two column blocks of $\mathbf{C}_{\mathbf{q}}$, enabling sparse pattern-aware Schur-complement solves (Lecture 6).
- **Direct Reaction Force Recovery:** The Lagrange multipliers $\boldsymbol{\lambda}$ produced by the solver directly yield internal joint reaction forces and actuator torques without a separate free-body decomposition.

---

## 2. Planar Rigid-Body Kinematics (2D)

### 2.1 Reference Frames & Generalized Coordinates

Consider a rigid body $i$ moving in the global $XY$-plane. Attach a body-fixed (local) right-handed frame $(\xi_i, \eta_i)$ to the body with its origin $O'_i$ at the center of mass (CG). The pose of body $i$ is completely specified by the global coordinates of $O'_i$ and the counter-clockwise rotation angle $\phi_i$ from the global $+X$-axis to the local $+\xi_i$-axis:

$$
\mathbf{q}_i = \begin{bmatrix} x_i \\ y_i \\ \phi_i \end{bmatrix} = \begin{bmatrix} \mathbf{R}_i \\ \phi_i \end{bmatrix} \in \mathbb{R}^3, \qquad
\dot{\mathbf{q}}_i = \begin{bmatrix} \dot{x}_i \\ \dot{y}_i \\ \dot{\phi}_i \end{bmatrix} = \begin{bmatrix} \dot{\mathbf{R}}_i \\ \dot{\phi}_i \end{bmatrix} \in \mathbb{R}^3, \qquad
\ddot{\mathbf{q}}_i = \begin{bmatrix} \ddot{x}_i \\ \ddot{y}_i \\ \ddot{\phi}_i \end{bmatrix} = \begin{bmatrix} \ddot{\mathbf{R}}_i \\ \ddot{\phi}_i \end{bmatrix} \in \mathbb{R}^3
$$

For a planar system of $n_b$ bodies, we stack all body vectors into a single system coordinate vector of dimension $B = 3 n_b$:

$$
\mathbf{q} = \begin{bmatrix} \mathbf{q}_0^T & \mathbf{q}_1^T & \cdots & \mathbf{q}_{n_b - 1}^T \end{bmatrix}^T \in \mathbb{R}^{3 n_b}
$$

### 2.2 The Planar Rotation Matrix $\mathbf{A}(\phi)$ and Its Derivative $\mathbf{B}(\phi)$

Let $\hat{\boldsymbol{\xi}}_i$ and $\hat{\boldsymbol{\eta}}_i$ be the unit basis vectors of body $i$'s local frame expressed in global $(X, Y)$ coordinates. Rotating the global basis $(\hat{\mathbf{i}}, \hat{\mathbf{j}})$ counter-clockwise by $\phi_i$ yields:

$$
\hat{\boldsymbol{\xi}}_i = \begin{bmatrix} \cos\phi_i \\ \sin\phi_i \end{bmatrix}, \qquad
\hat{\boldsymbol{\eta}}_i = \begin{bmatrix} -\sin\phi_i \\ \cos\phi_i \end{bmatrix}
$$

Any point $P$ fixed on body $i$ has constant local coordinates $\mathbf{s}'_i = [s'_{i,\xi},\; s'_{i,\eta}]^T$. Its global offset vector from $O'_i$ is $\mathbf{s}_i = s'_{i,\xi}\hat{\boldsymbol{\xi}}_i + s'_{i,\eta}\hat{\boldsymbol{\eta}}_i = \mathbf{A}_i(\phi_i)\mathbf{s}'_i$, where the **planar transformation matrix** $\mathbf{A}_i(\phi_i) \in SO(2)$ has $\hat{\boldsymbol{\xi}}_i$ and $\hat{\boldsymbol{\eta}}_i$ as its columns:

$$
\mathbf{A}_i(\phi_i) = \begin{bmatrix} \cos\phi_i & -\sin\phi_i \\ \sin\phi_i & \cos\phi_i \end{bmatrix}
$$

Differentiating $\mathbf{A}_i(\phi_i)$ with respect to $\phi_i$ defines the **rotation derivative matrix** $\mathbf{B}_i(\phi_i)$ (also written $\mathbf{A}_{\phi,i}$ or $\mathbf{A}_{i,\theta}$ in the thesis):

$$
\mathbf{B}_i(\phi_i) \equiv \frac{\partial \mathbf{A}_i}{\partial \phi_i} = \begin{bmatrix} -\sin\phi_i & -\cos\phi_i \\ \cos\phi_i & -\sin\phi_i \end{bmatrix} = \mathbf{A}_i(\phi_i) \begin{bmatrix} 0 & -1 \\ 1 & 0 \end{bmatrix}
$$

Observe four elementary identities that simplify nearly every planar constraint derivation:

$$
\mathbf{A}_i^T \mathbf{A}_i = \mathbf{I}_2, \qquad
\frac{\partial \mathbf{B}_i}{\partial \phi_i} = \frac{\partial^2 \mathbf{A}_i}{\partial \phi_i^2} = -\mathbf{A}_i(\phi_i), \qquad
\mathbf{A}_i^T \mathbf{B}_i = \begin{bmatrix} 0 & -1 \\ 1 & 0 \end{bmatrix} = -\mathbf{B}_i^T \mathbf{A}_i, \qquad
\mathbf{B}_i^T \mathbf{B}_i = \mathbf{I}_2
$$

Notice that $\mathbf{A}_i^T \mathbf{B}_i$ is a **constant skew-symmetric** matrix independent of $\phi_i$! Geometrically, multiplying any vector by $\mathbf{B}_i$ rotates it by $\phi_i + 90^\circ$ (i.e., applies $\mathbf{A}_i$ followed by a $+90^\circ$ turn). By the chain rule, the first and second time derivatives of $\mathbf{A}_i(\phi_i(t))$ are:

$$
\dot{\mathbf{A}}_i = \dot{\phi}_i \mathbf{B}_i, \qquad
\ddot{\mathbf{A}}_i = \ddot{\phi}_i \mathbf{B}_i + \dot{\phi}_i \dot{\mathbf{B}}_i = \ddot{\phi}_i \mathbf{B}_i - \dot{\phi}_i^2 \mathbf{A}_i
$$

### 2.3 Planar Point Position, Velocity & Acceleration

For a body-fixed point $P$ located at constant local coordinates $\mathbf{s}'_i$ ($\dot{\mathbf{s}}'_i = \mathbf{0}$), its global position vector is:

$$
\mathbf{r}_i^P = \mathbf{R}_i + \mathbf{A}_i \mathbf{s}'_i
$$

Differentiating once with respect to time gives the global **velocity** of point $P$:

$$
\dot{\mathbf{r}}_i^P = \dot{\mathbf{R}}_i + \dot{\phi}_i \mathbf{B}_i \mathbf{s}'_i
$$

Differentiating a second time gives the global **acceleration** of point $P$:

$$
\ddot{\mathbf{r}}_i^P = \underbrace{\ddot{\mathbf{R}}_i}_{\text{CG translation}} + \underbrace{\ddot{\phi}_i \mathbf{B}_i \mathbf{s}'_i}_{\text{tangential}} \underbrace{- \dot{\phi}_i^2 \mathbf{A}_i \mathbf{s}'_i}_{\text{centripetal}}
$$

The physical meaning of each term is unmistakable:

- $\ddot{\mathbf{R}}_i$ is the linear acceleration of the body's center of mass.
- $\ddot{\phi}_i \mathbf{B}_i \mathbf{s}'_i$ is perpendicular to $\mathbf{s}_i = \mathbf{A}_i\mathbf{s}'_i$ (rotated $+90^\circ$) with magnitude $|\ddot{\phi}_i|\,\|\mathbf{s}'_i\|$: the **tangential (Euler) acceleration**.
- $-\dot{\phi}_i^2 \mathbf{A}_i \mathbf{s}'_i = -\dot{\phi}_i^2 \mathbf{s}_i$ points radially inward from $P$ back toward $O'_i$ with magnitude $\dot{\phi}_i^2 \|\mathbf{s}'_i\|$: the **centripetal (normal) acceleration**. Because it depends quadratically on velocity rather than linearly on acceleration, this term moves to the right-hand side $\boldsymbol{\gamma}$ in every kinematic constraint acceleration equation!

### 2.4 Theory-to-Code: `msim::planar::Coordinate`

In `msim-core/include/msim/2D/gencoordinates2d.h`, `msim::planar::Coordinate` stores `q`, `qd`, and `qdd` as $(3n_b \times 1)$ `ml::DynamicMatrix<double>` column vectors. For body $i$, indices `3*i`, `3*i + 1`, and `3*i + 2` hold $x_i$, $y_i$, and $\phi_i$ (and their time derivatives).

Because `ml::StaticMatrix<2, 2>` uses **column-major** flat storage (`res(0)` = $(0,0)$, `res(1)` = $(1,0)$, `res(2)` = $(0,1)$, `res(3)` = $(1,1)$), the code writes $\mathbf{A}_i$ and $\mathbf{B}_i$ directly:

```cpp
// msim-core/include/msim/2D/gencoordinates2d.h
ml::StaticMatrix<2, 2> GetRotationMatrix(uint32_t BodyNumber) const
{
    UpdateRotation(BodyNumber);
    const BodyRotation& r = mRotations[BodyNumber];
    ml::StaticMatrix<2, 2> res;
    res(0) = r.Cos;   res(2) = -r.Sin;  // row 0: [ cos, -sin ]
    res(1) = r.Sin;   res(3) =  r.Cos;  // row 1: [ sin,  cos ]
    return res;
}

ml::StaticMatrix<2, 2> GetRotationMatrixDerivative(uint32_t BodyNumber) const
{
    UpdateRotation(BodyNumber);
    const BodyRotation& r = mRotations[BodyNumber];
    ml::StaticMatrix<2, 2> res;
    res(0) = -r.Sin;  res(2) = -r.Cos;  // row 0: [-sin, -cos ]
    res(1) =  r.Cos;  res(3) = -r.Sin;  // row 1: [ cos, -sin ]
    return res;
}
```

> **Implementation Note — Bit-Exact IEEE-754 Rotation Cache (v0.6.0):** Every planar joint evaluates both $\mathbf{A}_i$ and $\mathbf{B}_i$ (and multiple joints share the same body). Calling `std::cos` and `std::sin` redundantly on every joint row is expensive. `planar::Coordinate` maintains a `mutable std::vector<BodyRotation> mRotations` where each entry caches `{double Cos, double Sin, uint64_t AngleBits}`. `UpdateRotation(i)` tests `std::bit_cast<uint64_t>(q(3*i + 2)) != mRotations[i].AngleBits`. Because the cache key is the exact 64-bit IEEE-754 representation of $\phi_i$, the cache can **never** go stale no matter how `q` is mutated, and every result is **bit-for-bit identical** to recomputing `std::cos` and `std::sin` from scratch. (Note: `mutable` makes a single `Coordinate` instance non-thread-safe for concurrent reads.)

| Mathematical Quantity | `msim::planar::Coordinate` Accessor | Return Type |
|---|---|---|
| $\mathbf{R}_i = [x_i, y_i]^T$ | `GetPosition(i)` | `ml::StaticMatrix<2, 1>` |
| $\dot{\mathbf{R}}_i = [\dot{x}_i, \dot{y}_i]^T$ | `GetVelocity(i)` | `ml::StaticMatrix<2, 1>` |
| $\phi_i$ | `GetRotation(i)` | `double` |
| $\dot{\phi}_i$ | `Getw(i)` | `double` |
| $\mathbf{A}_i(\phi_i)$ | `GetRotationMatrix(i)` | `ml::StaticMatrix<2, 2>` |
| $\mathbf{B}_i(\phi_i) = \partial\mathbf{A}_i/\partial\phi_i$ | `GetRotationMatrixDerivative(i)` | `ml::StaticMatrix<2, 2>` |

---

## 3. Spatial Kinematics & Euler Parameters (3D)

### 3.1 Why Euler Angles Fail: Gimbal Lock

A free rigid body in 3D space has **6 degrees of freedom**: 3 translational ($\mathbf{R}_i \in \mathbb{R}^3$) and 3 rotational (an element of the 3-dimensional rotation group $SO(3)$). It is tempting to parameterize orientation using three sequential rotation angles — for instance, the intrinsic/extrinsic roll–pitch–yaw sequence implemented in `msim-mathlib/include/mathlib/Rotation.h`:

$$
\mathbf{A}(a_0, a_1, a_2) = \mathbf{R}_z(a_2)\,\mathbf{R}_y(a_1)\,\mathbf{R}_x(a_0)
$$

Explicitly, writing $c_k = \cos a_k$ and $s_k = \sin a_k$:

$$
\mathbf{A} = \begin{bmatrix}
c_2 c_1 & c_2 s_1 s_0 - s_2 c_0 & c_2 s_1 c_0 + s_2 s_0 \\
s_2 c_1 & s_2 s_1 s_0 + c_2 c_0 & s_2 s_1 c_0 - c_2 s_0 \\
-s_1    & c_1 s_0               & c_1 c_0
\end{bmatrix}
$$

Now examine what happens at pitch $a_1 = +\pi/2$ ($c_1 = 0, s_1 = 1$):

$$
\mathbf{A}\!\left(a_0, \tfrac{\pi}{2}, a_2\right) = \begin{bmatrix}
0 & \sin(a_0 - a_2) & \cos(a_0 - a_2) \\
0 & \cos(a_0 - a_2) & -\sin(a_0 - a_2) \\
-1 & 0 & 0
\end{bmatrix}
$$

Only the difference $a_0 - a_2$ survives! The individual angles $a_0$ and $a_2$ have collapsed onto the same physical rotation axis. Equally fatal for dynamics, the kinematic mapping from angle rates $[\dot{a}_0, \dot{a}_1, \dot{a}_2]^T$ to body-frame angular velocity $\boldsymbol{\omega}'$ has determinant $\cos a_1$, which vanishes at $a_1 = \pm\pi/2$: inverting it to compute $[\dot{a}_0, \dot{a}_1, \dot{a}_2]^T$ divides by zero! This topological obstruction — **gimbal lock** — is unavoidable for *any* minimal 3-parameter representation of $SO(3)$ (a consequence of $SO(3) \cong \mathbb{R}P^3$ not being homeomorphic to $\mathbb{R}^3$).

To achieve a **globally singularity-free, purely algebraic** (trigonometry-free!) parameterization of 3D orientation, computational multibody dynamics uses **four redundant coordinates** subject to one unit-norm constraint: **Euler parameters** (unit quaternions).

### 3.2 Skew-Symmetric Matrix Algebra in $\mathbb{R}^3$

Before deriving Euler parameters, we establish the 3D skew-symmetric (tilde) operator, implemented as `ml::StaticMatrix<3, 1, T>::skewSymmetric3()` in `msim-mathlib/include/mathlib/StaticMatrix.h`. For any vector $\mathbf{a} = [a_x, a_y, a_z]^T \in \mathbb{R}^3$:

$$
\tilde{\mathbf{a}} \equiv \begin{bmatrix}
0 & -a_z & a_y \\
a_z & 0 & -a_x \\
-a_y & a_x & 0
\end{bmatrix}
$$

Every spatial derivation in Lectures 1, 3, and 5 relies on these six identities (easily verified by direct expansion):

1. **Cross product:** $\tilde{\mathbf{a}}\mathbf{b} = \mathbf{a} \times \mathbf{b}$
2. **Skew-symmetry:** $\tilde{\mathbf{a}}^T = -\tilde{\mathbf{a}}$
3. **Anti-commutativity:** $\tilde{\mathbf{a}}\mathbf{b} = -\tilde{\mathbf{b}}\mathbf{a}$
4. **Triple product (BAC–CAB rule):** $\tilde{\mathbf{a}}\tilde{\mathbf{b}} = \mathbf{b}\mathbf{a}^T - (\mathbf{a}^T\mathbf{b})\mathbf{I}_3$, and in particular $\tilde{\mathbf{a}}\tilde{\mathbf{a}} = \mathbf{a}\mathbf{a}^T - (\mathbf{a}^T\mathbf{a})\mathbf{I}_3$
5. **Jacobi / Lie bracket:** $\tilde{\mathbf{a}}\tilde{\mathbf{b}} - \tilde{\mathbf{b}}\tilde{\mathbf{a}} = \widetilde{\tilde{\mathbf{a}}\mathbf{b}}$
6. **Orthogonal similarity:** For any proper orthogonal matrix $\mathbf{A} \in SO(3)$ ($\mathbf{A}^T\mathbf{A}=\mathbf{I}_3$, $\det\mathbf{A}=+1$),
   $$
   \widetilde{\mathbf{A}\mathbf{a}'} = \mathbf{A}\tilde{\mathbf{a}}'\mathbf{A}^T \iff \widetilde{\mathbf{A}\mathbf{a}'}\,\mathbf{A} = \mathbf{A}\tilde{\mathbf{a}}'
   $$

### 3.3 Euler's Rotation Theorem & Definition of Euler Parameters

**Euler's Rotation Theorem** states that any arbitrary finite 3D rotation of a rigid body about a fixed point is equivalent to a single rotation through an angle $\theta$ about a fixed unit axis $\hat{\mathbf{u}} = [u_x, u_y, u_z]^T$ ($\|\hat{\mathbf{u}}\|_2 = 1$). Because $\hat{\mathbf{u}}$ is invariant under the rotation ($\mathbf{A}\hat{\mathbf{u}} = \hat{\mathbf{u}}$), its components are identical in both local and global frames.

Rotating a vector $\mathbf{s}'$ by angle $\theta$ about unit axis $\hat{\mathbf{u}}$ yields **Rodrigues' rotation formula**:

$$
\mathbf{s} = \mathbf{s}'\cos\theta + \hat{\mathbf{u}}(\hat{\mathbf{u}}^T\mathbf{s}')(1 - \cos\theta) + (\hat{\mathbf{u}} \times \mathbf{s}')\sin\theta
$$

Factoring out $\mathbf{s}'$ gives the rotation matrix in axis–angle form:

$$
\mathbf{A}(\hat{\mathbf{u}}, \theta) = \mathbf{I}_3\cos\theta + (1 - \cos\theta)\hat{\mathbf{u}}\hat{\mathbf{u}}^T + \tilde{\hat{\mathbf{u}}}\sin\theta
$$

Now apply the half-angle trigonometric identities $\cos\theta = 2\cos^2(\theta/2) - 1$, $1 - \cos\theta = 2\sin^2(\theta/2)$, and $\sin\theta = 2\sin(\theta/2)\cos(\theta/2)$:

$$
\mathbf{A} = \left(2\cos^2\frac{\theta}{2} - 1\right)\mathbf{I}_3 + 2\left(\hat{\mathbf{u}}\sin\frac{\theta}{2}\right)\left(\hat{\mathbf{u}}\sin\frac{\theta}{2}\right)^T + 2\cos\frac{\theta}{2}\widetilde{\left(\hat{\mathbf{u}}\sin\frac{\theta}{2}\right)}
$$

This motivates defining the four **Euler parameters** (the scalar part $e_0$ and vector part $\mathbf{e} \in \mathbb{R}^3$):

$$
e_0 = \cos\left(\frac{\theta}{2}\right), \qquad
\mathbf{e} = \begin{bmatrix} e_1 \\ e_2 \\ e_3 \end{bmatrix} = \hat{\mathbf{u}}\sin\left(\frac{\theta}{2}\right), \qquad
\mathbf{p} = \begin{bmatrix} e_0 \\ \mathbf{e} \end{bmatrix} = \begin{bmatrix} e_0 \\ e_1 \\ e_2 \\ e_3 \end{bmatrix} \in \mathbb{R}^4
$$

Because $\|\hat{\mathbf{u}}\|_2 = 1$, the four Euler parameters automatically lie on the unit hypersphere $S^3 \subset \mathbb{R}^4$:

$$
\mathbf{p}^T\mathbf{p} = e_0^2 + \mathbf{e}^T\mathbf{e} = \cos^2\left(\frac{\theta}{2}\right) + \|\hat{\mathbf{u}}\|_2^2\sin^2\left(\frac{\theta}{2}\right) = 1
$$

Substituting $e_0$ and $\mathbf{e}$ into Rodrigues' formula yields the **purely quadratic, trigonometry-free rotation matrix**:

$$
\mathbf{A}(\mathbf{p}) = (2e_0^2 - 1)\mathbf{I}_3 + 2\mathbf{e}\mathbf{e}^T + 2e_0\tilde{\mathbf{e}}
$$

Written out entry-by-entry (using $2e_0^2 - 1 + 2e_k^2 = 2(e_0^2 + e_k^2) - 1$):

$$
\mathbf{A}(\mathbf{p}) = \begin{bmatrix}
2(e_0^2 + e_1^2) - 1 & 2(e_1 e_2 - e_0 e_3) & 2(e_1 e_3 + e_0 e_2) \\
2(e_1 e_2 + e_0 e_3) & 2(e_0^2 + e_2^2) - 1 & 2(e_2 e_3 - e_0 e_1) \\
2(e_1 e_3 - e_0 e_2) & 2(e_2 e_3 + e_0 e_1) & 2(e_0^2 + e_3^2) - 1
\end{bmatrix}
$$

Notice two critical properties:

- **Double Cover:** Replacing $\mathbf{p}$ with $-\mathbf{p}$ leaves $\mathbf{A}(-\mathbf{p}) = \mathbf{A}(\mathbf{p})$ completely unchanged (geometrically, rotating by $\theta + 2\pi$ flips the sign of $\cos(\theta/2)$ and $\sin(\theta/2)$). Thus $\mathbf{p}$ and $-\mathbf{p}$ represent the exact same physical orientation.
- **No Singularities:** Every rotation in $SO(3)$ — including $90^\circ$ pitch and $180^\circ$ half-turns ($e_0 = 0$) — has a smooth, well-conditioned neighborhood on $S^3$.

### 3.4 The Fundamental $3\times 4$ Matrices $\mathbf{G}(\mathbf{p})$ and $\mathbf{L}(\mathbf{p})$

A remarkable factorization due to Nikravesh and Haug splits the quadratic matrix $\mathbf{A}(\mathbf{p})$ into the product of two **linear** $3\times 4$ matrices $\mathbf{G}(\mathbf{p})$ and $\mathbf{L}(\mathbf{p})$:

$$
\mathbf{G}(\mathbf{p}) \equiv \begin{bmatrix} -\mathbf{e} & \tilde{\mathbf{e}} + e_0\mathbf{I}_3 \end{bmatrix}
= \begin{bmatrix}
-e_1 &  e_0 & -e_3 &  e_2 \\
-e_2 &  e_3 &  e_0 & -e_1 \\
-e_3 & -e_2 &  e_1 &  e_0
\end{bmatrix} \in \mathbb{R}^{3\times 4}
$$

$$
\mathbf{L}(\mathbf{p}) \equiv \begin{bmatrix} -\mathbf{e} & -\tilde{\mathbf{e}} + e_0\mathbf{I}_3 \end{bmatrix}
= \begin{bmatrix}
-e_1 &  e_0 &  e_3 & -e_2 \\
-e_2 & -e_3 &  e_0 &  e_1 \\
-e_3 &  e_2 & -e_1 &  e_0
\end{bmatrix} \in \mathbb{R}^{3\times 4}
$$

*(Note: The 2011 thesis prose Eqs. 3.11–3.12 had a typographical error showing $e_0$ in the first column; the MATLAB implementation in `calcG.m` and `calcL.m` and `msim-core`'s C++ implementation use the exact $-\mathbf{e}$ first column derived above.)*

#### Proof of the Key $\mathbf{G}$ and $\mathbf{L}$ Identities

Every identity below is used repeatedly in spatial kinematics and dynamics. Let us verify each directly from the block definitions, assuming $\mathbf{p}^T\mathbf{p} = e_0^2 + \mathbf{e}^T\mathbf{e} = 1$:

1. **Null-space orthogonality ($\mathbf{G}\mathbf{p} = \mathbf{0}$, $\mathbf{L}\mathbf{p} = \mathbf{0}$):**
   $$
   \mathbf{G}\mathbf{p} = \begin{bmatrix} -\mathbf{e} & \tilde{\mathbf{e}} + e_0\mathbf{I}_3 \end{bmatrix} \begin{bmatrix} e_0 \\ \mathbf{e} \end{bmatrix} = -e_0\mathbf{e} + \underbrace{\tilde{\mathbf{e}}\mathbf{e}}_{\mathbf{0}} + e_0\mathbf{e} = \mathbf{0}
   $$
   and identically $\mathbf{L}\mathbf{p} = -e_0\mathbf{e} - \tilde{\mathbf{e}}\mathbf{e} + e_0\mathbf{e} = \mathbf{0}$. The rows of $\mathbf{G}$ (and of $\mathbf{L}$) are orthogonal to $\mathbf{p}$.

2. **Row orthonormality ($\mathbf{G}\mathbf{G}^T = \mathbf{L}\mathbf{L}^T = \mathbf{I}_3$):**
   Using $(\tilde{\mathbf{e}} + e_0\mathbf{I}_3)^T = -\tilde{\mathbf{e}} + e_0\mathbf{I}_3$ and $\tilde{\mathbf{e}}\tilde{\mathbf{e}} = \mathbf{e}\mathbf{e}^T - (\mathbf{e}^T\mathbf{e})\mathbf{I}_3$:
   $$
   \begin{aligned}
   \mathbf{G}\mathbf{G}^T &= (-\mathbf{e})(-\mathbf{e})^T + (\tilde{\mathbf{e}} + e_0\mathbf{I}_3)(-\tilde{\mathbf{e}} + e_0\mathbf{I}_3) \\
   &= \mathbf{e}\mathbf{e}^T - \tilde{\mathbf{e}}\tilde{\mathbf{e}} + e_0^2\mathbf{I}_3 \\
   &= \mathbf{e}\mathbf{e}^T - \left(\mathbf{e}\mathbf{e}^T - (\mathbf{e}^T\mathbf{e})\mathbf{I}_3\right) + e_0^2\mathbf{I}_3 = (e_0^2 + \mathbf{e}^T\mathbf{e})\mathbf{I}_3 = \mathbf{I}_3
   \end{aligned}
   $$
   Replacing $\tilde{\mathbf{e}}$ by $-\tilde{\mathbf{e}}$ yields $\mathbf{L}\mathbf{L}^T = \mathbf{I}_3$.

3. **Projection onto the tangent space of $S^3$ ($\mathbf{G}^T\mathbf{G} = \mathbf{L}^T\mathbf{L} = \mathbf{I}_4 - \mathbf{p}\mathbf{p}^T$):**
   Because the $4\times 4$ matrix $\begin{bmatrix} \mathbf{p}^T \\ \mathbf{G} \end{bmatrix}$ has mutually orthonormal rows (by Identities 1 and 2), its transpose is its inverse, so
   $$
   \begin{bmatrix} \mathbf{p} & \mathbf{G}^T \end{bmatrix} \begin{bmatrix} \mathbf{p}^T \\ \mathbf{G} \end{bmatrix} = \mathbf{p}\mathbf{p}^T + \mathbf{G}^T\mathbf{G} = \mathbf{I}_4 \implies \mathbf{G}^T\mathbf{G} = \mathbf{I}_4 - \mathbf{p}\mathbf{p}^T
   $$
   and identically $\mathbf{L}^T\mathbf{L} = \mathbf{I}_4 - \mathbf{p}\mathbf{p}^T$.

4. **Factorization of the rotation matrix ($\mathbf{A} = \mathbf{G}\mathbf{L}^T$):**
   $$
   \begin{aligned}
   \mathbf{G}\mathbf{L}^T &= (-\mathbf{e})(-\mathbf{e})^T + (\tilde{\mathbf{e}} + e_0\mathbf{I}_3)(\tilde{\mathbf{e}} + e_0\mathbf{I}_3) \\
   &= \mathbf{e}\mathbf{e}^T + \tilde{\mathbf{e}}\tilde{\mathbf{e}} + 2e_0\tilde{\mathbf{e}} + e_0^2\mathbf{I}_3 \\
   &= \mathbf{e}\mathbf{e}^T + \left(\mathbf{e}\mathbf{e}^T - (\mathbf{e}^T\mathbf{e})\mathbf{I}_3\right) + 2e_0\tilde{\mathbf{e}} + e_0^2\mathbf{I}_3 \\
   &= (e_0^2 - \mathbf{e}^T\mathbf{e})\mathbf{I}_3 + 2\mathbf{e}\mathbf{e}^T + 2e_0\tilde{\mathbf{e}}
   \end{aligned}
   $$
   Since $\mathbf{e}^T\mathbf{e} = 1 - e_0^2$, we have $e_0^2 - \mathbf{e}^T\mathbf{e} = 2e_0^2 - 1$, proving $\mathbf{G}\mathbf{L}^T = \mathbf{A}(\mathbf{p})$ identically!

5. **Differential anti-symmetry ($\mathbf{G}\dot{\mathbf{p}} = -\dot{\mathbf{G}}\mathbf{p}$ and $\mathbf{L}\dot{\mathbf{p}} = -\dot{\mathbf{L}}\mathbf{p}$):**
   Differentiating $\mathbf{G}\mathbf{p} = \mathbf{0}$ and $\mathbf{L}\mathbf{p} = \mathbf{0}$ with respect to time gives immediately:
   $$
   \dot{\mathbf{G}}\mathbf{p} + \mathbf{G}\dot{\mathbf{p}} = \mathbf{0} \implies \mathbf{G}\dot{\mathbf{p}} = -\dot{\mathbf{G}}\mathbf{p}, \qquad
   \mathbf{L}\dot{\mathbf{p}} = -\dot{\mathbf{L}}\mathbf{p}
   $$
   Moreover, direct expansion shows an even stronger bilinear skew-symmetry for *any* two vectors $\mathbf{a}, \mathbf{b} \in \mathbb{R}^4$: $\mathbf{G}(\mathbf{a})\mathbf{b} = -\mathbf{G}(\mathbf{b})\mathbf{a}$ and $\mathbf{L}(\mathbf{a})\mathbf{b} = -\mathbf{L}(\mathbf{b})\mathbf{a}$, as well as $\dot{\mathbf{G}}\mathbf{L}^T = \mathbf{G}\dot{\mathbf{L}}^T$! (Let us verify $\dot{\mathbf{G}}\mathbf{L}^T = \mathbf{G}\dot{\mathbf{L}}^T$: by differentiating $\mathbf{A} = \mathbf{G}\mathbf{L}^T$, we get $\dot{\mathbf{A}} = \dot{\mathbf{G}}\mathbf{L}^T + \mathbf{G}\dot{\mathbf{L}}^T$, and multiplying out both terms with $\mathbf{p}^T\dot{\mathbf{p}} = 0$ confirms each equals half of $\dot{\mathbf{A}}$.)

### 3.5 Angular Velocity & the Inverse Kinematic Differential Equation

Differentiating the orthogonality identity $\mathbf{A}\mathbf{A}^T = \mathbf{I}_3$ yields $\dot{\mathbf{A}}\mathbf{A}^T + (\dot{\mathbf{A}}\mathbf{A}^T)^T = \mathbf{0}$, meaning $\dot{\mathbf{A}}\mathbf{A}^T$ is skew-symmetric. Its axial vector is the **global angular velocity** $\boldsymbol{\omega} \in \mathbb{R}^3$, while the skew-symmetric matrix $\mathbf{A}^T\dot{\mathbf{A}}$ defines the **body-frame angular velocity** $\boldsymbol{\omega}' \in \mathbb{R}^3$:

$$
\tilde{\boldsymbol{\omega}} = \dot{\mathbf{A}}\mathbf{A}^T, \qquad
\tilde{\boldsymbol{\omega}}' = \mathbf{A}^T\dot{\mathbf{A}} \qquad \Longleftrightarrow \qquad
\dot{\mathbf{A}} = \tilde{\boldsymbol{\omega}}\mathbf{A} = \mathbf{A}\tilde{\boldsymbol{\omega}}'
$$

Comparing $\tilde{\boldsymbol{\omega}} = \mathbf{A}\tilde{\boldsymbol{\omega}}'\mathbf{A}^T = \widetilde{\mathbf{A}\boldsymbol{\omega}'}$ confirms the expected frame transformation $\boldsymbol{\omega} = \mathbf{A}\boldsymbol{\omega}'$.

Now substitute $\mathbf{A} = \mathbf{G}\mathbf{L}^T$ and $\dot{\mathbf{A}} = 2\mathbf{G}\dot{\mathbf{L}}^T = 2\dot{\mathbf{G}}\mathbf{L}^T$ into $\tilde{\boldsymbol{\omega}}' = \mathbf{A}^T\dot{\mathbf{A}}$:

$$
\tilde{\boldsymbol{\omega}}' = (\mathbf{L}\mathbf{G}^T)(2\mathbf{G}\dot{\mathbf{L}}^T) = 2\mathbf{L}(\mathbf{I}_4 - \mathbf{p}\mathbf{p}^T)\dot{\mathbf{L}}^T = 2\mathbf{L}\dot{\mathbf{L}}^T
$$

where the $\mathbf{p}\mathbf{p}^T$ term vanished because $\mathbf{L}\mathbf{p} = \mathbf{0}$. Let us expand $2\mathbf{L}\dot{\mathbf{L}}^T$ directly:

$$
\begin{aligned}
2\mathbf{L}\dot{\mathbf{L}}^T &= 2\begin{bmatrix} -\mathbf{e} & -\tilde{\mathbf{e}} + e_0\mathbf{I}_3 \end{bmatrix} \begin{bmatrix} -\dot{\mathbf{e}}^T \\ \tilde{\dot{\mathbf{e}}} + \dot{e}_0\mathbf{I}_3 \end{bmatrix} \\
&= 2\left(\mathbf{e}\dot{\mathbf{e}}^T - \tilde{\mathbf{e}}\tilde{\dot{\mathbf{e}}} - \dot{e}_0\tilde{\mathbf{e}} + e_0\tilde{\dot{\mathbf{e}}} + e_0\dot{e}_0\mathbf{I}_3\right)
\end{aligned}
$$

Using $\tilde{\mathbf{e}}\tilde{\dot{\mathbf{e}}} = \dot{\mathbf{e}}\mathbf{e}^T - (\mathbf{e}^T\dot{\mathbf{e}})\mathbf{I}_3$ and the differentiated unit-norm constraint $e_0\dot{e}_0 + \mathbf{e}^T\dot{\mathbf{e}} = 0$:

$$
2\mathbf{L}\dot{\mathbf{L}}^T = 2\left(\mathbf{e}\dot{\mathbf{e}}^T - \dot{\mathbf{e}}\mathbf{e}^T - \dot{e}_0\tilde{\mathbf{e}} + e_0\tilde{\dot{\mathbf{e}}}\right)
$$

Check the identity $\widetilde{\tilde{\mathbf{e}}\dot{\mathbf{e}}} = \dot{\mathbf{e}}\mathbf{e}^T - \mathbf{e}\dot{\mathbf{e}}^T$ (since $\tilde{\mathbf{a}}\tilde{\mathbf{b}} - \tilde{\mathbf{b}}\tilde{\mathbf{a}} = \mathbf{b}\mathbf{a}^T - \mathbf{a}\mathbf{b}^T = \widetilde{\mathbf{a}\times\mathbf{b}}$), so $\mathbf{e}\dot{\mathbf{e}}^T - \dot{\mathbf{e}}\mathbf{e}^T = -\widetilde{\tilde{\mathbf{e}}\dot{\mathbf{e}}}$. Therefore every term on the right is a skew-symmetric matrix:

$$
\tilde{\boldsymbol{\omega}}' = 2\,\widetilde{\left(-\dot{e}_0\mathbf{e} - \tilde{\mathbf{e}}\dot{\mathbf{e}} + e_0\dot{\mathbf{e}}\right)} = \widetilde{2\mathbf{L}\dot{\mathbf{p}}}
$$

Extracting the axial vector (and repeating identically for $\tilde{\boldsymbol{\omega}} = \dot{\mathbf{A}}\mathbf{A}^T = 2\dot{\mathbf{G}}\mathbf{G}^T = -2\mathbf{G}\dot{\mathbf{G}}^T$) yields the celebrated **Euler-parameter angular velocity relations**:

$$
\boldsymbol{\omega} = 2\mathbf{G}\dot{\mathbf{p}}, \qquad \boldsymbol{\omega}' = 2\mathbf{L}\dot{\mathbf{p}}
$$

Now left-multiply $\boldsymbol{\omega}' = 2\mathbf{L}\dot{\mathbf{p}}$ by $\frac{1}{2}\mathbf{L}^T$ and invoke Identity 3 ($\mathbf{L}^T\mathbf{L} = \mathbf{I}_4 - \mathbf{p}\mathbf{p}^T$) together with $\mathbf{p}^T\dot{\mathbf{p}} = 0$:

$$
\frac{1}{2}\mathbf{L}^T\boldsymbol{\omega}' = \mathbf{L}^T\mathbf{L}\dot{\mathbf{p}} = (\mathbf{I}_4 - \mathbf{p}\mathbf{p}^T)\dot{\mathbf{p}} = \dot{\mathbf{p}} - \mathbf{p}\underbrace{(\mathbf{p}^T\dot{\mathbf{p}})}_{0} = \dot{\mathbf{p}}
$$

This yields the **inverse kinematic differential equation** used at every RK4 stage of `msim-core`:

$$
\dot{\mathbf{p}} = \frac{1}{2}\mathbf{L}(\mathbf{p})^T\boldsymbol{\omega}' = \frac{1}{2}\mathbf{G}(\mathbf{p})^T\boldsymbol{\omega}
$$

Written out explicitly component-by-component:

$$
\begin{bmatrix} \dot{e}_0 \\ \dot{e}_1 \\ \dot{e}_2 \\ \dot{e}_3 \end{bmatrix}
= \frac{1}{2}
\begin{bmatrix}
-e_1 & -e_2 & -e_3 \\
 e_0 & -e_3 &  e_2 \\
 e_3 &  e_0 & -e_1 \\
-e_2 &  e_1 &  e_0
\end{bmatrix}
\begin{bmatrix} \omega'_x \\ \omega'_y \\ \omega'_z \end{bmatrix}
$$

> **Crucial Geometric Invariant:** Take the dot product of $\dot{\mathbf{p}} = \frac{1}{2}\mathbf{L}^T\boldsymbol{\omega}'$ with $\mathbf{p}$:
> $$
> \frac{d}{dt}\left(\frac{1}{2}\mathbf{p}^T\mathbf{p}\right) = \mathbf{p}^T\dot{\mathbf{p}} = \frac{1}{2}\mathbf{p}^T\mathbf{L}^T\boldsymbol{\omega}' = \frac{1}{2}\underbrace{(\mathbf{L}\mathbf{p})^T}_{\mathbf{0}^T}\boldsymbol{\omega}' = 0
> $$
> In continuous time, $\dot{\mathbf{p}} = \frac{1}{2}\mathbf{L}^T\boldsymbol{\omega}'$ is **automatically tangent to the unit hypersphere $S^3$**! As long as a body starts with $\|\mathbf{p}(0)\|_2 = 1$, exact integration preserves $\|\mathbf{p}(t)\|_2 = 1$ forever without requiring an explicit constraint $\mathbf{p}^T\mathbf{p} - 1 = 0$ or a Lagrange multiplier. In `msim-core`, classical RK4 at $h = 0.001\,\text{s}$ keeps $|\|\mathbf{p}\|^2 - 1| < 10^{-8}$ over full simulations without any post-step renormalization.

### 3.6 Spatial Point Position, Velocity & Acceleration

Consider a point $P$ rigidly attached to body $i$ at constant body-frame coordinates $\mathbf{s}'_i$ ($\dot{\mathbf{s}}'_i = \mathbf{0}$). Its global position is:

$$
\mathbf{r}_i^P = \mathbf{R}_i + \mathbf{s}_i = \mathbf{R}_i + \mathbf{A}_i \mathbf{s}'_i
$$

Using $\dot{\mathbf{A}}_i = \mathbf{A}_i\tilde{\boldsymbol{\omega}}'_i$, the time derivative of the rotated vector $\mathbf{s}_i = \mathbf{A}_i\mathbf{s}'_i$ is:

$$
\dot{\mathbf{s}}_i = \dot{\mathbf{A}}_i\mathbf{s}'_i = \mathbf{A}_i\tilde{\boldsymbol{\omega}}'_i\mathbf{s}'_i = -\mathbf{A}_i\tilde{\mathbf{s}}'_i\boldsymbol{\omega}'_i
$$

where the last equality applies cross-product anti-commutativity $\tilde{\boldsymbol{\omega}}'_i\mathbf{s}'_i = -\tilde{\mathbf{s}}'_i\boldsymbol{\omega}'_i$ to pull the quasi-velocity $\boldsymbol{\omega}'_i$ to the far right! Therefore, the global **velocity** of point $P$ is:

$$
\dot{\mathbf{r}}_i^P = \dot{\mathbf{R}}_i + \mathbf{A}_i\tilde{\boldsymbol{\omega}}'_i\mathbf{s}'_i = \dot{\mathbf{R}}_i - \mathbf{A}_i\tilde{\mathbf{s}}'_i\boldsymbol{\omega}'_i
= \begin{bmatrix} \mathbf{I}_3 & -\mathbf{A}_i\tilde{\mathbf{s}}'_i \end{bmatrix} \begin{bmatrix} \dot{\mathbf{R}}_i \\ \boldsymbol{\omega}'_i \end{bmatrix}
$$

Differentiating $\dot{\mathbf{r}}_i^P = \dot{\mathbf{R}}_i + \mathbf{A}_i\tilde{\boldsymbol{\omega}}'_i\mathbf{s}'_i$ once more (using $\dot{\mathbf{A}}_i = \mathbf{A}_i\tilde{\boldsymbol{\omega}}'_i$ and $\tilde{\dot{\boldsymbol{\omega}}}'_i\mathbf{s}'_i = -\tilde{\mathbf{s}}'_i\dot{\boldsymbol{\omega}}'_i$) gives the global **acceleration** of point $P$:

$$
\ddot{\mathbf{r}}_i^P = \ddot{\mathbf{R}}_i + \dot{\mathbf{A}}_i\tilde{\boldsymbol{\omega}}'_i\mathbf{s}'_i + \mathbf{A}_i\tilde{\dot{\boldsymbol{\omega}}}'_i\mathbf{s}'_i
= \underbrace{\ddot{\mathbf{R}}_i}_{\text{CG}} \underbrace{- \mathbf{A}_i\tilde{\mathbf{s}}'_i\dot{\boldsymbol{\omega}}'_{i}}_{\text{tangential}} + \underbrace{\mathbf{A}_i\tilde{\boldsymbol{\omega}}'_i\tilde{\boldsymbol{\omega}}'_i\mathbf{s}'_i}_{\text{centripetal}}
$$

> **Historical Lesson (Fix C8 — Non-Commutativity of $\mathbf{A}_i$ and $\tilde{\mathbf{s}}'_i$):** Note carefully that $\mathbf{A}_i\tilde{\mathbf{s}}'_i \neq \tilde{\mathbf{s}}'_i\mathbf{A}_i$ in general! Instead, by orthogonal similarity (Identity 6 of §3.2), $\mathbf{A}_i\tilde{\mathbf{s}}'_i = \widetilde{(\mathbf{A}_i\mathbf{s}'_i)}\mathbf{A}_i = \tilde{\mathbf{s}}_i\mathbf{A}_i$. An early pre-v0.4.0 version of `msim-core` mistakenly wrote $-\tilde{\mathbf{s}}'_i\mathbf{A}_i$ instead of $-\mathbf{A}_i\tilde{\mathbf{s}}'_i$ in the spherical Jacobian — a bug caught and resolved as **C8**. Keeping $\mathbf{A}_i$ on the left of the local skew matrix $\tilde{\mathbf{s}}'_i$ guarantees the right transformation order.

### 3.7 Extracting Euler Parameters from a Rotation Matrix: Shepperd's Method

Converting an initial orientation from Euler angles or a rotation matrix $\mathbf{A} \in SO(3)$ into Euler parameters $\mathbf{p}$ is required whenever a model is initialized. Summing the diagonal entries of $\mathbf{A}(\mathbf{p})$ gives the trace:

$$
\operatorname{tr}(\mathbf{A}) = A_{00} + A_{11} + A_{22} = 4e_0^2 - 1 \implies e_0 = \frac{1}{2}\sqrt{1 + \operatorname{tr}(\mathbf{A})}
$$

The off-diagonal differences yield:

$$
A_{21} - A_{12} = 4e_0 e_1, \qquad A_{02} - A_{20} = 4e_0 e_2, \qquad A_{10} - A_{01} = 4e_0 e_3
$$

The 2011 thesis's `Amat_Euler.m` used this single formula, dividing by $4e_0$ — which **divides by zero** at any $180^\circ$ half-turn ($\theta = \pi \implies e_0 = 0$) and loses precision whenever $e_0$ is small.

Modern `msim-mathlib/include/mathlib/Rotation.h` (`ml::toEulerParameters`) replaces this with **Shepperd's 4-branch method**:

1. Observe the four identities:
   $$
   4e_0^2 = 1 + \operatorname{tr}(\mathbf{A}), \qquad
   4e_1^2 = 1 + 2A_{00} - \operatorname{tr}(\mathbf{A}), \qquad
   4e_2^2 = 1 + 2A_{11} - \operatorname{tr}(\mathbf{A}), \qquad
   4e_3^2 = 1 + 2A_{22} - \operatorname{tr}(\mathbf{A})
   $$
2. Because $e_0^2 + e_1^2 + e_2^2 + e_3^2 = 1$, the largest of the four quantities is guaranteed to be at least $1/4$, so its square root is at least $1/2$!
3. Select the branch corresponding to $\max(\operatorname{tr}(\mathbf{A}), A_{00}, A_{11}, A_{22})$, compute that component via $\frac{1}{2}\sqrt{\cdot}$, and solve for the remaining three components by dividing symmetric sums/differences of off-diagonal entries by $4 e_{\text{max}}$ (never dividing by less than $2$).
4. Finally, canonicalize to the upper hemisphere by negating $\mathbf{p}$ if $e_0 < 0$ (since $-\mathbf{p}$ represents the identical rotation).

---

## 4. Architecture Comparison: 7-Velocity Euler Parameters vs. `msim-core`'s 7-Position / 6-Quasi-Velocity Engine

A pivotal design choice distinguishes pure Euler-parameter textbooks (and the thesis's `KinematicSim3D.m`) from `msim-core`'s `msim::spatial` engine:

| Aspect | Pure 7-Velocity Formulation ($\dot{\mathbf{q}}_i = [\dot{\mathbf{R}}_i^T, \dot{\mathbf{p}}_i^T]^T$) | `msim-core` 7-Pos / 6-Quasi-Velocity Formulation (`msim::spatial`) |
|---|---|---|
| **Position vector $\mathbf{q}_i$** | $[\mathbf{R}_i^T, \mathbf{p}_i^T]^T \in \mathbb{R}^7$ | $[\mathbf{R}_i^T, \mathbf{p}_i^T]^T \in \mathbb{R}^7$ (`BodyDOF = 7 * n_b`) |
| **Velocity vector** | $\dot{\mathbf{q}}_i = [\dot{\mathbf{R}}_i^T, \dot{\mathbf{p}}_i^T]^T \in \mathbb{R}^7$ | $\mathbf{v}_i = [\dot{\mathbf{R}}_i^T, \boldsymbol{\omega}'^T_i]^T \in \mathbb{R}^6$ (`BodyDOFd = 6 * n_b`) |
| **State vector $\mathbf{Y}$** | $14 n_b$ entries | **$13 n_b$ entries** (`7*n_b` positions + `6*n_b` quasi-velocities) |
| **Rotational inertia block** | State-dependent $4\times 4$ matrix $\mathbf{J}^*_i = 4\mathbf{L}_i^T\mathbf{I}'_i\mathbf{L}_i$ (singular along $\mathbf{p}_i$!) | Constant diagonal $3\times 3$ matrix $\mathbf{I}'_i = \operatorname{diag}(I_{xx}, I_{yy}, I_{zz})$ |
| **Normalization constraint** | Mandatory: $\mathbf{p}_i^T\mathbf{p}_i - 1 = 0$ adds $n_b$ rows & $n_b$ multipliers | **Not needed:** $\dot{\mathbf{p}}_i = \frac{1}{2}\mathbf{L}_i^T\boldsymbol{\omega}'_i$ preserves $\|\mathbf{p}_i\| = 1$ naturally |
| **Constraint Jacobian size** | $J \times 7 n_b$ using $3\times 4$ helper $\mathbf{B}(\mathbf{p}_i, \mathbf{s}'_i) = 2(\mathbf{G}_i\bar{\mathbf{s}}'_i + \mathbf{s}'_i\mathbf{p}_i^T)$ | Compact $J \times 6 n_b$ using $3\times 3$ blocks $-\mathbf{A}_i\tilde{\mathbf{s}}'_i$ |
| **Schur complement speed** | Requires inverting dense $4\times 4$ blocks (impossible without $\mathbf{p}^T\mathbf{p}=1$ row) | Trivial scalar division $\mathbf{M}^{-1} = \operatorname{diag}(m_i^{-1}, \dots, I_{zz,i}^{-1})$ in $\mathcal{O}(n_b)$ |

### Theory-to-Code: `msim::spatial::Coordinate` & `ml::Rotation`

In `msim-core/include/msim/3D/gencoordinate.h`, `msim::spatial::Coordinate` stores:

- `q` of size $7 n_b \times 1$: body $i$ occupies `7*i + 0..2` ($x_i, y_i, z_i$) and `7*i + 3..6` ($e_{0,i}, e_{1,i}, e_{2,i}, e_{3,i}$).
- `qd` and `qdd` of size $6 n_b \times 1$: body $i$ occupies `6*i + 0..2` ($\dot{x}_i, \dot{y}_i, \dot{z}_i$) and `6*i + 3..5` ($\omega'_{x,i}, \omega'_{y,i}, \omega'_{z,i}$).
- `GetRotationMatrix(i)` computes $\mathbf{A}(\mathbf{p}_i) = (2e_0^2 - 1)\mathbf{I}_3 + 2\mathbf{e}\mathbf{e}^T + 2e_0\tilde{\mathbf{e}}$ directly (bit-for-bit identical to `ml::toRotationMatrix(StaticMatrix<4, 1>)` in `msim-mathlib/include/mathlib/Rotation.h`). Unlike 2D, `spatial::Coordinate` does **not** cache $\mathbf{A}_i$: profiling showed that caching slowed 3D spring-damper and free-body benchmarks by 3–5% because computing $\mathbf{A}$ from $\mathbf{p}$ is purely arithmetic with zero transcendental calls.
- Inside `odefunspat` (`msim-core/src/3D/simenvironment.cpp`), $\mathbf{L}(\mathbf{p}_i)$ is constructed inline column-by-column and multiplies $\boldsymbol{\omega}'_i$ to write $\dot{\mathbf{p}}_i = \frac{1}{2}\mathbf{L}_i^T\boldsymbol{\omega}'_i$ directly into `dY(7*i + 3 .. 7*i + 6)`.

> **Code Note — Legacy Stub:** `msim::spatial::Coordinate::GetRotationMatrixDerivative(uint32_t)` (`include/msim/3D/gencoordinate.h`) is an unused legacy stub left over from an early copy of the 2D header; it has zero callers anywhere in `msim-core` because all 3D constraints differentiate directly with respect to body-frame quasi-velocities $\boldsymbol{\omega}'_i$ via $-\mathbf{A}_i\tilde{\mathbf{s}}'_i$.

---

## 5. Summary & Key Formulas

| Domain | Position $\mathbf{r}_i^P$ | Velocity $\dot{\mathbf{r}}_i^P$ | Acceleration $\ddot{\mathbf{r}}_i^P$ | Orientation Rate |
|---|---|---|---|---|
| **Planar (2D)** | $\mathbf{R}_i + \mathbf{A}_i\mathbf{s}'_i$ | $\dot{\mathbf{R}}_i + \dot{\phi}_i\mathbf{B}_i\mathbf{s}'_i$ | $\ddot{\mathbf{R}}_i + \ddot{\phi}_i\mathbf{B}_i\mathbf{s}'_i - \dot{\phi}_i^2\mathbf{A}_i\mathbf{s}'_i$ | $\dot{\phi}_i$ |
| **Spatial (3D)** | $\mathbf{R}_i + \mathbf{A}_i\mathbf{s}'_i$ | $\dot{\mathbf{R}}_i - \mathbf{A}_i\tilde{\mathbf{s}}'_i\boldsymbol{\omega}'_i$ | $\ddot{\mathbf{R}}_i - \mathbf{A}_i\tilde{\mathbf{s}}'_i\dot{\boldsymbol{\omega}}'_i + \mathbf{A}_i\tilde{\boldsymbol{\omega}}'_i\tilde{\boldsymbol{\omega}}'_i\mathbf{s}'_i$ | $\dot{\mathbf{p}}_i = \frac{1}{2}\mathbf{L}_i^T\boldsymbol{\omega}'_i$ |

---

**Previous:** [Course Syllabus, Historical Lineage & Notation](index.md) | **Next Lecture:** [Lecture 2: Planar Kinematic Constraints (2D)](02-planar-constraints.md)
