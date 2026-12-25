# Thin shells in air: coupling — mathematical specification

**Status:** v0.1, 2026-10-03, for review, pre-implementation. Nothing in this document is built.
Two independent review passes on 2026-10-03 (derivations re-done with sympy and small
finite-volume models; every code and document citation opened) found four errors, all fixed in
this version: the sign of the ledger's `mom_tan`, the pocket correction for pockets that share a
wall, the mass-only oracle's one-sweep claim, and a sign in Appendix B.3.
**Basis:** the design spec [`aero-design-spec.md`](aero-design-spec.md) v0.1, cited as **DS**; the
contact solver's math spec [`al-ipc-math-spec.md`](al-ipc-math-spec.md), cited as **MS**; Cirrus as
imported in `src/cirrus/` [W25]; duo_solver's coupling v5 (`doc/coupling-v5-admm-proposal.md` and
`doc/coupling-v5-implementation-plan.md` there), cited as **duo**. The review of DS on 2026-10-02
(physics, mathematics, the three code bases and the prior work) is folded in; §12 lists every
place where this document departs from DS and why.
**What this document is.** The coupled time step of DS §5, written out to the point where every
operator, unit, sign and stopping rule is fixed, so that the implementation plan of S3 (DS §8) can
be written against it. The shell solver's internals are MS; the air solver's are Cirrus. Both enter
here as black boxes with the interface of §13.

---

## 0. Scope and reading guide

**In scope.** The sheet as walls in the air grid (§3); the coupled problem the step solves (§4); the
consensus-ADMM step: its sweeps, residuals, commit and warm start (§5); the one term the shell
solver gains (§6); the Robin Poisson problem the air solver gains (§7); the penalty (§8); the step
size and its check (§9); the ledger (§10); the relation to [G05] and to partitioned Robin schemes
(§11); the deviations from DS (§12); the interface each solver must provide (§13); validation (§14).

**Out of scope.** Flow-map advection near walls, refinement and the grid's adaptation (DS §3.6–3.7
describe them; §9 here only states what the step needs from them); the shell's material model and
its bending convention; the scene (DS §2).

**Reading order for implementers.** §1–§2, then §5 (the step), then §3 and §6–§7 (what each side
computes), then §8–§10. Appendix A derives the air subproblem, Appendix B the scalar model that
fixes the sweep rules, Appendix C the staircase identities.

**Notation.** $h$ is the time step and $\Delta x$ a cell size (DS convention). A quantity with
superscript $n$ belongs to the start of the step, $n{+}1$ to its end, $k$ to a sweep.

---

## 1. Notation and state

### 1.1 Air

| Symbol | Meaning |
| --- | --- |
| $c$ | a fluid cell (a leaf cell of the octree); $\mathcal D$ the Dirichlet cells of the open boundary, where $q = 0$ |
| $f$ | a face, with axis $e_f \in \{e_x, e_y, e_z\}$, area $A_f$, lower cell $c^-_f$ and upper cell $c^+_f$ along $e_f$ |
| $\delta_f$ | distance between the two cell centres: $\Delta x$ between equal levels, $1.5\,\Delta x$ at a coarse–fine face (Cirrus's rule, `GMGSolver.cu:26-34`) |
| $V_f = A_f\,\delta_f$ | the face's control volume |
| $\mathcal O,\ \mathcal W,\ \mathcal S$ | open faces; walls (§3); solid faces with a prescribed velocity $u_{\mathcal S}$ (the floor, the dryer, triangles whose vertices are all held or prescribed) |
| $u_f$ | face velocity along $e_f$ (MAC); $u^*$ after advection, $u^{n+1}$ after the commit |
| $s_{c,f}$ | $+1$ if $c = c^-_f$ (the face is on $c$'s upper side), $-1$ if $c = c^+_f$, $0$ otherwise |
| $D$ | divergence, $(Du)_c = \sum_{f \in \partial c} s_{c,f}\,A_f\,u_f$, in m³/s; $D_{\mathcal O}, D_{\mathcal W}, D_{\mathcal S}$ its restriction to a face set |
| $D^\top$ | $(D^\top q)_f = A_f\,(q_{c^-_f} - q_{c^+_f})$: minus the area-weighted jump of $q$ across $f$ |
| $q_c$ | pressure impulse of the step, $q = h\,p$, in Pa·s; the unknown of every Poisson solve |
| $L = D_{\mathcal O}\,(\rho V)^{-1}\,D_{\mathcal O}^\top$ | the Laplacian with the walls closed, in m⁴/kg |
| $\rho$ | air density |
| $\mathcal P$ | a pocket: a connected component of fluid cells, connected through open faces, containing no Dirichlet cell (§3.6) |

### 1.2 Walls

| Symbol | Meaning |
| --- | --- |
| $t_f$ | the triangle whose crossing made $f$ a wall; $n_f := n_{t_f}$ its unit normal, frozen for the step |
| $b_f \in \mathbb R^3$ | barycentric weights of the crossing point on $t_f$ |
| $\tau_f = e_f \cdot n_f \in [-1, 1]$ | tilt of the wall: the fraction of the sheet's normal speed the face sees |
| $N$ | wall × vertex, $(Nv)_f = n_f^\top \sum_{i \in t_f} b_{f,i}\,v_i$: the sheet's normal speed at the crossing, m/s |
| $C = D_{\mathcal W}\,\mathrm{diag}(\tau)$ | cell × wall, $(C\nu)_c = \sum_{f \in \mathcal W \cap \partial c} s_{c,f}\,A_f\,\tau_f\,\nu_f$, in m²; the wall part of the divergence applied to normal speeds |
| $\nu_f$ | the wall speed: the air's copy of the sheet's normal speed at $f$, m/s; the consensus variable |
| $\tilde\sigma_f$, $\hat\nu_f$ | the Robin datum the shell hands the air, and the target the air hands the shell, in a sweep (§5.1), m/s |
| $\beta_f$ | the penalty of wall $f$, in kg (§8) |
| $J_f$ | the impulse the air exerts on the sheet at wall $f$, along $n_f$, in kg·m/s; $J = C^\top q$ |
| $\kappa_f = A_f^2\tau_f^2/\beta_f$ | the wall's Robin face coefficient, in m⁴/kg (§7) |
| $m_f = \sigma_s A_f |\tau_f|$ | the sheet mass the wall stands for (§8.1); $\sigma_s$ the sheet's areal density |

### 1.3 Shell

| Symbol | Meaning |
| --- | --- |
| $x, v$ | vertex positions and velocities; $x^n, v^n$ at the start of the step; $v = (x - x^n)/h$ |
| $M$ | lumped mass matrix (MS §1); $m_i$ its diagonal |
| $\mathcal F, \mathcal P_{\rm sh}$ | free and prescribed vertices (MS §1); $\mathcal H \subset \mathcal F$ the held vertices of a `dirichlet` region with `release_frame` (§3.5) |
| $\mathcal I$ | interface vertices: $i \in \mathcal F \setminus \mathcal H$ with $i \in t_f$ for some wall $f$ |
| $E(\hat x)$ | the incremental potential of MS §2 in the solver's units, kg·m²: $\tfrac12 (\hat x - \tilde x)^\top M (\hat x - \tilde x) + h^2 U(\hat x)$, with the AL contact of MS §5–§9 around it |
| $e_s(v) = E(x^n + h v)/h^2$ | the same in joules, as a function of the velocity |
| $\tilde v = v^n + h M^{-1} f_{\rm ext}$ | the inertia target in velocity form ($\tilde x = x^n + h \tilde v$) |

### 1.4 Units

$e_s$, $e_a$: J. $E$: kg·m² (= $h^2 \times$ J). $v, \nu, u, \tilde\sigma$: m/s. $q$: Pa·s = kg/(m·s).
$J$: kg·m/s. $\beta$, $m_f$, $C^\top L^{-1} C$: kg. $C$: m². $L$, $\kappa$: m⁴/kg. $\lvert\cdot\rvert$ of a
vector is its Euclidean norm; $\|\cdot\|_\infty$ a maximum over its index set.

---

## 2. The two subsystems

### 2.1 Shell

The shell's step without air is MS §2–§15: the minimizer of $E$ over $\hat x_{\mathcal F}$,
subject to the AL contact, CCD-certified anchor and friction of MS §5–§13, returning $x^{n+1}$ and
$v^{n+1} = (x^{n+1} - x^n)/h$. In velocity form the stationarity condition is implicit Euler,

$$
M\,(v - \tilde v) + h\,\nabla U(x^n + h v) + (\text{contact and friction}) = 0,
\qquad \nabla e_s(v) = M(v - \tilde v) + h\nabla U.
$$

The air enters the shell in exactly two ways (§6): an impulse $I_i$ per vertex, which moves the
inertia target, $\tilde x_i \leftarrow \tilde x_i + h\,m_i^{-1} I_i$; and a quadratic term per wall
in the vertices' normal displacements. Nothing else in MS changes.

### 2.2 Air

Cirrus's step (`FluidEuler.h:1054-1077`) advects the velocity, applies external forces and the
velocity boundary conditions, and projects; $u^*$ here is the velocity entering the projection, after
all of those. The projection is the constrained minimization

$$
\min_{u}\ \tfrac12 \sum_f \rho V_f\,(u_f - u^*_f)^2
\quad\text{s.t.}\quad (Du)_c = 0 \ \ \forall c,
$$

whose solution is $u = u^* + (\rho V)^{-1} D^\top q$ with $D(\rho V)^{-1}D^\top q = -Du^*$. With the
sign conventions of §1.1, $q = h\,p$: $(\rho V_f)^{-1}(D^\top q)_f = (q_{c^-} - q_{c^+})/(\rho\,\delta_f)$
is $-h\,\partial_f p/\rho$, the pressure-impulse kick (Appendix A).

**Cirrus's variable.** Cirrus solves $\mathsf A\,x = D u^*$ with the negative Laplacian
$\mathsf A = \rho L$: the per-face coefficient $1/(\delta_f\Delta x)$ of `GMGSolver.cu:12-39` times the
cell volume $\Delta x^3$ at `GMGSolver.cu:75` gives $A_f/\delta_f$, with no $\rho$; the right-hand side
is the volume divergence (`PoissonSolver.cu:123-124`). It then adds
$u_f \mathrel{+}= (x_{c^+} - x_{c^-})/\delta_f$ (`PoissonSolver.cu:184-196`). So $x = -q/\rho = -h\,p/\rho$
(DS §3). Every equation below is written in $q$; §7.4 gives the translation.

### 2.3 The air as a function of the walls

Let the walls move at speeds $\nu$ (normal speeds, §3) and the solid faces at $u_{\mathcal S}$. The
air's projection with these boundary fluxes,

$$
e_a(\nu) \;=\; \min_{u_{\mathcal O}}\ \tfrac12\sum_{f\in\mathcal O}\rho V_f (u_f - u^*_f)^2
\quad\text{s.t.}\quad D_{\mathcal O}u_{\mathcal O} + C\nu + D_{\mathcal S}u_{\mathcal S} = 0,
$$

is a convex quadratic in $\nu$ (Appendix A):

$$
e_a(\nu) = \tfrac12\, r(\nu)^\top L^{-1} r(\nu),\qquad r(\nu) = D_{\mathcal O}u^* + C\nu + D_{\mathcal S}u_{\mathcal S},
\qquad \nabla e_a(\nu) = C^\top L^{-1} r(\nu) = -C^\top q(\nu),
$$

with $q(\nu)$ the pressure impulse of that projection. Its Hessian $\mathbb A = C^\top L^{-1} C$ is
the **added-mass matrix** of the walls, SPD, dense, in kg. $-\nabla e_a(\nu) = C^\top q =: J$ is the
impulse the air exerts on the walls. (On a pocket $L$ is singular; $L^{-1}$ is read on the range of
$D_{\mathcal O}$, §3.6.)

---

## 3. The sheet as walls

### 3.1 Wall set

At the start of the step, at $x^n$ and with the triangle normals $n_t$ of $x^n$: a face $f$ between
two finest-level fluid cells is a wall when the segment $[\,\mathrm{centre}(c^-_f), \mathrm{centre}(c^+_f)\,]$
crosses a triangle $t$ (the wall rule, DS §4, P2). The crossing fixes $t_f$, $b_f$ and $\tau_f$. All
of them, and the normals, are frozen for the step (DS D6, §5.2). Requirements on the grid (DS §3
item 6): every cell within a band of the sheet is on the finest level, so no coarse–fine face is
ever a wall and no $1.5\Delta x$ connection crosses the sheet; the band is $k \ge 2$ cells plus the
sheet's motion per step (§9).

- Segment–triangle tests use robust predicates; a crossing on an edge shared by two triangles is
  counted once (DS §4).
- **Several crossings** of one segment (stacked layers, the keel): the face is one wall, and $t_f$,
  $b_f$, $\tau_f$ are those of the crossing nearest the face centre (DS §4). Alternatives (DS R4)
  are a decision of S2.
- **Orientation.** Flipping $n_t$ flips $\tau_f$, $(Nv)_f$, $\nu_f$ and $J_f$ together; every product
  that reaches the air or the shell ($\tau_f\nu_f$, $\beta_f(\ldots)^2$, $N^\top J$) is invariant. The
  mesh orientation is used as given, consistently within the step.
- **Open edges.** Faces whose segment crosses no triangle stay open; flow goes around the sheet's
  edges (DS §4).

### 3.2 What the air sees

The face velocity of a wall is the normal speed of the sheet at the crossing, seen through the tilt:

$$
u_f = \tau_f\,(Nv)_f = (e_f\cdot n_f)\;n_f^\top\!\sum_{i\in t_f} b_{f,i}\,v_i .
$$

Tangential motion of the sheet makes no flux: the walls slip (DS D5). In the air's divergence the
walls contribute $(D_{\mathcal W}\,\mathrm{diag}(\tau)\,Nv)_c = (CNv)_c$, which is DS §4's $C = D_W B$
with $B = \mathrm{diag}(\tau)N$.

### 3.3 Staircase identities (Appendix C)

For a plane patch of area $A_t$ and normal $n$ the walls it creates satisfy, up to boundary terms of
order (perimeter × $\Delta x$),

$$
\sum_{f\in\mathcal W(t)} A_f\,|\tau_f| = A_t,
\qquad
\sum_{f\in\mathcal W(t)} A_f\,\tau_f^2 = A_t\sum_a |n_a|^3 \;\le\; A_t .
$$

Consequences:

- **Flux.** The staircase's net flux $\sum_f A_f|\tau_f|\,\nu$ equals the sheet's swept volume rate
  $A_t\nu$: closed walls are watertight to the sheet's motion, whatever its orientation.
- **Impulse.** For a pressure-impulse jump $\Delta q$ uniform across the patch, the impulse the walls
  deliver along $n$, $\sum_f \tau_f A_f (q_{c^-} - q_{c^+}) = \Delta q \sum_f A_f|\tau_f| = A_t\Delta q$,
  is the sheet's. For a non-uniform jump the air's momentum change $-\sum_f A_f (q_{c^-}-q_{c^+})\,e_f$
  and the sheet's $\sum_f J_f\,n_f$ differ by a **tangential** term of order $\Delta x$ (Appendix C).
  Energy exchange is exact by construction (§4); global momentum is exact only to that order.
- **The second sum** is what a face-lumped mass $\sigma_s A_f$ would give as normal inertia (G05's
  choice, §11): $0.58\,\sigma_s A_t$ on the grid diagonal. §8.1 uses $m_f = \sigma_s A_f|\tau_f|$ instead,
  which sums to $\sigma_s A_t$ exactly.

### 3.4 Pressure force

The impulse on vertex $i$ over the step is the transpose of $N$:

$$
I_i = (N^\top J)_i = \sum_{f:\ i\in t_f} b_{f,i}\,J_f\,n_f,\qquad J = C^\top q,\quad J_f = \tau_f A_f\,(q_{c^-_f} - q_{c^+_f}).
$$

It acts along triangle normals (DS P1), with the barycentric weights of the crossing, and it is the
exact gradient of $e_a(Nv)$ with respect to $v$ (§2.3). No vertex normal is ever formed (DS §5.1's
reason for P1 is kept; the per-vertex variable itself is not, §12).

### 3.5 Held and prescribed vertices

In contact_solver a `dirichlet` region with `release_frame ≥ 0` does **not** prescribe its vertices
(the mechanism is the implementation spec's IS §5.x, not MS §12). They stay free ($i < n_{\rm free}$,
`scene.cpp:249`), keep their mass (`scene_buffers.cu:181` zeroes prescribed masses only), are
predicted onto their target (`stepper.cu:32-48`) and have their gradient rows masked
(`stepper.cu:325-328`). Call them held, $\mathcal H$. Prescribed vertices $\mathcal P_{\rm sh}$
(collider meshes, `dirichlet` regions without release) are constants of the step (MS §12) with zero
mass. For the coupling both are the same: their velocity over the step is known,
$v_i = (x^\star_i(t+h) - x^n_i)/h$.

- A wall whose triangle has **no** vertex in $\mathcal I$ is a **solid face**: $f \in \mathcal S$ with
  $u_{\mathcal S,f} = \tau_f\,(Nv)_f$ evaluated with the known velocities. It carries no $\nu_f$, no
  $\beta_f$, no $J_f$.
- A wall whose triangle has some vertices in $\mathcal I$ is a wall; in $(Nv)_f$ the known vertices
  contribute a constant, and the shell's wall term (§6.1) has no gradient on them (their rows are
  masked anyway).
- **Release.** At the release frame the patch's vertices join $\mathcal I$; solid faces on its
  triangles become walls at the next step's wall build. Because the dual variable lives on walls,
  nothing per vertex has to be initialized; the new walls take the warm start of §5.6 like any other.
- The gripper's fingers are prescribed colliders in the shell (DS §2, §6.4) and invisible to the
  air (DS P4).
  They must not be driven into the held patch: a pair between a prescribed and a held vertex can be
  resolved by no degree of freedom (MS §6 stalls, §11.2 fires). The scene keeps them at least
  $\hat d + \xi$ away until release (S4).

### 3.6 Pockets and sealed cells

After the walls are built, label the fluid cells into components connected through **open** faces.
A component with a Dirichlet cell is **open**; one without is a **pocket** $\mathcal P$. On a pocket
$\mathbf 1_{\mathcal P}^\top D_{\mathcal O} = 0$, hence $\mathbf 1_{\mathcal P}^\top L = 0$: $L$ is
singular there, and any Poisson problem on it with closed walls is solvable only if the net wall and
solid flux into the pocket vanishes,

$$
Q_{\mathcal P}(w) := \mathbf 1_{\mathcal P}^\top\big(D_{\mathcal W} w + D_{\mathcal S}u_{\mathcal S}\big)
= \sum_{f} s_{\mathcal P,f}\,A_f\,w_f + \mathbf 1_{\mathcal P}^\top D_{\mathcal S}u_{\mathcal S} = 0,
$$

where $w_f = \tau_f\nu_f$ is the wall's face velocity and $s_{\mathcal P,f} = s_{c,f}$ for the single
cell $c \in \mathcal P$ adjacent to $f$ (0 if both or neither are in $\mathcal P$). A cell all of
whose faces are walls or solid is a pocket of one cell. Pockets arise in the scenes this project is
for: air between folded layers once a gap exceeds a cell, air under a sheet landing on the floor
([G05] §4.3 calls them "a rather common difficulty"). Their treatment is in §5.5 (commit) and §7.3
(the Robin solve). Cirrus has no such labelling; when the whole domain is flagged pure Neumann
(`FluidEuler.h:598`) it recentres the PCG residual to zero mean at each iteration
(`ReCenterLeafVoxels`, `PoissonSolver.cu:356-368`, called at `GMGSolver.cu:556, 621`), one global
constant for the whole grid.

---

## 4. The coupled problem

One step solves, for the shell velocity $v$ (with the air's walls following it),

$$
\boxed{\ \min_{v}\ \ e_s(v) + e_a(Nv)\ }
\qquad\Longleftrightarrow\qquad
\begin{cases}
M(v - \tilde v) + h\nabla U(x^n + hv) + (\text{contact}) = N^\top C^\top q,\\[2pt]
D_{\mathcal O}u + C N v + D_{\mathcal S}u_{\mathcal S} = 0,\qquad u = u^* + (\rho V)^{-1}D_{\mathcal O}^\top q .
\end{cases}
$$

The first line is the shell's implicit Euler step driven by the air's pressure impulse on its walls;
the second is the air's projection with the walls moving at the sheet's normal speed. This is the
monolithic, strongly coupled step: the shell and the air agree on the wall flux and on the impulse
within the step, and the impulse is the exact derivative of the air's projection energy, so the
coupling is energy-consistent. Because $e_a$ is a convex quadratic with Hessian
$\mathbb A = C^\top L^{-1}C$, the air is, to the shell, an added inertia $N^\top\mathbb A N$ on the
normal speeds of its wall triangles, dense through $L^{-1}$. The step below never forms it.

Split it with a copy $\nu$ of $Nv$:

$$
\min_{v,\nu}\ e_s(v) + e_a(\nu)\quad\text{s.t.}\quad Nv - \nu = 0,
\qquad
\mathcal L_\beta(v,\nu,J) = e_s(v) + e_a(\nu) - J^\top(Nv - \nu) + \tfrac12\sum_f \beta_f\big((Nv)_f - \nu_f\big)^2 .
$$

$J_f$ is the multiplier of wall $f$. At a saddle point $J = -\nabla e_a(\nu) = C^\top q$: the
multiplier **is** the impulse the air exerts on the sheet, and $N^\top J$ is the shell's load.

---

## 5. The coupled step

### 5.1 Sweep structure

**Amendment (2026-10-27, S7 ruling R12).** Under the s7 profile step 2's datum can be built from $\xi^k = \nu^k + \alpha(N v^k -
\nu^k)$, $\tilde\sigma^k = \xi^k - J^k/\beta$ (`acceleration.relax`, $\alpha$; the dual is still read off the solve, App. A.3 with $\xi$ in
$N v$'s place; the stop test keeps $r_p$ with $N v$, the fixed point and the $\beta$ rule are unchanged). S7 phase 2 measured $\alpha \in
\{1.0, 1.3, 1.5, 1.7\}$ with and without Anderson memory on E4's first 0.2 s and on V4's `tol` scenes
([`aero-s7-measurements.md`](aero-s7-measurements.md) §3.1.1) and **did not adopt over-relaxation: `relax` stays 1.0 (measured, not
adopted)** — every $\alpha > 1$ took more sweeps than $\alpha = 1$ at the same memory (K 4.72 at 1.0, 5.90 at 1.3, 7.96 at 1.5 with
1,309 of 1,560 steps capped), the stiff modes ($\gamma \approx 0.96$) oscillating at $|1 - \alpha\gamma|$ — so under s7 the datum is
$N v^k$ as written below. What is adopted is **Anderson acceleration on $z = (\nu, J/\beta)$ with memory $m = 3$** (`acceleration.anderson`
3 under s7, 0 under the legacy profile; S7 §7.4): the mean sweeps on E4's first 0.2 s 4.7163 → 4.0615 (−13.9 %), no capped step; the
iterate is the plain sweep's output when the residual grows (the drop rule restarts the history). Whether the spec's §7.4 text
should follow is the owner's (S7 R31 (9)).

ADMM on the split of §4, shell first. One **regular sweep** $k \ge 1$ maps $(\nu^k, J^k)$ to
$(\nu^{k+1}, J^{k+1})$:

1. **Shell.** $v^k = \arg\min_v\ e_s(v) + \sum_f \tfrac12\beta_f\big((Nv)_f - \hat\nu^k_f\big)^2$,
   $\hat\nu^k_f = \nu^k_f + J^k_f/\beta_f$. In the solver's units this is MS's step with the wall
   term of §6.1 added. Output $v^k = (x^k - x^n)/h$ on $\mathcal I$.
2. **Air.** $\tilde\sigma^k_f = (Nv^k)_f - J^k_f/\beta_f$. Solve the Robin problem (§7.1)

   $$
   (L + C\beta^{-1}C^\top)\,q^{k+1} = -\big(D_{\mathcal O}u^* + C\tilde\sigma^k + D_{\mathcal S}u_{\mathcal S}\big),
   \qquad \nu^{k+1} = \tilde\sigma^k + \beta^{-1}C^\top q^{k+1}.
   $$
3. **Dual.** $J^{k+1} = J^k - \beta\,(Nv^k - \nu^{k+1})$. Substituting step 2 gives
   $J^{k+1} = C^\top q^{k+1}$ exactly (Appendix A.3): the dual update is read off the Robin solve,
   not accumulated.

**Sweep 0** is different (duo v0.2's first-iterate rule, §12): the shell solves its own step under
the carried impulse as a load and **without** the wall term,

$$
v^0 = \arg\min_v\ e_s(v) - (N^\top J^0)^\top v
\quad\Longleftrightarrow\quad \tilde x_i \leftarrow \tilde x_i + h\,m_i^{-1}(N^\top J^0)_i\ \ (i \in \mathcal I),
$$

followed by step 2 with $\tilde\sigma^0 = Nv^0 - J^0/\beta$ and step 3, giving $(\nu^1, J^1)$. No
$\nu^0$ is needed. Why: with the penalty active from the first solve, a vertex whose shell-side
effective mass equals $\beta$ gets a first iterate halfway between its own step and the previous
velocity, and a cold $J^0 = 0$ misses half of the step's coupled velocity change (Appendix B.3).
With sweep 0 as above, in the scalar model $(\nu^1, J^1)$ is the exact coupled solution for
every $J^0$ whenever $\beta$ equals the shell-side effective mass, and one regular sweep then
returns $v^\star$ exactly (Appendix B.3). With many walls the exactness needs
$N M^{-1} N^\top = \beta^{-1}$, which fails across walls that share a vertex; what remains is the
unbiased start and a contraction of at most $\tfrac12$ on the modes where $\beta$ lies between the shell's and the air's effective masses (§5.3; the condition is stated in §14.5 item 5, amendment of 2026-10-05).

**Reading of the sweeps.** $v^0$ is the shell's step under last step's pressure: the lagged,
explicitly staggered scheme. $\nu^1$ is the Robin projection of it: a one-pass Robin–Neumann
partitioned scheme. $v^1$ is the first shell state that has felt this step's air. Further sweeps
remove the splitting error; at convergence $(v, q)$ solves §4.

### 5.2 Residuals

After the air step of a regular sweep, in m/s:

$$
r_p^k = \max_f\ \big|(Nv^k)_f - \nu^{k+1}_f\big|,
\qquad
r_d^k = \max_f\ \big|\nu^{k+1}_f - \nu^k_f\big| .
$$

$r_p$ is the flux mismatch between the shell and the air at the walls; $\beta\,r_d$ is ADMM's dual
residual (up to the factor $N^\top$ that maps it to the vertices). Together they bound the change
of the shell's forcing between sweeps: $\beta\hat\nu^{k+1} - \beta\hat\nu^k = \beta(\nu^{k+1}-\nu^k) - \beta(Nv^k - \nu^{k+1})$.
The reference scale is the step's own velocity change on the interface,

$$
\Delta v^k = \max\Big(\max_{i\in\mathcal I}\ |v^k_i - v^n_i|,\ \ h\,|g|\Big),\qquad g \text{ the gravitational acceleration},
$$

and the stop test is

$$
r_p^k \le \epsilon_a + \epsilon_r\,\Delta v^k
\quad\text{and}\quad
r_d^k \le \epsilon_a + \epsilon_r\,\Delta v^k ,
$$

evaluated from the first regular sweep on, with a cap $K_{\max}$ on regular sweeps. A tolerance
relative to a flow speed (DS §5.2's $\epsilon U_{\rm ref}$) is not used: per step the sheet's velocity
changes by $O(h\,a) \approx 10^{-3}$ m/s, so any absolute tolerance of order $10^{-2}$ m/s stops after
one sweep in every quiet phase and lets an inertia error of order $\beta$ through at every $h$
(Appendix B.4); it is also undefined in the scenes without a jet (DS V2, V5, V4's falling plate,
V6's landing). $\epsilon_a$ is the floor set by the air's float32 arithmetic (§7.4). Defaults in §5.8.

### 5.3 Convergence (what is and is not claimed)

For the **linearized** problem (fixed contact set, a convex quadratic shell, exact subproblem
solves) the sweep map of §5.1 is a contraction for every $\beta > 0$ and every added-mass ratio. Per
mode with shell-side effective mass $a$ (mass plus $h^2\times$ stiffness) and air-side added mass $b$
the factor is (Appendix B.2; duo proposal §4 has the same formula)

$$
\varrho(\beta) = \frac{ab + \beta^2}{(a+\beta)(b+\beta)},\qquad
\varrho(a) = \tfrac12\ \text{for every } b,\qquad
\lim_{a\to\infty}\varrho = \frac{b}{b+\beta}.
$$

The actual shell is nonconvex (contact, bending, StVK in compression) and solved inexactly (MS §7:
PCG at $10^{-4}$, the $\beta$-weight termination of MS §15, $K_{\min}$). No convergence theorem
covers it; convergence with contact is **empirical**, measured in DS V4 and V6. The shell's own
velocity error $e_v$ floors both residuals, so the shell's inner tolerance is part of this step's
parameters (§5.8). The slow case is a normal motion pinned by contact ($a \to \infty$) against a
large added mass: a sheet one cell above the floor has $b \approx 8m$ in 2D and contracts by
$0.89$ per sweep at $\beta = m$ (about 60 sweeps for $10^{-3}$). That is what the $\beta$ rules of
§8.3 are for.

### 5.4 Commit, shell

After the last regular sweep $K$: $x^{n+1} = x^K$ (the solver's anchor, intersection-free),
$v^{n+1} = v^K$, the contact set and multipliers as MS §14. The shell commits only once the
geometric check of §9.2 has passed; otherwise both sides are discarded (§5.7).

### 5.5 Commit, air

The air is projected once more with the walls **closed** at the committed sheet velocity, the
$\beta \to \infty$ limit of the Robin problem:

$$
w^c_f = \tau_f\,(Nv^{n+1})_f\ \ (f\in\mathcal W),\qquad
L\,q_c = -\big(D_{\mathcal O}u^* + D_{\mathcal W}w^c + D_{\mathcal S}u_{\mathcal S}\big),\qquad
u^{n+1}_{\mathcal O} = u^*_{\mathcal O} + (\rho V)^{-1}D_{\mathcal O}^\top q_c,\quad u^{n+1}_{\mathcal W} = w^c .
$$

In every open component this is solvable and the flux through every wall equals the sheet's motion
exactly: **no leak**, whatever the sweep count (DS D6). On a pocket $\mathcal P$ it is solvable only
if $Q_{\mathcal P}(w^c) = 0$ (§3.6). The Robin solution satisfies this identically
($\mathbf 1_{\mathcal P}^\top$ of its constraint), so at convergence $Q_{\mathcal P}(w^c) \to 0$; at
the sweep cap it does not. Before the commit solve, the wall velocities are corrected by a constant
$c_{\mathcal P}$ per pocket, spread uniformly over each pocket's walls ([G05] §4.3's rule):

$$
w^c_f \leftarrow w^c_f - \sum_{\mathcal P} s_{\mathcal P,f}\,c_{\mathcal P},
\qquad
\sum_{\mathcal P'} G_{\mathcal P\mathcal P'}\,c_{\mathcal P'} = Q_{\mathcal P}(w^c),
\qquad
G_{\mathcal P\mathcal P'} = \sum_f s_{\mathcal P,f}\,s_{\mathcal P',f}\,A_f ,
$$

with $c = 0$ on open components. $G$ is a weighted graph Laplacian over the components: its
diagonal is the pocket's wall area $A_{\mathcal W}(\mathcal P)$, its off-diagonal $-A_f$ for each wall
two pockets share (a middle layer of a stack has a pocket on each side, and correcting one changes
the other's balance, so the pockets cannot be corrected one at a time). The system is tiny (one
unknown per pocket), SPD once the open components are grounded, and leaves every
$Q_{\mathcal P} = 0$; for a single pocket adjacent only to open air it reduces to
$w^c_f \leftarrow w^c_f - s_{\mathcal P,f}\,Q_{\mathcal P}/A_{\mathcal W}(\mathcal P)$. A group of pockets
with no wall to any open component (a sealed box) has $\sum_{\mathcal P} Q_{\mathcal P}$ equal to its
solid inflow, which the scene must make zero; one more $c$ is then grounded. The removed volume
$h\,|Q_{\mathcal P}|$ is the step's **leak**, logged per pocket (§10). A pocket with no wall
($A_{\mathcal W} = 0$) and $Q_{\mathcal P}\ne0$ is a scene error (a solid pumping into a sealed
region) and is reported. On each pocket the closed-wall solve
determines $q_c$ only up to a constant, and that constant **does** reach the sheet: it is the
pocket's pressure level, which pushes on every wall of the pocket. The Robin solve determines it
(through the walls' compliance $\kappa$); the commit therefore fixes the pocket's mean,
$\mathbf 1_{\mathcal P}^\top q_c = \mathbf 1_{\mathcal P}^\top q^{K+1}$, to the level of the last Robin
solve, so that $J_c$ on the pocket's walls is continuous with what the sheet felt. The restated
no-leak property: no leak in open components at any sweep count; in pockets a logged volume error
that vanishes with the sweeps.

The commit also defines $J_c = C^\top q_c$, the impulse the air actually exerted, used by the ledger
(§10) and by the next step's warm start (§5.6).

### 5.6 Warm start

$J^0$ is the pressure-impulse jump of the previous commit across each current wall:

$$
J^0_f = \tau_f\,A_f\,\big((q_c^{\,n})_{c^-_f} - (q_c^{\,n})_{c^+_f}\big),
$$

with $q_c^{\,n}$ the previous step's commit solution carried on the cells (across adaptation by the
grid's own prolongation; $0$ at the first step and on cells created since). Because the previous
commit used closed walls, $q_c^{\,n}$ holds the full pressure jump across the sheet, so $J^0$ is the
best available estimate of this step's impulse on walls that existed, and a smooth extrapolation
onto walls that are new. No shell-side warm start is needed: sweep 0 does not use $\nu$.

The shell's contact set and multipliers are carried **between steps** as in MS §14, and **between
sweeps** as a warm start of the inner solver (§6.3).

### 5.7 Discard and redo

If the geometric check of §9.2 fails after the last sweep, both sides discard: the shell returns to
$x^n$ with the contact state of the step's start (duo's `Stepper::discard`), the air to $u^n$ with its
particles and grid state as before advection (§13.2). The step is redone with $h/2$ from the
advection on, at most $N_{\rm redo}$ times; a step that still fails is committed and flagged in the
ledger.

### 5.8 The step, and its parameters

**Amendment (2026-10-27, S7 ruling R11).** Under the s7 profile the Robin solves of a step are warm-started (`acceleration.robin_warm`:
$x_0$ the previous Robin solve's $x$ for sweeps $k \ge 1$, sweep 0's the last commit's $x$ sampled, S7 §7.3 (i)) and the commit starts
from the step's last Robin solve. The PCG tolerance of the Robin solves (the parameter table's row "PCG tolerance (air)") stays $10^{-6}$
under s7 (`acceleration.robin_tol`, **measured, not adopted** as an inexact rule: S7 phase 2's calibration,
[`aero-s7-measurements.md`](aero-s7-measurements.md) §3.1.2, kept $C = \{10^{-6}\}$; "adaptive" and the fixed $10^{-5}$ to $10^{-3}$ stay
selectable through the key), the commit's at $10^{-6}$. The multigrid under s7 is two red-black smoothing pairs a level in V-cycles with
10 coarsest sweeps (`mg` (2, V, 10), §3.1.3; the W-cycle is refused at the key level). On E4's first 0.2 s the Poisson iterations a
Robin solve fell from 23.19 to 6.00. Two Robin solves of the same inputs in one step no longer give the same bits under s7 (S7 §7.3 (i)).

```text
COUPLED_STEP(x^n, v^n, u^n, q_c^n, contact state C^n; h):
  1  walls at x^n: W, S, (t_f, b_f, tau_f), beta_f (§8); I; pockets by flood fill        (§3)
  2  u* <- ADVECT(u^n) with the walls as side-aware barriers                      (DS §3.7)
  3  J^0 <- tau A (q_c^n jump) on W                                                 (§5.6)
  4  freeze the shell's friction snapshot, mu, d_hat and stall state at x^n          (§6.3)
  5  v^0 <- SHELL(impulse N^T J^0, no wall terms)                                    (§5.1)
  6  sigma <- N v^0 - J^0/beta;  (q^1, nu^1) <- ROBIN(sigma);  J^1 <- C^T q^1        (§7.1)
  7  for k = 1 .. K_max:
  7.1   nu_hat <- nu^k + J^k/beta
  7.2   v^k <- SHELL(wall terms (beta, nu_hat); contact state warm from sweep k-1)   (§6)
  7.3   sigma <- N v^k - J^k/beta;  (q^{k+1}, nu^{k+1}) <- ROBIN(sigma);  J^{k+1} <- C^T q^{k+1}
  7.4   r_p, r_d, Delta v as §5.2;  if both residuals pass: break
  8  if max_i |x^k_i - x^n_i|_inf > Delta x:  DISCARD both;  h <- h/2;  goto 2   (≤ N_redo)   (§9.2)
  9  commit shell: x^{n+1} = x^k, v^{n+1}, C^{n+1}                                     (§5.4)
 10  w^c <- tau N v^{n+1};  solve G c = Q, correct w^c;  q_c <- NEUMANN(w^c);  u^{n+1};  J_c   (§5.5)
 11  ledger                                                                            (§10)
```

| Symbol | Meaning | Default (to be measured in S3) |
| --- | --- | --- |
| $\beta_f$ | wall penalty | $m_f = \sigma_s A_f|\tau_f|$ (§8.1) |
| $\epsilon_r$ | relative tolerance on both residuals | $10^{-2}$ |
| $\epsilon_a$ | absolute floor, m/s | $10^{-6}$ |
| $K_{\max}$ | cap on regular sweeps | 8 |
| $N_{\rm redo}$ | redo cap per step | 3 |
| $c_s$ | a-priori step safety factor (§9.1) | 2 |
| shell inner tolerance | MS §7 `newton.increment_velocity_tol`, m/s | $\le \epsilon_a + \epsilon_r\Delta v$ at the step's scale; set per scene |
| shell $K_{\min}$ | MS §15.3, shells | 6 |
| PCG tolerance (air) | relative residual of the Robin and commit solves | $10^{-6}$ (Cirrus's); under s7 unchanged for the Robin solves (measured, not adopted: S7 R11, the amendment at the head of this section) and the commit |

---

## 6. The shell subproblem

### 6.1 The wall term

**Amendment (2026-10-28, S7 rulings R10 and R5).** Under the s7 profile the shell's PCG (the block-Jacobi preconditioner named in the
paragraph on assembling the term below, and in the table of §6.2) is preconditioned by the sparse Cholesky factor of S7 §7.2 —
`acceleration.shell_preconditioner` "auto", which S7 phase 2's gate resolved to the factor path with the supernodal triangular solve
(b2): $R$ = 0.341 against the gate's 0.67 on E4's first 0.2 s, the shell 95.0 → 27.0 ms a step
([`aero-s7-measurements.md`](aero-s7-measurements.md) §3.1.4, §3.2); the first variant (b1, cuSPARSE `SpSV`) missed the gate at $R$ = 3.82.
The factor is built on a worker thread and swapped in at a fixed lag of 3 steps, so it is stale by up to that lag; **the stop criterion
stays in the block-Jacobi norm whatever the preconditioner** (a stale factor costs iterations, never accuracy), and the wall term's
block-Jacobi diagonal is still assembled with the term (the legacy profile and the option "block_jacobi"). After a landing the factor
path's iterations rise (about 41 a Newton step against 2.7 in flight, §3.5, §3.6): a finding for S7's phase 3a.

In the solver's units ($E$, kg·m²), with $d_i = \hat x_i - x^n_i$ the displacement of the current
iterate, the term of §5.1 step 1 is

$$
W(\hat x) = \sum_{f\in\mathcal W}\tfrac12\,\beta_f\Big(\sum_{i\in t_f} b_{f,i}\,n_f^\top d_i \;-\; h\,\hat\nu_f\Big)^2 .
$$

Group by triangle. For $t$ with vertices $(i_1,i_2,i_3)$, normal $n_t$ and walls $\mathcal W(t)$, let
$s_t = (n_t^\top d_{i_1}, n_t^\top d_{i_2}, n_t^\top d_{i_3}) \in \mathbb R^3$ be the normal
displacements. Then

$$
W_t = \tfrac12\, s_t^\top\mathcal K_t\, s_t - h\,\mathcal g_t^\top s_t + \text{const},
\qquad
\mathcal K_t = \sum_{f\in\mathcal W(t)}\beta_f\, b_f b_f^\top\ (3\times3,\ \text{PSD}),
\qquad
\mathcal g_t = \sum_{f\in\mathcal W(t)}\beta_f\,\hat\nu_f\, b_f .
$$

- **Gradient** on vertex $i_j$: $\big(\mathcal K_t s_t - h\,\mathcal g_t\big)_j\, n_t$.
- **Hessian** block $(j,l)$: $(\mathcal K_t)_{jl}\; n_t n_t^\top$ (the $9\times9$ block is
  $\mathcal K_t \otimes n_t n_t^\top$, PSD, rank $\le 3$; no projection needed).
- **Energy** for the line search: $W_t$ (the constant may be dropped).

$\mathcal K_t$ is built once per step (walls and normals are frozen), $\mathcal g_t$ once per sweep.
The term is assembled like a membrane element: per triangle into the gradient, the block-Jacobi
preconditioner and the matrix-free Hessian product. Vertices in $\mathcal H \cup \mathcal P_{\rm sh}$
contribute their known $d_i$ to $s_t$ and receive no gradient. Sweep 0 has no wall term.

### 6.2 Where the term enters, and where it does not

| Use of mass or inertia in MS | Decision |
| --- | --- |
| Inertia gradient and Hessian, $\tilde x$ (`k_predict`, `k_inertia_*`, `stepper.cu:32-63`) | Unchanged. The sweep-0 impulse enters $\tilde x$ through a new per-vertex impulse array, $\tilde x_i \mathrel{+}= h\,m_i^{-1}(N^\top J^0)_i$, the $f_{\rm ext}$ path of MS §2 |
| Line-search energy (MS §5.5) | $+\,W$ |
| Gradient, Hessian product, block-Jacobi diagonal (MS §7) | $+\,\nabla W$, $+\,\nabla^2 W$ |
| Penalty estimate $\mu$ (MS §11.1) | **Excluded.** $\mu$ stays the uncoupled solver's; the wall term is a coupling device, not material stiffness. Its diagonal is at most $\beta_f b_{f,i}^2 \le m_f$, of the order of $M$, so including it would not change $\mu$ materially either |
| Friction snapshot (MS §13) | Unchanged; uses the contact multipliers only, frozen per step (§6.3) |
| CCD, step bound, active set (MS §9–§10) | Unchanged (geometry only) |
| Termination weights $\beta$ of MS §15 | Unchanged |
| Prescribed vertices (MS §12) and held vertices (implementation spec IS §5.x) | Unchanged; §3.5 |

DS P5 proposed a per-vertex mass and target override instead. It is not used (§12): the per-vertex
form penalizes all three components of the vertex velocity, while the air resists only normal
motion, so it damps the sheet's in-plane motion at the rate $\beta/(m+\beta)$ per sweep with nothing
to converge to (Appendix B.5). The wall term acts on normal displacements only.

### 6.3 One shell problem per step

**Amendment (2026-10-26, S7 ruling R13).** Under the s7 profile (`acceleration.sweep_start` "iterate", S7 §7.1; "cold" is the legacy
profile's) every later solve of an open step starts $\hat x$ at the previous solve's anchor rather than at $x^n$, and the anchor restarts
at $x^n$ at the start of each step: the warm solves take about 3.0 Newton steps (E4's first 0.2 s: 3.36 a shell solve against the cold
5.0 of phase 1), sweep 0's solve stays cold. The problem solved is the same up to the solver's tolerance
([`aero-s7-measurements.md`](aero-s7-measurements.md) §3.2, §3.3: the state within max($4h\cdot$`increment_velocity_tol`, $3\delta_{\rm
cold}$) of the cold solve's).

Every shell solve of a step, sweep 0 included, solves the **same** problem up to the wall targets
$\hat\nu$ and the impulse. For that:

- the friction snapshot $\hat F_i$, the tangent bases, $\mu$, $\hat d$ and the stall state are
  computed at $x^n$ before sweep 0 and **frozen** for the step (duo's warm re-solve rebuilds the
  friction snapshot at every solve from the current multipliers, duo `stepper.cu:934-938` →
  `contact_system.cu:1673-1675`; that makes each sweep a different problem and must not be ported
  as is);
- every solve restarts its anchor at $x^n$ (the CCD-certified path begins at the committed state);
- the contact set, its multipliers and inactivity counters are carried from sweep to sweep as the
  inner solver's warm start (duo's `set_resolve_warm(true)`), and the final sweep's state is what
  MS §14 commits;
- starting the iterate $\hat x$ at the previous sweep's solution instead of $x^n$ (MS §6 line 2) is
  an acceleration to be measured in S3, off by default; with it the anchor still restarts at $x^n$;
- the stall adaptation's $\hat d$ and adaptation count are restored at discard (today they persist
  for the run, `stepper.cu:169-177, 573-584`; only the per-iteration stall counter resets each
  step, `stepper.cu:508`).

Each sweep is therefore a full MS §6 step of at least $K_{\min}$ outer iterations; the cost model
counts sweeps × shell steps.

---

## 7. The air subproblem

### 7.1 The Robin problem as face coefficients

Step 2 of §5.1 is (Appendix A.2)

$$
\min_{u_{\mathcal O},\,\nu}\ \tfrac12\sum_{f\in\mathcal O}\rho V_f(u_f-u^*_f)^2 + \sum_{f\in\mathcal W}\tfrac12\beta_f(\nu_f - \tilde\sigma_f)^2
\quad\text{s.t.}\quad D_{\mathcal O}u_{\mathcal O} + C\nu + D_{\mathcal S}u_{\mathcal S} = 0 ,
$$

with the solution $u_{\mathcal O} = u^*_{\mathcal O} + (\rho V)^{-1}D_{\mathcal O}^\top q$,
$\nu = \tilde\sigma + \beta^{-1}C^\top q$, and the SPD system

$$
\big(L + C\beta^{-1}C^\top\big)\,q = -\big(D_{\mathcal O}u^* + C\tilde\sigma + D_{\mathcal S}u_{\mathcal S}\big).
$$

The Robin operator is a face-coefficient Laplacian on the walls:

$$
(C\beta^{-1}C^\top q)_c = \sum_{f\in\mathcal W\cap\partial c}\kappa_f\,(q_c - q_{{\rm nbr}(c,f)}),
\qquad \kappa_f = \frac{A_f^2\tau_f^2}{\beta_f},
$$

against an open face's $A_f^2/(\rho V_f) = A_f/(\rho\,\delta_f)$. **A wall is an open face whose fluid
column has mass $\beta_f/\tau_f^2$ instead of $\rho V_f$;** with the default $\beta_f = m_f$,
$\kappa_f = A_f|\tau_f|/\sigma_s$: a column of areal mass $\sigma_s/|\tau_f|$ in place of $\rho\,\delta_f$.
At the teaser's values ($\rho\,\Delta x = 0.0023$ kg/m² against $\sigma_s = 0.08$) a wall is a 97 %
closed face. The commit (§5.5) is $\kappa_f = 0$. The right-hand side's wall part is
$-s_{c,f}\,\tau_f A_f\tilde\sigma_f$ in each adjacent cell $c$: a sink of that size on the lower side and
a source on the upper, the same kernel as a prescribed solid face with velocity $w = \tau\tilde\sigma$.

Consequences for the solver: the operator is Cirrus's with one more face type and coefficient; no
gather or scatter through vertices is needed (DS §3.4 is superseded, §12); any coarsening that
coarsens face coefficients (Galerkin, DS §3.3) carries the walls' coefficient to the coarse levels,
so the preconditioner is nonsingular on pockets without special treatment (§7.3).

### 7.2 Readout

Per wall: $J_f = \tau_f A_f (q_{c^-_f} - q_{c^+_f})$ and $\nu_f = \tilde\sigma_f + J_f/\beta_f$. Per
pocket: $Q_{\mathcal P}$. Per solve: iterations, final relative residual. The pressure
$p = q/h$ for rendering and the force readout of DS §3.8. All of it is read inside the solve
call: Cirrus reuses the solution channel soon after `project()`.

### 7.3 Pockets in the Robin solve

On a pocket, $L$'s constant mode is regularized only by the Robin term: the Rayleigh quotient of
$\mathbf 1_{\mathcal P}$ is $\sum_{f} \kappa_f/|\mathcal P|$ with the sum over the pocket's walls
with $s_{\mathcal P,f}\ne0$, small but positive as long as the pocket has a wall. The system is then
nonsingular; its conditioning is poor, and the preconditioner must not be singular on that mode:
either the coarse operators carry $\kappa$ (Galerkin), or the mode is deflated per component. The
exception is a domain with **no** Dirichlet cell at all (a closed box, DS V2/V3 set-ups, §14.4):
there $C^\top\mathbf 1 = 0$ and the global constant stays a null vector of the Robin operator too;
the solve needs the mean removed (Cirrus's pure-Neumann mode, §3.6) and the right-hand side must be
compatible. The Robin solution's $\nu$ always satisfies $Q_{\mathcal P}(\tau\nu) = 0$, which is why
the pocket's balance converges with the sweeps (§5.5).

**Amendment (2026-10-05, S2 Task 7).** κ regularizes a pocket only when the chain of Robin walls starting from it
reaches an open component: a *group* of components connected through Robin walls (κ_f > 0, the two sides of f in
different components) with no Dirichlet cell in any of them keeps one shared constant in the operator's null space
(adding the same constant to every component of the group leaves every x⁺ − x⁻ across its walls unchanged). The
recentring therefore acts on groups: the components are joined by union-find over the Robin walls, and a group
without an open component is recentred as one unit, with the mean taken over the union of its cells; a group with
an open component is not recentred. A single component with no Robin wall is a group of one, which is the rule
above. At the commit (κ = 0 everywhere) every pocket is its own group.

### 7.4 Cirrus's variable and precision

In Cirrus's unknown $x = -q/\rho$ and operator $\mathsf A = \rho L$ (face coefficient $A_f/\delta_f$):

$$
\big(\mathsf A + \rho\,C\beta^{-1}C^\top\big)\,x = D_{\mathcal O}u^* + C\tilde\sigma + D_{\mathcal S}u_{\mathcal S},
\qquad J = -\rho\,C^\top x,\qquad u_f \mathrel{+}= (x_{c^+} - x_{c^-})/\delta_f .
$$

The wall's coefficient in Cirrus's units is $\rho\kappa_f = \rho A_f|\tau_f|/\sigma_s$ (default $\beta$),
i.e. $\rho\,\delta_f|\tau_f|/\sigma_s \approx 0.03$ of an open face's. Cirrus stores $x$ and $u$ in
float32 with double reductions (DS §7). $J$ is a difference of two float32 values times an area:
$\epsilon_a$ of §5.2 and the attainable $r_p$ are set by that floor, to be measured in S2 (DS R7).
$\nu$, $\tilde\sigma$, $J$ and the shell's vectors are double.

### 7.5 Repeatability

Each sweep solves the Robin problem from the **same** $u^*$, and the commit solves once more.
Cirrus's `project()` computes the divergence into `b_channel`, solves, and adds the gradient into the
velocity channel in place (`FluidEuler.h:581-612`, `PoissonSolver.cu:184-196`). The step needs
$u^*$ kept in its own channel, a solve without side effects on it, a commit that writes $u^{n+1}$
once, and a discard (§13.2); duo gave its filler exactly this split (`liteSolve / liteCommit /
liteDiscard`).

### 7.6 The added-mass probe

For the $\beta$ rules of §8.3 the per-wall added mass is estimated from three Poisson solves per
grid adaptation, one per rigid translation $d \in \{e_x, e_y, e_z\}$ of the whole interface,
$\nu^{(d)}_f = n_f\cdot d$:

$$
L\,q^{(d)} = -C\nu^{(d)},\qquad
m_{a,f} = \max\Big(0,\ -\sum_{d}\nu^{(d)}_f\,\big(C^\top q^{(d)}\big)_f\Big),
\qquad\sum_f \Big(-\sum_d\nu^{(d)}_f\big(C^\top q^{(d)}\big)_f\Big) = \sum_d \nu^{(d)\top}\mathbb A\,\nu^{(d)} = \operatorname{tr}\mathbb M_a ,
$$

the trace of the $3\times3$ rigid-translation added-mass tensor $(\mathbb M_a)_{dd'} = \nu^{(d)\top}\mathbb A\,\nu^{(d')}$
(the sign: $C^\top q^{(d)} = -\mathbb A\nu^{(d)}$, so the unclamped sum is non-negative overall though
not face by face). For a
flat plate this is the row sum $(\mathbb A\mathbf 1)_f$, the heave mode's added mass distributed over
the walls, **not** the diagonal $\mathbb A_{ff}$ (DS §5.4 names the diagonal and estimates the row sum
with one probe; they differ by an order of magnitude and grow apart with resolution; the row sum is
the one the contraction factor of §5.3 needs, since the slow mode is the long one). The probe is
well defined on the folded keel because it uses triangle normals only. Pockets: solve on open
components only; on pockets set $m_{a,f}$ from the previous adaptation.

---

### 7.7 The flow-map gauge: from Cirrus's potential to the step's pressure impulse (amendment, 2026-10-05, S2 Task 13; the kinetic term's sign corrected the same day)

Cirrus transports the velocity as a **covector** along its flow map: the pre-projection field of every step
is $u^* = T^\top m(\psi)$, where $m$ is the impulse the particles carry since the cycle's reinitialization
($m = u$ at flow-map phase 0, every `flowmap_stride` steps) and $T$ the flow-map Jacobian. Since
$(\nabla u)^\top u = \nabla(|u|^2/2)$, one step gives $u^* = u(\psi) - h\nabla(|u|^2/2) + O(h^2)$, so the
scalar the projection removes is not the pressure impulse: $x = -q_x/\rho$ with
$q_x = h\,(p - \rho|u|^2/2)$, the gauge potential $\varphi$ with $D\varphi/Dt = p/\rho - |u|^2/2$ accumulated
along fluid paths since the reinitialization. Three consequences for everything in §5–§7 that reads $q$:

1. **Within a cycle $x$ is cumulative.** The solve at phase $k \ge 1$ re-does the whole cycle's correction,
   so $J_x = C^\top q_x$ repeats the cycle's total instead of giving the step's impulse (measured in S2's V2:
   steps 1–4 of a 5-step cycle commit the same $J$). The step's gauge increment is the **material**
   difference $\Delta_{\rm mat} x = x_n - x_{n-1}(\psi_{n-1\leftarrow n})$, with $x_{n-1}$ sampled at the one-step
   back-traced position (a semi-Lagrangian trace with $u^n$); at phase 0 the cycle restarts and
   $\Delta_{\rm mat} x = x_n$.
2. **The step's pressure impulse per wall** is
   $$J_f = \rho\,\tau_f A_f\big([\Delta_{\rm mat} x]_f - h\,[|u|^2/2]_f\big),$$
   the jumps taken $c^+ - c^-$ as in §7.4 (check: $x = -h(p/\rho - |u|^2/2)$, so $[x] = -h[p]/\rho + h[|u|^2/2]$ and $J = \tau A h(p^- - p^+) = \rho\tau A([x] - h[|u|^2/2])$). The kinetic term vanishes for a symmetric heave and for a start
   from rest (S2's V2 is unaffected) and equals the pressure jump itself in steady irrotational flow
   (Bernoulli, $[p] = -\rho[|u|^2/2]$, so $[x] = 2h[|u|^2/2]$): read from $J_x$ alone, a lifting sheet would feel about twice the
   pressure force. The term uses $|u^*|^2/2$ at the cells $c^\pm$ (an $O(h)$ approximation of the step's
   mean).
3. **The Robin condition pairs the sheet's normal speed with the step's impulse,** $\nu = \tilde\sigma + J/\beta$.
   The air's solve relates $\nu$ to its cumulative $J_x$ by $\nu = \tilde\sigma_{\rm air} + J_x/\beta$, so the
   air receives $\tilde\sigma_{\rm air} = \tilde\sigma - (J_{\rm prev,mat} + K)/\beta$ with
   $J_{{\rm prev,mat},f} = \rho\tau_f A_f [x_{n-1}(\psi)]_f$ and $K_f = h\rho\tau_f A_f[|u|^2/2]_f$, and returns
   $J = J_x - J_{\rm prev,mat} - K$ and the same $\nu$. The air facade does this conversion (S2 §4.3 v0.4), so
   the driver of §5 and §13.3 sees the step's $J$ throughout; the commit's $J_c$ and the ledger's `J_norm`,
   `mom_tan` are the step's. The warm start of §5.6 is the previous step's pressure impulse on the current
   walls, sampled from a per-cell field $P_{n-1} = \Delta_{\rm mat} x_{n-1} - h|u_{n-1}|^2/2$ stored at the
   commit (and rescaled by $h/h_{\rm prev}$ as S3 §4.2 says).

Accepted approximations: the material trace is one semi-Lagrangian step; the kinetic term uses $u^*$;
faces whose NFM back-march crosses a wall take a semi-Lagrangian value without the gauge (S2 §4.7(b)), so
they sit in a different gauge from their neighbours — measured, not corrected, in S2. The added-mass probe
(§7.6) is unaffected: its right-hand side is built from the walls alone.

## 8. The penalty $\beta$

### 8.1 Default: the wall's sheet mass

$$
\beta_f = m_f = \sigma_s\,A_f\,|\tau_f| ,
\qquad
\sum_{f\in\mathcal W(t)} m_f = \sigma_s A_t\ \ (\S3.3).
$$

So the wall term of §6.1 gives the sheet exactly its own mass as inertia toward the air's wall speed,
at every orientation: $\sum_f \beta_f((Nv)_f - \hat\nu_f)^2 = \sigma_s A_t(\nu - \hat\nu)^2$ for a rigidly
moving patch. This is the per-wall counterpart of DS P3 ($\beta_i = m_i$). For a rigid mode,
$a = m$, it makes the contraction factor exactly $\tfrac12$ (§5.3) and the first regular sweep
exact in the scalar model (§5.1). For grazing walls $\tau_f \to 0$: $\kappa_f \to 0$ (the face closes),
$m_f \to 0$ (it carries no inertia), and $J_f/\beta_f = A_f\Delta q\,\tau_f/m_f = \Delta q\,\mathrm{sgn}(\tau_f)/\sigma_s$
stays bounded; nothing is singular, but $|\tau_f|$ is clamped below at $\tau_{\min} = 10^{-3}$ for
the divisions.

### 8.2 Effective masses

The two sides see different effective masses for the normal motion at a wall:

- **shell:** $a_f = m_f$ for a rigid motion; $m_f + h^2 k_f$ for an elastic mode, with $k_f$ the
  mode's stiffness per wall. For the shortest mesh modes $h^2k/m$ is large: the continuum estimate
  $D(\pi/l)^4 h^2/\sigma_s$ with $D = Et^3/12(1-\nu^2)$ gives 40–300 at $h = 0.25$ ms for edges
  $l = 3$–5 mm and 3–25 at 70 µs (DS §5.4's "about 16" is $D/l^4$ at the 2 mm air cell, M§2; a
  per-vertex count of the hinge Hessian's diagonal gives order 1). The number does not matter for
  the scheme: those modes carry almost no added mass (below). $a_f \to \infty$ for a normal motion
  blocked by contact or the gripper;
- **air:** $b_f = m_{a,f}$ of §7.6, the heave added mass of the sheet's long modes; for short
  modes $b$ is tiny ($\rho\,\ell/2\pi$ per area for wavelength $\ell$).

By §5.3, $\beta = a$ is optimal for the slow rigid modes, and stiff modes with small $b$ converge
fast at any $\beta$ of order $m$. The one bad case is $a \to \infty$ with large $b$ (§5.3), where
$\varrho \to b/(b+\beta)$ and $\beta$ should be of order $b$.

### 8.3 Rules to measure (S3, DS V4 and V6)

| Rule | $\beta_f$ | Expectation |
| --- | --- | --- |
| R0 | $m_f$ | default; $\varrho = \tfrac12$ on rigid modes; slow under contact |
| R1 | $\alpha\,m_f$ | the sensitivity sweep |
| R2 | $m_f + m_{a,f}$ | on rigid modes $\varrho = (mb + (m+b)^2)/((2m+b)(m+2b))$, between $\tfrac12$ and $\tfrac59$; under contact ($a\to\infty$) $\varrho = b/(m+2b) < \tfrac12$ |
| R3 | $\sqrt{m_f\,m_{a,f}}$ | the classical optimum $2\sqrt{ab}/(\sqrt a+\sqrt b)^2$ when $a = m$ |
| R4 | $m_f$ on free walls, $m_f + m_{a,f}$ on walls of triangles with an active contact pair or a held vertex | contact-aware; the candidate for the paper |

Residual balancing (changing $\beta$ between sweeps) diverged in duo's impact frames (duo plan
§10.2; DS §5.4) and stays off. $\beta$ is fixed within a step; a change between steps is allowed,
since $J$ is carried, not $\beta$.

### 8.4 Standing

These coefficients are the classical Robin-parameter heuristics of partitioned FSI: the structure's
mass per area over $\Delta t$ plus a stiffness term on one side [BNV08, Nobile–Vergara 2008], the
added-mass operator's largest eigenvalue on the other [GGNV10], and the geometric mean as ADMM's
optimum for quadratics. §5.1 is a Robin–Robin iteration with one coefficient on both sides. The
rule itself is therefore **not** a contribution (DS R8 is corrected in §12); a contact-aware rule
(R4) measured against those baselines may be.

---

## 9. Step size and geometric validity

### 9.1 A priori

**Amendment (2026-10-26, S7 ruling R1).** Under the s7 profile the coupled runner's step is the fixed CFL step of S7 §5
([`aero-s7-performance-spec.md`](aero-s7-performance-spec.md)), $h = \Delta t / \lceil \Delta t / h_{\rm raw} \rceil$ with
$h_{\rm raw} = \min\big(C\,\Delta x_b / u_{\rm ref},\ \Delta x_b / (c_s U_s)\big)$, computed once a run; this section's rule is the
legacy profile's.

$$
h \le \min\Big(\frac{C_{\rm cfl}\,\Delta x}{\max_f |u^*_f|},\ \ \frac{\Delta x}{c_s\,\max_{i\in\mathcal I}|v^n_i|}\Big),
$$

the air's CFL (Cirrus's own, DS §5.5) and the sheet's: it must move less than one cell in the step
so that the frozen walls stay valid, with the safety factor $c_s$ for the acceleration within the
step. Cells the sheet sweeps change sides and take their velocity from the new side (DS §3.7).

### 9.2 A posteriori

After the last sweep, $\max_{i\in\mathcal I}\|x^K_i - x^n_i\|_\infty \le \Delta x$. A vertex that moved
further leaves cells two layers from the old walls on the wrong side with no wall between them, and
the commit cannot stop flux through the sheet there. Failure → §5.7. The check is cheap; its count
and the largest ratio are in the ledger.

---

## 10. Ledger

Per step, in addition to Cirrus's and MS's own statistics:

| Entry | Definition |
| --- | --- |
| `sweeps` | regular sweeps run; `capped` if $K_{\max}$ was reached |
| `r_p`, `r_d`, `dv` | the residuals and scale of §5.2 at exit |
| `J_norm` | $\sum_f |J_{c,f}|$, the impulse exchanged, kg·m/s |
| `mom_err` | $\big\|N^\top(J_{\rm felt} - J_c)\big\|$ with $J_{\rm felt} = J^{K} - \beta\,(Nv^K - \nu^{K})$, the impulse the shell's last solve actually felt (its stationarity, §5.1 step 1), against $J_c = C^\top q_c$; reported absolute and relative to $\|N^\top J_c\|$. Zero at convergence; the coupling error of a capped step. Must be reported separately for converged and capped steps; "momentum closed to solver tolerance" (DS S3) holds for the former only |
| `mom_tan` | the tangential staircase mismatch of §3.3: the sheet's impulse minus what the air lost, $\big|\sum_{f\in\mathcal W} J_{c,f}\,n_f - \sum_{f\in\mathcal W} A_f(q_{c,c^-}-q_{c,c^+})\,e_f\big|$ (the air's momentum change is $-\sum_{\mathcal W}A_f\Delta q_f e_f$, Appendix C), expected $O(\Delta x/c)$ relative |
| `leak` | $\sum_{\mathcal P} h\,|Q_{\mathcal P}|$, m³, and the number of pockets |
| `wall_move` | $\max_i\|x^{n+1}_i - x^n_i\|_\infty/\Delta x$; `redo` count; `flagged` |
| `poisson_iters` | per Robin solve and for the commit |
| `shell_iters` | outer iterations per sweep (MS §6) |
| `beta_rule`, `m_a` | the rule in force and the probe's $\operatorname{tr}\mathbb M_a$ |

The shell's own inexactness (PCG tolerance, $K_{\min}$) is a second source of `mom_err` (duo plan
§10.8: the momentum its interface created was 129–188 % of the cloth's share at $K_{\min} = 1$ and
PCG $10^{-4}$, 2 % at $10^{-6}$); the inner tolerance of §5.8 is part of the ledger's header.

---

## 11. Relation to [G05] and to partitioned Robin schemes

**[G05]** (Guendelman et al. 2005, §5.1, §6) gives each cut face the solid's mass per face,
$\sigma_s A_f$, and solves a variable-density Poisson equation to obtain pressure forces; it applies
those forces to the solid in its **next** step (from $n{+}1$ to $n{+}2$), and projects the fluid
separately with Neumann conditions at the solid's velocity. Against §5:

- its face mass gives the sheet the normal inertia $\sigma_s A_t\sum_a|n_a|^3$ (§3.3), orientation
  dependent, $0.58\,\sigma_s A_t$ on the diagonal; $m_f$ gives $\sigma_s A_t$ exactly;
- its force is lagged by a step and never iterated; here $J^1 = C^\top q^1$ acts on the shell in the
  same step (sweep 1) and the sweeps converge to §4;
- its Neumann projection is this step's commit (§5.5), including its pocket rule;
- its forces come from face pressure differences averaged to nodes and interpolated; here $N^\top C^\top q$
  is the transpose of the flux operator, so the exchange is energy-consistent.

DS §5.3's "with $\beta = m$ and $\lambda = 0$ this is exactly [G05]" does not hold for either variant
and is withdrawn (§12). The honest ablation ladder for DS V4 is the sweep count of §5.1: $K = 0$
regular sweeps (the shell commits $v^0$: lagged force, explicitly staggered, the scheme [CGN05]
shows to diverge at added-mass ratios of order 1), $K = 1$ (one Robin–Neumann pass: stable at any
ratio, splitting error $O(h)$), $K \to$ converged (§4). A faithful [G05] baseline is its own
implementation (face masses, lagged force, Neumann projection) if the paper compares with it.

**Robin schemes.** Sweep 0 plus one regular sweep is a one-pass partitioned scheme with Robin
transmission at the walls, a member of the family [BNV08, BHS14, Fernández–Mullaert–Vidrascu 2013]
that is stable against added mass without sub-iterations. The reason to iterate is therefore not
stability but accuracy — the one-pass inertia error (Appendix B.4) — and consistency of contact and
friction with the air within the step. What is specific here is the pairing with an AL contact
solver kept intact (§6.2), the walls as face coefficients on an adaptive GPU grid (§7.1), the
closed-wall commit with the pocket rule (§5.5), and the first-iterate rule (§5.1).

---

## 12. Decisions and deviations from DS

| DS item | This spec | Why |
| --- | --- | --- |
| D6, P1: shared variable per **vertex**, $z_i \in \mathbb R^3$ | per **wall**, the normal speed $\nu_f$ (§1.2, §4) | the isotropic per-vertex penalty damps in-plane motion the air never resists, at $\beta/(m+\beta)$ per sweep; with the DS stopping rule a gliding sheet lost half its in-plane acceleration (Appendix B.5). Per wall, the penalty acts on what the air sees, the Robin term becomes a face coefficient, and the dual needs no re-initialization at release |
| P3: $\beta_i = m_i$ | $\beta_f = \sigma_s A_f|\tau_f|$ (§8.1) | sums to the sheet's mass at every orientation; makes $\varrho = \tfrac12$ on rigid modes |
| P5: per-vertex mass and target override | rank-3 wall term per triangle (§6.1); the override path survives only as the sweep-0 impulse | the override is the isotropic penalty of P1 |
| §3.4: matrix-free Robin operator by gather/scatter; its diagonal in the smoother | a face coefficient $\kappa_f$ (§7.1); coarsening carries it | no vertex traffic in the air; the coarse levels see the walls' inertia |
| §5.2: warm start $z^0 = v^n$, penalty on in the first solve | sweep 0 without the wall term, under the carried impulse (§5.1) | the first iterate is otherwise biased toward $v^n$; duo v0.2 made the same correction; exact at $\beta = a$ in the scalar model |
| §5.2: stop at $\epsilon\,U_{\rm ref}$ | relative to the step's velocity change plus a float floor (§5.2) | an absolute tolerance accepts one sweep with an inertia error of order $\beta$ at every $h$; undefined without a jet |
| §5.2: dual update $\lambda \leftarrow \lambda + \beta(v - z)$ | $J^{k+1} = C^\top q^{k+1}$ (§5.1) | identical by Appendix A.3; cheaper and exact |
| §5.2 commit: the flux through every wall equals the sheet's motion and the air never leaks, whatever the sweep count | true in open components; pockets get the compatibility correction and a logged leak (§5.5) | the closed-wall solve is unsolvable on a pocket before convergence |
| §5.2: momentum error as the difference between $C^\top q$ of the final solve and the $\lambda$ the shell felt | `mom_err` of §10 | with DS's dual update $\lambda = -C^\top q$ at convergence, so that difference is $2C^\top q$ there; sign and formula corrected |
| §5.3: "exactly [G05]"; V4 "[G05] is our first sweep" | withdrawn; §11 | G05 uses face masses, a lagged force and a separate projection |
| §5.4: added mass $(C^\top L^{-1}C)_{ii}$ from one probe $Lq = C\mathbf 1_n$ | the heave row sum from three rigid-translation probes, on triangle normals (§7.6) | the diagonal and the row sum differ by an order of magnitude; vertex normals vanish on the keel |
| §5.1: "prescribed vertices, such as those under the gripper" | held free vertices, treated as prescribed in the coupling until release (§3.5) | `release_frame` regions stay free in contact_solver |
| §5.2, §6.2, P7: each sweep "re-solves from the previous sweep's iterate" (§5.2) / "from the frame start, with the previous sweep's multipliers and iterate" (§6.2) | anchor restarts at $x^n$; contact state warm; friction snapshot, $\mu$, $\hat d$ frozen per step; iterate warm start optional (§6.3) | duo's warm re-solve carries only the contact state and rebuilds friction each solve, which changes the problem between sweeps |
| §5.5: step from predicted speeds only | a-posteriori wall check and redo at $h/2$ (§9.2, §5.7) | release snaps and impacts are known only after the solve; duo needed the same for its frozen interface |
| §8 S3: "momentum balance closed to the solver tolerances" | for converged steps; capped steps report `mom_err` (§10) | the commit keeps no-leak, not momentum, at the cap |
| M§4 (novelty in "the choice of the penalty"), DS §5.4 ("the open research item"), R8 (sharpen the claim around the β rule) | the rule is classical (§8.4); a contact-aware rule may be measured against it | [BNV08], [GGNV10] |
| §5.4: bending "about 16 times the inertia at $h = 0.25$ ms" | mode-dependent; 40–300 for the shortest mesh modes at 3–5 mm edges, order 1 per hinge (§8.2) | the 16 is $D/l^4$ at the 2 mm air cell, not at the mesh edge; it does not enter the scheme |

Not changed: the wall rule (P2), the nearest-crossing rule (R4), the commit as a closed-wall
projection (D6), residual balancing off (§5.4), the shell solver as a black box apart from §6 (D5).

---

## 13. What each solver must provide

### 13.1 Shell (contact_solver, S3)

1. A per-vertex impulse array $I_i$ added in `k_predict`: $\tilde x_i \mathrel{+}= h\,m_i^{-1}I_i$ for
   $i \in \mathcal F\setminus\mathcal H$ (today only gravity enters, `stepper.cu:32-48`).
2. The wall terms: a list of triangles with $(\mathcal K_t, \mathcal g_t, n_t)$ entering energy,
   gradient, Hessian product and block-Jacobi diagonal (§6.1); $\mathcal g_t$ updatable per sweep.
3. `solve / commit / discard` with the semantics of §6.3: the friction snapshot, $\mu$, $\hat d$ and
   the stall state frozen at the first solve of the step; the anchor restarted at $x^n$ each solve;
   the contact state carried between solves and restored at discard.
4. Read-back of $v$ (equivalently $x$) on $\mathcal I$ after each solve; the held mask; $m_i$.
5. The velocity-level inner tolerance (MS §7 `newton.increment_velocity_tol`) and $K_{\min}$ settable
   per scene.

### 13.2 Air (Cirrus → `src/air`, S2)

1. Face types $\mathcal O / \mathcal W / \mathcal S$ and Dirichlet cells; per wall $(t_f, b_f, \tau_f, \kappa_f)$
   and a source $\tau_f\tilde\sigma_f$; per solid face $u_{\mathcal S,f}$.
2. A Poisson solve with the face coefficients $\kappa$ added to $\mathsf A$ (§7.4), repeatable from a
   stored $u^*$ without side effects; returns $q$ (or $x$), iterations and the residual.
3. Readout: $J = C^\top q$ per wall; $Q_{\mathcal P}$ per pocket; component labels (flood fill through
   open faces, every step, within the band).
4. `commit` (apply $(\rho V)^{-1}D_{\mathcal O}^\top q_c$ to $u^*$, set the walls' $w^c$, boundary
   conditions, write $u^{n+1}$) and `discard` (restore $u^n$, the flow-map particles and the grid
   state from before advection).
5. The probe solves of §7.6 per adaptation; $q_c$ carried across adaptation for §5.6.
6. A preconditioner nonsingular on pockets (§7.3).

### 13.3 Driver (`src/couple`, S3)

The wall build (§3.1) with robust predicates; $N$, $C$ and $\beta$; the sweep loop of §5.8; the
ledger (§10). It holds $\nu, J, \tilde\sigma$ in double and talks to both solvers through raw device
pointers (DS §7).

---

## 14. Validation oracles

1. **Scalar model (host test).** One wall, shell mass $a$, air mass $b$, any $J^0$: sweep 0 then one
   regular sweep at $\beta = a$ returns $v^\star$ and $J^\star$ to round-off; the measured contraction
   at other $\beta$ matches $\varrho(\beta)$ of §5.3 (Appendix B).
2. **Adjointness and identities.** $\langle C\nu, q\rangle = \langle\nu, C^\top q\rangle$ to round-off
   on random vectors; for a plane patch at several orientations $\sum_f A_f|\tau_f| \to A_t$ and
   $\sum_f A_f\tau_f^2 \to A_t\sum|n_a|^3$ as $\Delta x \to 0$ (Appendix C).
3. **Rigid plate heave (DS V2).** The converged $J$ against a dense double-precision solve of §4's
   KKT system on a small grid; the heave added mass against $\rho\pi c^2/4$ per span (2D strip) and
   $8\rho a^3/3$ (disk); sweeps to tolerance against $\beta$ for the rules of §8.3.
4. **No leak.** After the commit, $\|D_{\mathcal O}u^{n+1} + D_{\mathcal W}w^c + D_{\mathcal S}u_{\mathcal S}\|_\infty$
   below the solver tolerance in every open cell; in a closed box with a piston sheet (a pure-Neumann
   domain: mean removal on, §7.3) the logged `leak` equals the piston's swept volume mismatch and
   vanishes with the sweeps; with two sheets stacked in the box (three pockets, one shared wall per
   pair) every $Q_{\mathcal P}$ is zero after the correction of §5.5.
5. **Mass-only sheet.** Membrane and bending off, $\beta = m_f$: the sweeps contract by at most
   $\tfrac12$ per sweep **on the modes where $\beta$ lies between the shell's and the air's effective masses** and reach $\epsilon_r = 10^{-2}$ within a few sweeps (a 2D model of the review
   needed 3–6, contracting at 0.35–0.40), and the converged step equals the monolithic solve of §4
   to tolerance. One-sweep exactness is **not** expected here: it needs $N M^{-1}N^\top = \beta^{-1}$,
   which the lumped mass gives only for a wall whose vertices belong to no other wall (§14.1).
   **Amendment (2026-10-05, S3 Task 5).** The factor on a mode with shell-side effective mass $a$ and
   air-side effective mass $b$ is $(ab+\beta^2)/((a+\beta)(b+\beta))$ (§14.1), which is $\le \tfrac12$ iff
   $(a-\beta)(b-\beta) \le 0$: $\beta$ between $a$ and $b$. At $\beta = m_f$ this holds for a wall whose
   shell-side effective mass equals $m_f$ (one wall per triangle, as in the scalar model), but walls that
   share a triangle spread $S = (N M^{-1} N^\top)^{-1}$'s spectrum around $m_f$, and on modes where $S$ and
   $\mathbb{A}$ both exceed $\beta$ (or both fall below) the factor exceeds $\tfrac12$ and approaches 1 when
   both are far from it (measured: 0.483 on the test patch with the condition met; 0.578 with
   $\mathbb{A}$ straddling $\beta$; up to 0.99 for two walls on one triangle). The claim "at most
   $\tfrac12$" is therefore conditional, and §8's rules should place $\beta$ between the two masses (the
   geometric-mean rule), which S3's V4 measures.
6. **Ledger consistency.** `mom_err` → 0 with the sweeps on a converging scene; `mom_tan`
   decreases with $\Delta x$; `J_norm` per step is continuous across a release.
7. **Sweep ladder (DS V4).** $K = 0$ diverges for a falling sheet at added-mass ratios above about 1;
   $K = 1$ is stable at every ratio and its error against $K\to$ converged is first order in $h$.
8. **Pocket.** A sheet landing on the floor: the pocket's `leak` is logged, the solve stays
   nonsingular, and the sheet's descent rate follows the squeezed air until the gap falls below a
   cell.

---

## Appendix A — The air subproblem

### A.1 Projection

$\min_u \tfrac12(u-u^*)^\top\rho V(u-u^*)$ s.t. $Du = 0$. Writing the multiplier so that it is the
pressure impulse, the stationarity condition is $\rho V(u - u^*) - D^\top q = 0$ (i.e. the Lagrangian
is $\tfrac12\|u-u^*\|^2_{\rho V} - q^\top Du$), so $u = u^* + (\rho V)^{-1}D^\top q$, and the
constraint gives $D(\rho V)^{-1}D^\top q = -Du^*$. On face $f$: $(\rho V_f)^{-1}(D^\top q)_f =
(q_{c^-}-q_{c^+})/(\rho\,\delta_f) = -(q_{c^+}-q_{c^-})/(\rho\,\delta_f)$, the discrete $-h\,\nabla p/\rho$
when $q = hp$. Cirrus's $x$ satisfies $u \mathrel{+}= \nabla x$, hence $x = -q/\rho$.

### A.2 Robin problem and the value function

With walls at speed $\nu$ and the penalty $\sum_f\tfrac12\beta_f(\nu_f-\tilde\sigma_f)^2$, the
Lagrangian is

$$
\tfrac12\|u_{\mathcal O}-u^*_{\mathcal O}\|^2_{\rho V} + \tfrac12\|\nu-\tilde\sigma\|^2_\beta - q^\top\big(D_{\mathcal O}u_{\mathcal O} + C\nu + D_{\mathcal S}u_{\mathcal S}\big).
$$

Stationarity in $u_{\mathcal O}$: $u_{\mathcal O} = u^*_{\mathcal O} + (\rho V)^{-1}D_{\mathcal O}^\top q$.
In $\nu$: $\beta(\nu - \tilde\sigma) - C^\top q = 0$, $\nu = \tilde\sigma + \beta^{-1}C^\top q$. The
constraint: $D_{\mathcal O}u^* + Lq + C\tilde\sigma + C\beta^{-1}C^\top q + D_{\mathcal S}u_{\mathcal S} = 0$,
which is §7.1. Physical check: $(C^\top q)_f = \tau_f A_f(q_{c^-}-q_{c^+})$ is positive when the
pressure is higher on the lower side and the wall tilts along $+e_f$ ($\tau_f > 0$): the wall is
pushed toward $+e_f$, and $\nu_f$ grows. ✓

Without the penalty ($\beta\to\infty$, $\nu = \tilde\sigma$ given): the dual function is
$\max_q\,[-\tfrac12 q^\top Lq - q^\top r(\nu)]$ with $r(\nu) = D_{\mathcal O}u^* + C\nu + D_{\mathcal S}u_{\mathcal S}$,
attained at $Lq = -r$, so $e_a(\nu) = \tfrac12 r^\top L^{-1} r$, $\nabla e_a = C^\top L^{-1}r = -C^\top q$,
$\nabla^2 e_a = C^\top L^{-1} C$ (§2.3). On a pocket, $r \in \mathrm{range}(L)$ is required (the
compatibility condition of §3.6) and $L^{-1}$ is the pseudo-inverse. The pocket's constant mode of
$q$ is then free, and it is **not** harmless: every wall of the pocket has one cell inside and one
outside, so the mode changes the jump across each of them and hence $C^\top q$. In the Robin problem
the walls' compliance $\kappa$ makes the operator nonsingular and fixes the level; in the closed-wall
commit the level must be supplied (§5.5).

### A.3 The dual update equals $C^\top q$

$J^{k+1} = J^k - \beta(Nv^k - \nu^{k+1})$ with $\nu^{k+1} = \tilde\sigma^k + \beta^{-1}C^\top q^{k+1}$ and
$\tilde\sigma^k = Nv^k - \beta^{-1}J^k$:
$J^{k+1} = J^k - \beta\big(Nv^k - Nv^k + \beta^{-1}J^k - \beta^{-1}C^\top q^{k+1}\big) = C^\top q^{k+1}$. ∎
(The same identity holds for sweep 0.) With an inexact Robin solve, *defining* $J^{k+1} := C^\top q^{k+1}$
keeps $\nu^{k+1} - \tilde\sigma^k = \beta^{-1}J^{k+1}$ exact, which is the relation the next shell sweep
relies on.

### A.4 Stationarity of the shell sweep

Step 1 of §5.1: $\nabla e_s(v^k) + N^\top\beta\big(Nv^k - \hat\nu^k\big) = 0$ with $\hat\nu^k = \nu^k + \beta^{-1}J^k$,
so $\nabla e_s(v^k) = N^\top\big(J^k - \beta(Nv^k - \nu^k)\big) =: N^\top J_{\rm felt}$. At convergence
$Nv = \nu$ and $\nabla e_s = N^\top J = N^\top C^\top q$: §4's first line. ✓

---

## Appendix B — The scalar model

This appendix uses its own letters: $a, b, p, s$ are the scalars below, unrelated to the axis
index, barycentric weights, pressure and face signs of the main text.

One wall; the shell's effective mass $a$ with free velocity $p$ (its step without air), the air's
added mass $b$ with free wall speed $s$: $e_s = \tfrac a2(v-p)^2$, $e_a = \tfrac b2(\nu - s)^2$,
constraint $v = \nu$. Coupled solution $v^\star = (ap + bs)/(a+b)$, $J^\star = -b(v^\star - s) = -\dfrac{ab}{a+b}(p - s)$.

### B.1 The sweep map

**Amendment (2026-10-27, S7 ruling R12).** With the relaxed datum of §5.1 a regular sweep contracts the error by $\varrho(\alpha) = 1 -
\alpha\gamma$, $\gamma = \beta(a + b)/((a + \beta)(b + \beta))$; at $\alpha = 1$ this is the factor below (S7 §7.4). S7 phase 2 measured it
on the coupled consensus ([`aero-s7-measurements.md`](aero-s7-measurements.md) §3.1.1): the per-sweep contraction on E4's first 0.2 s has
the median 0.232 at $\alpha = 1$ (the warm iterate's error lies in modes with $\gamma \approx 0.77$, not the rigid mode's 0.5), and $\alpha >
1$ brings out the stiff modes, $\gamma \approx 0.96$, with $|1 - \alpha\gamma| \approx \alpha\gamma - 1$ (the median 0.257 at 1.3, 0.447 at
1.5, 0.635 at 1.7); the s7 default stays $\alpha = 1$ (measured, not adopted).

Shell: $v = (ap + \beta\nu + J)/(a+\beta)$. Air: $\tilde\sigma = v - J/\beta$, $\nu' = (bs + \beta\tilde\sigma)/(b+\beta)$,
$J' = -b(\nu' - s)$ ($= J - \beta(v - \nu')$, A.3). The map $(\nu, J)\mapsto(\nu', J')$ is affine with
the matrix's eigenvalues $\{0,\ \varrho(\beta)\}$,

$$
\varrho(\beta) = \frac{ab+\beta^2}{(a+\beta)(b+\beta)}
\qquad(\text{sympy, } \texttt{admm\_check.py}\text{ of 2026-10-03}).
$$

### B.2 Properties of $\varrho$

$\varrho(a) = \tfrac12$ for every $b$; $\varrho(\sqrt{ab}) = 2\sqrt{ab}/(\sqrt a+\sqrt b)^2$ (the minimum,
also $\tfrac12$ at $a = b$); $\varrho \to b/(b+\beta)$ as $a\to\infty$ (contact-pinned normal motion);
$\varrho \to \beta/(a+\beta)$ as $b \to 0$ (a wall the air does not resist; see B.5). ADMM for two
convex quadratics converges for any $\beta>0$; the rate above is that of duo's proposal §4.

### B.3 Sweep 0

With the rule of §5.1: $v^0 = p + J^0/a$, $\tilde\sigma^0 = v^0 - J^0/\beta$,
$\nu^1 = (bs + \beta\tilde\sigma^0)/(b+\beta)$, $J^1 = -b(\nu^1 - s)$. At $\beta = a$: $\tilde\sigma^0 = p$,
$\nu^1 = (bs + ap)/(a+b) = v^\star$ and $J^1 = J^\star$ for every $J^0$; the first regular sweep then
gives $v^1 = (ap + a\nu^1 + J^1)/(2a) = v^\star$ (sympy, same file). With DS §5.2's rule instead
(penalty on in the first solve, toward $\nu^0 = v^n$ with the carried $J^0$): the first shell solve
returns $(ap + \beta v^n + J^0)/(a+\beta)$, halfway between the shell's own step and the old velocity
at $\beta = a$, and the first $\nu$ misses $v^\star$ by $-(a(p - v^n) + J^0)/(2(a+b))$. For a sheet
whose air was at rest relative to it ($s = v^n$) and a cold $J^0 = 0$, the step's coupled change is
$a(p - v^n)/(a+b)$ and the miss is half of it.

### B.4 Why not an absolute tolerance

Let a step end after one regular sweep whenever the residuals pass. In steady acceleration (gravity
$g$ on a sheet of mass $m$ with added mass $b$, shell-side $a = m$), the committed velocity
increment per step with DS's warm start $\nu^0 = v^n$ and penalty $\beta$ obeys
$(m + b + \beta)\,\Delta v = m\,h\,g$ instead of $(m+b)\,\Delta v = m h g$: the sheet carries a spurious
inertia $\beta$, a $(m+b)/(m+b+\beta)$ error in its acceleration that does **not** vanish as $h\to0$,
while both residuals are $O(h)$ and pass any absolute tolerance once $h$ is small. (A 2D plate test
of the review, $c = 10$ cm, $b/m = 1.19$, $\beta = m$, $h = 0.25$ ms: residuals $3\times10^{-4}$ and
$1\times10^{-3}$ m/s against DS's $10^{-2}$; normal acceleration 31 % low, tangential 50 % low.) With
sweep 0 as in §5.1 and $\beta = a$ the one-sweep step is exact in this model; for $\beta \ne a$ the
relative test of §5.2 is what bounds the error.

### B.5 The per-vertex isotropic penalty

With DS P1's $z_i\in\mathbb R^3$ and a scalar $\beta_i$, a velocity component the air does not resist
($b = 0$) obeys $v = (ap + \beta z)/(a+\beta)$, $z' = \tilde\sigma = v - J/\beta$ with $J \equiv 0$ on that
component: a proximal step toward the previous $z$ at the rate $\beta/(a+\beta)$, $\tfrac12$ at
$\beta = a = m$. Every tangential acceleration of the sheet is halved in a one-sweep step. A model
glide at 5 m/s with $b/m = 1$ and the DS stopping rule (which passes at sweep 1, $r_d = 3\times10^{-4}$
m/s) lost 1.45 m/s of in-plane speed per simulated second against the exact 2.9 m/s gain
(`admm_toy.py` of 2026-10-02). The wall term of §6.1 has no component outside the triangles'
normals, so this does not arise.

---

## Appendix C — Staircase identities

Let a plane patch of area $A_t$ and unit normal $n$ cut a uniform grid of spacing $\Delta x$. The
walls it creates are the faces whose centre-to-centre segment it crosses. An axis-$a$ face is
crossed exactly when the patch's projection onto the plane normal to $e_a$ covers the segment's
projection, a point; the crossed $a$-faces therefore tile the projected patch, of area $A_t|n_a|$, so
$\sum_{a\text{-faces}} A_f = A_t|n_a|$ up to the faces cut by the patch's boundary, $O(\text{perimeter}\cdot\Delta x)$.
With $\tau_f = n_a$ on $a$-faces:

$$
\sum_f A_f|\tau_f| = \sum_a A_t|n_a|\,|n_a| = A_t,\qquad
\sum_f A_f\tau_f^2 = A_t\sum_a|n_a|^3,\qquad
\sum_f A_f\tau_f\,e_f = A_t\sum_a |n_a|\,n_a\,e_a .
$$

The last is not $A_t n$ in general. Momentum: for a pressure-impulse jump $\Delta p\,h$ across the
patch (higher on the $-n$ side), $q_{c^-}-q_{c^+} = \mathrm{sgn}(\tau_f)\,h\Delta p$ on each wall, so the
air loses $-\sum_f A_f\,\mathrm{sgn}(\tau_f)\,h\Delta p\,e_f$; with $\sum_{a\text{-faces}}A_f\,\mathrm{sgn}(\tau_f) = A_t|n_a|\,\mathrm{sgn}(n_a) = A_t n_a$
this is $-h\Delta p\,A_t\sum_a n_a e_a = -h\Delta p\,A_t\,n$, exactly opposite to the sheet's
$\sum_f J_f n_f = h\Delta p\sum_f A_f|\tau_f|\,n = h\Delta p\,A_t\,n$: momentum is exact for a uniform jump.
For a jump varying over the patch the two sums weight the faces differently and differ by a vector
in the plane of the patch of relative size $O(\Delta x/c)$ (a 2D plate at 20° in the review:
0.5 % of $|J|$, purely tangential). Energy: the air's projection energy changes by $-q^\top C\nu$
and the sheet receives $\nu^\top C^\top q$: exact by transposition, at any resolution.

---

## References

[BHS14] Banks, Henshaw, Schwendeman. Added-mass partitioned (AMP) algorithms for FSI. JCP 2014.
[BNV08] Badia, Nobile, Vergara. Fluid–structure partitioned procedures based on Robin transmission
conditions. JCP 227, 2008.
[CGN05] Causin, Gerbeau, Nobile. Added-mass effect in the design of partitioned algorithms for
fluid–structure problems. CMAME 194, 2005.
[FMV13] Fernández, Mullaert, Vidrascu. Explicit Robin–Neumann schemes for the coupling of
incompressible fluids with thin-walled structures. CMAME 267, 2013.
[G05] Guendelman, Selle, Losasso, Fedkiw. Coupling water and smoke to thin deformable and rigid
shells. ACM TOG 24(3), 2005.
[GGNV10] Gerardo-Giorda, Nobile, Vergara. Analysis and optimization of Robin–Robin partitioned
procedures in fluid-structure interaction problems. SIAM J. Numer. Anal. 48(6), 2010.
[RM08] Robinson-Mosher, Shinar, Gretarsson, Su, Fedkiw. Two-way coupling of fluids to rigid and
deformable solids and shells. ACM TOG 27(3), 2008.
[W25] Wang, Feng, Li, Zhu. Cirrus: adaptive hybrid particle-grid flow maps on GPU. ACM TOG 44(4), 2025.
[Z25] Zheng, Luo, Li. Robust and efficient penetration-free elastodynamics without barriers. arXiv
2512.12151, 2025.
Boyd, Parikh, Chu, Peleato, Eckstein. Distributed optimization and statistical learning via ADMM.
Found. Trends ML 3(1), 2011 (residuals and stopping).
