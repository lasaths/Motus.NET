# Structural analysis in the assembly planner

Motus evaluates the quasi-static response of a partially assembled three-dimensional frame under member self-weight, robot gravity and payload gravity.
The independent variables are the installation sequence, active supports, robot configuration and attachment locations.
The analysis combines staged linear elasticity, iterative robot–structure equilibrium and optional linearised stability checks.

A candidate must satisfy the enabled criteria at each sampled configuration.
The governing configuration can occur during transfer, before the next member provides restraint.
The analysis is experimental and provides no certification of physical capacity or continuous motion clearance.

For steel sections, member roll, sparse analysis and design selection see the [structural engineering API](structures/README.md).

## Analysis configuration

Set `Search.Stability` on an `AssemblyPlanRequest`, supply a robot model and leave `Tasks` null so the planner searches for a sequence.
The values below illustrate the API.
Replace them with measured properties and project-specific limits before interpreting results.

```csharp
using Motus.Construction;

var request = AssemblyPlanner.WarrenTrussExample with
{
    RobotUrdfXml = File.ReadAllText("bamboo_icd.urdf"),
    Tasks = null,
    UseShippedPlan = false,
    Search = new BambooBuildSearch.Options
    {
        Stability = new BambooFrameStability.Settings
        {
            RobotMassKg = 1.0,
            YoungModulusPa = 15e9,
            DensityKgM3 = 700,
            OuterRadiusM = 0.012,
            WallM = 0.002,
            ElementsPerMember = 8,
            MaxDeflectionM = 0.005,
            MaxStressPa = 50e6
        }
    }
};

var plan = AssemblyPlanner.Plan(request);
Console.WriteLine(plan.Verdict);
```

[AssemblyPlanner](../src/Motus.Construction/AssemblyPlanner.cs) runs the search when the request has search options, no supplied task list and a loaded robot cell.
When structural confirmation succeeds, the planner passes the verified motion keys directly to replay.
Supplying tasks bypasses that search.
`plan.CollisionFree` reports the replay verdict.
For a separate report on a specific joint path, use [StructureTrajectoryValidator](../src/Motus.Construction/Structures/StructureTrajectoryValidator.cs).

## Multi-objective assembly optimisation

Set `Search.Optimisation` to compare feasible installation orders, support transfers and robot paths.
The default search terminates at the first successful build.
The [optimiser](../src/Motus.Construction/Bamboo/BambooBuildSearch.Optimisation.cs) minimises a dimensionless weighted mean over the complete replay-verified candidates it evaluates.

$$
J(\pi,q)=
\frac{w_T T/T_0+w_U U+w_D D/D_{\mathrm{lim}}+w_E E/E_0}
{w_T+w_U+w_D+w_E}.
$$

Here $\pi$ denotes the ordered placements and transfers, and $q$ denotes the associated joint path.
All weights are finite and nonnegative, with at least one positive weight.
A zero weight removes a preference while preserving the associated hard feasibility checks.

| Term | Definition |
| --- | --- |
| $T$ | Estimated execution time in seconds, summed over successive motion keys |
| $U$ | Maximum normal stress divided by its allowable value, or the larger of that ratio and the shear ratio when a positive shear limit is specified |
| $D$ | Maximum translation over the staged permanent states, temporary supports and sampled robot loads, including amplified drift when enabled |
| $E$ | Estimated drive energy in joules, summed over the same segments |

Use the `request` from the configuration example with a measured rate and drive model.
The following values illustrate the interface.

```csharp
var search = request.Search! with
{
    MaxConfirmations = 100,
    MaxRejected = 40,
    Optimisation = new BambooBuildSearch.Objective
    {
        MaxPlans = 8, MotionTrials = 2,
        TimeWeight = 1, UtilisationWeight = 2,
        DeflectionWeight = 2, EnergyWeight = 1,
        ReferenceSeconds = 120, ReferenceJoules = 1200,
        JointDegPerSecond = 60, JawMmPerSecond = 40, SwapSeconds = 0.6,
        IdleWatts = 5, EquivalentTorqueNm = 1, JawForceN = 10
    }
};
var result = AssemblyPlanner.Plan(request with { Search = search });
if (result.Optimisation is { } report)
{
    Console.WriteLine($"{report.Evaluated.Count} feasible plans, {report.StopReason}");
    Console.WriteLine($"First score {report.Evaluated[0].Score:G6}, selected {report.Best.Score:G6}");
    Console.WriteLine(report.Best.Cost);
}
else Console.WriteLine(result.Verdict);
```

### Time and energy estimates

For a segment, joint and jaw actuators move concurrently at specified rate limits.
Duration is the largest absolute joint or jaw increment divided by its corresponding rate, plus a dwell on a change of supporting jaw.
The calculation uses joint angles in degrees and jaw openings in millimetres.
It is independent of normalised playback timestamps and CPU time.

$$
E_i=P_{\mathrm{idle}}\Delta t_i+
\tau_{\mathrm{eq}}\sum_j|\Delta q_{ij}|+
F_{\mathrm{jaw}}(|\Delta g_L|+|\Delta g_R|).
$$

The energy calculation converts joint travel to radians and jaw travel to metres.
The equivalent torque and jaw force represent constant effective resistance.
The model excludes acceleration, posture-dependent torque, regenerative braking and load-dependent efficiency.
Calibrate these coefficients against measured cycles before interpreting the estimate as electrical consumption.

### Search limits and reproducibility

Depth-first branch and bound retains a checkpoint of the lowest-scoring complete build.
Time and work accumulate by addition, while stress utilisation and displacement accumulate by maxima.
Each prefix score is therefore a lower bound for all its continuations.
A prefix with a score at least as large as the incumbent cannot improve the selection.
Equal scores retain the first verified plan.

The search uses full motion confirmations, bypassing staged retries, transit caching and failure or dead-end memory.
After the first pass through sibling candidates, moves that consumed random samples can be retried from deterministic offsets in the planner's random stream.
`MotionTrials` includes the initial attempt.
These trials explore discrete path alternatives without continuously optimising every joint coordinate.
Each complete path undergoes collision and tracking replay before selection.
`MaxPlans` counts successful replays, while `MaxConfirmations` and `MaxRejected` bound the search effort.
The lowest observed score has no global optimality guarantee.
Inspect `Evaluated`, `Pruned`, `ReplayFailures` and `StopReason` to assess coverage.
One feasible plan establishes a baseline without demonstrating an improvement.

## Construction sequence and load transfer

1. **Screen the next member.** The search checks that each connected part reaches an anchor, solves the proposed partial frame under self-weight and rejects mechanisms or limit violations. The ranking penalty is `RankPerMetre` times the maximum displacement in metres. This first check reconstructs the active frame to compare candidates quickly.
2. **Recover construction history.** Confirmation rebuilds the accepted order with [StagedFrame](../src/Motus.Construction/Structures/StagedFrame.cs). Each stage retains the earlier deformation and internal forces, then applies the new members' weight to the enlarged frame. A later brace helps carry subsequent loads without undoing earlier sag. In contrast, `StagingMode.Reconstruct` applies all active weight to the current frame at once.
3. **Check the moving load.** [BambooBuildSearch](../src/Motus.Construction/Bamboo/BambooBuildSearch.cs) checks the same joint and jaw samples as motion verification, including both payload states at transitions. It projects the supporting jaw onto the clamped member, evaluates the robot's centre of mass and adds the carried member at its recorded offset from the right jaw. The opening key transfers the cane's weight to the structure. A parked relay acts as a temporary cantilever until the jaw picks it up again. A failed check rejects the candidate so the search can try another sequence.

A completed structural search returns the exact motion keys it checked.
The planner checks clamp force and moment about the supporting jaw even when a rigid stake carries the robot.
For installation, it evaluates the loaded frame immediately before release, including the carried cane.
New members enter stress-free.
Set `FitToleranceM` to reject a nominal member whose length differs from the distance between its displaced endpoints by more than the available clearance.
A previously unused node starts at its design position.
The check does not calculate the force needed to pull a misaligned joint into place.

The flexible span is the physical cane length.
Two equal rigid, massless offsets bridge the gaps to the node centres.
Each offset transfers force and moment and moves with the joint rotation.
For example, a 240 mm cane between nodes 300 mm apart has two 30 mm offsets.
Only the 240 mm cane contributes weight and flexible beam length.

### Incremental activation and installation compatibility

At stage $k$, let $K_k$ denote the restrained stiffness of all active members.
Let $P_k$ map the previous displacement field onto the enlarged mesh and let $\Delta f_{g,k}$ contain only the gravity loads of newly activated members.
The accumulated permanent state follows

$$
K_k\Delta u_k=\Delta f_{g,k},\qquad
u_k=P_k u_{k-1}+\Delta u_k.
$$

Previously active elements retain their internal forces and receive the incremental elastic response.
New elements start with zero internal force in their installation configuration.
The robot load is evaluated separately at each configuration, so successive samples do not accumulate robot weight.

Let $\mathbf x_A,\mathbf x_B$ denote the nominal physical cane endpoints and $\mathbf d_A,\mathbf d_B$ their displacements including connector rotation.
The signed installation mismatch immediately before release is

$$
\Delta L=\|(\mathbf x_B+\mathbf d_B)-(\mathbf x_A+\mathbf d_A)\|-L.
$$

Positive mismatch indicates that the available span exceeds the cane length $L$.
The test compares $|\Delta L|$ with the specified clearance.
It is a scalar length check and cannot establish angular alignment or insertion feasibility.

## The frame model

[PreparedFrame](../src/Motus.Construction/Structures/LinearFrame.cs) divides each straight member into 3D Euler–Bernoulli beam elements.
Each node has three translations and three rotations.
The solver assumes small displacements, small rotations and linear elastic material behaviour.
It includes axial extension, bending about two axes and torsion, and neglects transverse shear deformation.

| Input | Meaning | Unit |
| --- | --- | --- |
| `EA` | Axial stiffness | N |
| `EIy`, `EIz` | Bending stiffness about the two local axes | N·m² |
| `GJ` | Torsional stiffness | N·m² |
| `MassPerMetre` | Mass distributed along the member | kg/m |
| `AreaM2`, `Wy`, `Wz` | Area and elastic section moduli for stress recovery | m², m³, m³ |

The bamboo adapter uses a uniform circular tube, rigid joints, fixed anchors and gravity along viewer −Y.
The general `FrameModel` takes a gravity vector in model coordinates and supports springs and releases for individual degrees of freedom.
Use consistent axes when moving between the Y-up bamboo scene and a Z-up model.

The solver assembles the global stiffness matrix and solves the free degrees of freedom.

$$
K_{ff} u_f = f_f
$$

The load vector includes distributed self-weight and applied forces and moments.
A Cholesky factorisation is reused while the stiffness and restraints stay unchanged.
A singular stiffness indicates an unrestrained motion in the model.
The solver recovers displacement between nodes using the beam interpolation and the response to loads inside each element.
This matters even for a beam fixed at both ends, where both nodal translations can be zero while the middle sags.

### Section properties and constitutive assumptions

Let $r_o$ denote the outer radius, $t$ the wall thickness and $r_i=r_o-t$ the inner radius.
The adapter evaluates the annular section properties from

$$
A=\pi(r_o^2-r_i^2),\qquad
I_y=I_z=I=\frac{\pi}{4}(r_o^4-r_i^4),\qquad
J=2I,\qquad W=\frac{I}{r_o}.
$$

The distributed gravity load per unit physical length is $\mathbf q=\rho A\mathbf g$.
The bamboo adapter sets $G=E/[2(1+\nu)]$ with $\nu=0.3$.
This isotropic approximation fixes the ratio of bending to torsional rigidity.
Changing $E$ therefore changes both responses.
Use an explicit `FrameSection` when measured axial, bending and torsional rigidities require independent calibration.
A uniform tube omits taper, ovality, nodes in the culm and longitudinal variation in material properties.

### Element interpolation and consistent loading

The local $x$ axis runs from end A to end B.
For an element of length $\ell$, the local displacement vector contains the six degrees of freedom at each end in the order $(u,v,w,\theta_x,\theta_y,\theta_z)$.
Axial displacement and twist use linear interpolation.
In the local $xy$ plane the transverse displacement uses cubic Hermite interpolation with $\xi=x/\ell$.

$$
\begin{aligned}
v(\xi)={}&(1-3\xi^2+2\xi^3)v_A
+\ell(\xi-2\xi^2+\xi^3)\theta_{zA}\\
&+(3\xi^2-2\xi^3)v_B
+\ell(-\xi^2+\xi^3)\theta_{zB}.
\end{aligned}
$$

The orthogonal bending plane uses $w$ and the slope $-\theta_y$.
The [element kernel](../src/Motus.Construction/Structures/FrameKernel.cs) implements the stiffness obtained from the strain energy

$$
U_e=\frac12\int_0^\ell
\left[EA(u')^2+GJ(\theta_x')^2+EI_z(v'')^2+EI_y(w'')^2\right]\,dx.
$$

Primes denote derivatives with respect to local distance $x$.
For a uniform local load $q_y$, the equivalent end forces are $q_y\ell/2$ at both ends.
The corresponding end moments about $z$ are $q_y\ell^2/12$ at A and $-q_y\ell^2/12$ at B.
A concentrated force acts through the displacement shape functions at its actual position.
A concentrated bending moment acts through the corresponding slope functions.
This virtual-work formulation permits continuous attachment coordinates within an element without moving the load to the nearest node.

### Joint offsets, releases and static condensation

For an offset vector $\mathbf r$ from a joint centre to a cane end, small-rotation kinematics and virtual work give

$$
\mathbf u_e=\mathbf u_j+\boldsymbol\theta_j\times\mathbf r,\qquad
\mathbf M_j=\mathbf M_e+\mathbf r\times\mathbf F_e.
$$

The element transformation $T_e$ includes this coupling at the outer ends of the member.
The assembly contributions are $T_e^{\mathsf{T}}k_eT_e$ and $T_e^{\mathsf{T}}f_e$.
Consequently the connector contributes a lever arm even though its distributed weight is zero.

In the general frame API, a released or elastically connected component can have different displacements on the joint and element sides.
Partition the connection equations into retained joint coordinates $a$ and internal element-side coordinates $b$.
Eliminating $b$ gives the Schur complement

$$
\bar K=K_{aa}-K_{ab}K_{bb}^{-1}K_{ba},\qquad
\bar f=f_a-K_{ab}K_{bb}^{-1}f_b.
$$

Condensation applies to the load vector as well as stiffness.
For example, a rotational release must remove the transmitted end moment under distributed gravity.
The solver recovers the element-side coordinates after solving the retained system so that curvature and internal forces reflect the release.

### Numerical conditioning and interior extrema

The dense Cholesky solver tests each pivot against $10^{-10}$ times the magnitude of the corresponding original diagonal entry.
A failed pivot can indicate a mechanism or severe numerical ill-conditioning.
Inspect restraints, released degrees of freedom and stiffness ratios before interpreting a failed solve.
The free-degree residual measures algebraic equilibrium.
It cannot establish convergence with respect to element length.

The [field recovery algorithm](../src/Motus.Construction/Structures/FrameFieldBounds.cs) partitions each element at concentrated loads.
It superposes the homogeneous end-displacement field and the fixed-end response to loads within the element.
On each interval the translation and rotation components are polynomials of degree at most four.
The solver reconstructs five Bernstein control vectors from evaluations at the endpoints, quarter points and midpoint.

$$
\mathbf d(s)=\sum_{i=0}^{4}\binom{4}{i}s^i(1-s)^{4-i}\mathbf b_i,\qquad
\max_{0\le s\le1}\|\mathbf d(s)\|\le\max_i\|\mathbf b_i\|.
$$

The inequality follows from the nonnegative basis weights summing to one.
Recursive de Casteljau subdivision tightens the bound.
The implementation retains the upper bound at the depth limit of 20 and uses an absolute pruning tolerance of $10^{-12}$ in the field's SI units.
This tolerance controls polynomial evaluation within the discretised model.
It says nothing about uncertainty in material properties or boundary conditions.

## Robot–structure equilibrium

For each mass, gravity produces both a force and a moment about the attachment point.

$$
\mathbf F = \sum_i m_i\mathbf g,
\qquad
\mathbf M = \sum_i (\mathbf p_i-\mathbf p_{\mathrm{clamp}})\times(m_i\mathbf g)
$$

For example, a 1 kg robot weighs 9.81 N.
Moving its centre of mass horizontally from 50 mm to 200 mm away from the clamp increases the gravity moment from 0.49 to 1.96 N·m.
The weight stays constant while the bending demand quadruples.

The bamboo search assumes one supporting jaw per segment and distributes robot mass uniformly along the arm by default.
Set `RobotComInBase` to return a measured centre of mass in the clamped gripper frame, in metres, excluding payload.
The solver updates the robot pose as the member deforms and repeats the load calculation until translation and rotation converge.

For a general robot, [StructureMountedRobot](../src/Motus.Construction/Structures/StructureMountedRobot.cs) accepts explicit link masses or `LinkMass.FromTree` from URDF inertials.
[EvaluateGrips](../src/Motus.Construction/Structures/StructureMountedRobot.Grips.cs) distributes loads across several grips using frame and grip compliance.
Released directions transmit no load, finite stiffness represents a spring, and rigid directions require compatibility.
The solver fits all rigid constraints together and checks them again at the deformed pose.
The solver checks final force and moment balance about the robot centre of mass.
The bamboo search does not infer a multi-grip load split from simultaneous jaw contact.

### Single-attachment iteration

At fixed joint coordinates, the solver starts from the attachment frame under permanent loads.
Each iteration transforms the link centres of mass into world coordinates, forms their resultant wrench about the deformed beam centreline, solves the elastic frame and updates the robot base through the fixed mounting transform.
The default termination criteria require successive attachment translations and rotation vectors to differ by at most $10^{-9}$ m and $10^{-9}$ rad, respectively.
The default iteration limit is 25.
A nonconverged sample fails the coupled check even if its final displacement falls below the specified limit.

The moment depends on the reference point.
For a force $\mathbf F$ applied at beam point $B$, the equivalent moment about jaw origin $J$ is

$$
\mathbf M_J=\mathbf M_B+(\mathbf p_B-\mathbf p_J)\times\mathbf F.
$$

[Static effort recovery](../src/Motus.Construction/Structures/StaticEffort.cs) uses the transported moment in the virtual work of the moving jaw.
Central differences of forward kinematics perturb one independent driver at a time by $10^{-6}$ rad or m.
The calculation includes dependent joint motion through the kinematic tree.
The resulting effort excludes inertia, drive friction and transmission losses.

### Multiple attachments and load sharing

For $n$ grips the solver constructs a $6n\times6n$ compliance matrix $C$ from unit force and moment responses.
Block $C_{ij}$ maps a wrench at grip $j$ to the displacement and rotation at grip $i$.
The off-diagonal blocks couple grips through the structure.

The solver first fits the rigid directions jointly by iterative least squares.
It then solves for $6n$ local wrench components $\lambda$ and six rigid-body increments $x$.
For the constrained directions the compatibility equations have the form

$$
(C_{\mathrm{local}}+D)\lambda-Gx=g_0-a_0.
$$

Here $D$ represents grip compliance, $G$ maps base motion to local grip motion, $g_0$ contains the initial gaps after fitting and $a_0$ is the permanent-load displacement at the grips.
A finite positive stiffness $k$ contributes $1/k$ to the corresponding diagonal of $D$.
A rigid direction contributes zero compliance.
A released direction replaces its compatibility equation with $\lambda_i=0$.

Six further equations enforce force and moment equilibrium using the displaced attachment positions.
The solver checks rigid closure again in the final deformed member frames.
Default compatibility tolerances are 1 mm and 0.01 rad per constrained component.
These geometric tolerances serve a different purpose from the numerical iteration tolerances.

## Interpreting the checks

| Check | What the result means |
| --- | --- |
| Displacement | `MaxDeflectionM` limits the largest translation magnitude anywhere along the frame, including lateral motion. |
| Normal stress | `MaxStressPa` limits combined axial and bending stress. Missing area or either section modulus on any member makes a requested stress check fail. |
| Shear | `MaxShearPa` optionally screens circular tubes for transverse shear plus torsion. |
| Buckling | `MinBucklingFactor` optionally requires the first positive critical load multiplier to reach a chosen minimum. An unresolved mode fails this check. |
| Second-order drift | `CheckSecondOrderDrift` checks amplified drift with axial forces held at their linear values. Reported drift and utilisation use the larger of linear and amplified values. It does not update grip sharing or collision geometry. |
| Attachment | `ClampCapacity` limits resultant force and moment at the bamboo mount. The general trajectory validator also accepts `GripCapacities` and per-driver `MaxDriverEffort` in N·m or N. |
| Collision | `CheckDeformedCollisions` adds a sampled capsule screen during bamboo confirmation. The general validator's `RequireDeformedStructure` requires a base-aware checker and coverage of all members. |

For a circular tube with section modulus $W$, the normal stress measure is

$$
\sigma = \frac{|N|}{A} + \frac{\sqrt{M_y^2+M_z^2}}{W}.
$$

For other sections the solver adds the absolute bending contributions about the two axes.
It splits the element at point loads and bounds the peak over each interval, including extrema between nodes.
The optional tube shear measure adds $2V/A$ and $|T|/(2W)$, where $V$ is resultant transverse force and $T$ is torque.

[LinearBuckling](../src/Motus.Construction/Structures/FrameBuckling.cs) integrates axial force over each load interval and solves for the first positive multiplier of the current load pattern.

$$
(K + \lambda K_G)\phi = 0
$$

A factor of 1 means the idealised frame reaches a bifurcation at the modelled load.
A factor of 2 scales **all** loads in that pattern, including self-weight.
It does not mean the robot can carry twice the payload.
No modelled compression gives an infinite factor.
For a compressed frame, check convergence and repeat with more elements, especially near releases and point loads.

### Geometric stiffness and eigenvalue extraction

The solver splits the axial-force diagram at concentrated loads.
On each interval, axial force varies at most linearly and each cubic Hermite displacement has a quadratic slope.
The product of two slopes and axial force therefore has degree at most five.
Three-point Gauss–Legendre quadrature integrates this polynomial exactly within the assumed element field.
The geometric stiffness includes bending in both transverse planes and excludes torsional and lateral–torsional buckling.

With $K=LL^{\mathsf{T}}$ on the free degrees of freedom, the solver forms the symmetric matrix

$$
H=L^{-1}(-K_G)L^{-\mathsf{T}},\qquad
\lambda_{\mathrm{cr}}=\frac{1}{\mu_{\max}^{+}(H)}.
$$

The largest positive eigenvalue governs forward loading.
Selecting the eigenvalue of largest absolute magnitude could select a reverse-load mode in a frame with mixed tension and compression.
Cyclic Jacobi rotations reduce the off-diagonal entries.
The default stopping criterion limits the maximum absolute off-diagonal row sum to $10^{-10}$ times the largest positive diagonal estimate, with a maximum of 500 sweeps.
The recovered mode has unit maximum absolute component and represents a relative shape.

An element with both end rotations released and transverse translations restrained can lose its internal bending mode after condensation.
The solver checks each compressed single-element member for representable curvature in both planes.
A resolved mode elsewhere in the frame cannot compensate for a missing local mode.
An unresolved calculation returns `Converged = false` and an undefined factor.

### Second-order displacement correction

Define $S=-K_G$ at the axial forces from the first-order solution $u$.
The optional correction solves

$$
(K-S)\Delta u=Su,\qquad u_{\mathrm{II}}=u+\Delta u.
$$

The implementation recovers the incremental field using the same end-connection maps as the elastic solve.
With compression present, the check requires at least two elements per member and a positive-definite tangent matrix.
A failed factorisation makes the drift check fail.
This single correction freezes axial forces and omits post-buckling equilibrium, large rotations and redistribution of grip loads.

## Analytical verification example

Consider a horizontal cantilever of physical length 0.240 m with a fixed root, zero connector offsets and a 9.81 N vertical tip force acting through the centreline.
Use the section and material properties from the configuration example.
The load represents a 1 kg point mass with zero additional applied couple.
The member also carries its own uniformly distributed weight.

| Quantity | Expression | Reference value |
| --- | --- | ---: |
| Cross-sectional area | $A$ | 138.230 mm² |
| Second moment of area | $I$ | 8,432.035 mm⁴ |
| Distributed weight | $q=\rho A g$ | 0.949226 N/m |
| Root reaction magnitude | $P+qL$ | 10.0378 N |
| Root bending moment magnitude | $PL+qL^2/2$ | 2.38174 N·m |
| Extreme-fibre bending stress | $M_{\mathrm{root}}r_o/I$ | 3.38956 MPa |
| Self-weight tip deflection | $qL^4/(8EI)$ | 0.003112 mm |
| Point-load tip deflection | $PL^3/(3EI)$ | 0.357403 mm |
| Total tip deflection | $\delta_g+\delta_P$ | 0.360515 mm |

These are closed-form reference values calculated independently of the finite-element solver.
The displacement ratio against the example 5 mm limit is 0.0721.
The stress ratio against 50 MPa is 0.0678.
Displacement governs these two criteria for this load case.
An eccentric robot centre of mass would introduce an additional couple and change both ratios.

## Verification and interpretation

- Check units, supports, tube dimensions, measured stiffness, mass distribution and the payload offset. Use limits appropriate to the actual connections and material.
- Refine the mesh and trajectory sampling independently. In the general validator, `MaxDriverStep` bounds increments in radians or metres. Narrow contact permissions with `AllowedContacts` and identify old rigid proxies with `RigidMemberObjects`.
- Inspect `AllValid`, `FirstFailure` and each sample's `Failures`. `PeakUtilisation` covers configured positive translation, rotation, normal stress and shear limits only. A value below 1 can coexist with a failed collision, grip, effort or buckling check.
- Check separately for impact, acceleration, slipping, local crushing, splitting, imperfections and nonlinear failure. The frame model cannot establish those capacities.

For implementation details see [ADR 0004](adr/0004-deformation-aware-assembly-core.md) and [Methods and references](METHODS.md).
The [beam tests](../tests/Motus.Core.Tests/FrameConnectionTests.cs), [buckling tests](../tests/Motus.Core.Tests/FrameBucklingTests.cs) and [grip tests](../tests/Motus.Core.Tests/MultiGripTests.cs) give reproducible examples.
