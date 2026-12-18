# Structural analysis in the assembly planner

A finished truss can be stiff even when the first few members form a flexible cantilever.
Motus checks the structure available **at the current stage**.
Moving the robot or picking up a member can change the governing load before another connection is made.

These experimental checks are optional.
They estimate quasi-static behaviour for planning.
A successful search means the model passed the enabled checks at the sampled states.
It does not certify the physical structure or the complete motion between samples.

## Enable the check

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
It then builds and replays the chosen tasks.
Supplying tasks bypasses that search.
`plan.CollisionFree` reports the replay verdict.
For a separate report on a specific joint path, use [StructureTrajectoryValidator](../src/Motus.Construction/Structures/StructureTrajectoryValidator.cs).

## How a candidate is evaluated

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

## Why robot posture matters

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

## Before relying on a plan

- Check units, supports, tube dimensions, measured stiffness, mass distribution and the payload offset. Use limits appropriate to the actual connections and material.
- Refine the mesh and trajectory sampling independently. In the general validator, `MaxDriverStep` bounds increments in radians or metres. Narrow contact permissions with `AllowedContacts` and identify old rigid proxies with `RigidMemberObjects`.
- Inspect `AllValid`, `FirstFailure` and each sample's `Failures`. `PeakUtilisation` covers configured positive translation, rotation, normal stress and shear limits only. A value below 1 can coexist with a failed collision, grip, effort or buckling check.
- Check separately for impact, acceleration, slipping, local crushing, splitting, imperfections and nonlinear failure. The frame model cannot establish those capacities.

For implementation details see [ADR 0004](adr/0004-deformation-aware-assembly-core.md) and [Methods and references](METHODS.md).
The [beam tests](../tests/Motus.Core.Tests/FrameConnectionTests.cs), [buckling tests](../tests/Motus.Core.Tests/FrameBucklingTests.cs) and [grip tests](../tests/Motus.Core.Tests/MultiGripTests.cs) give reproducible examples.
