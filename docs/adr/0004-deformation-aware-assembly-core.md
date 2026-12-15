# ADR 0004: Deformation-aware assembly, core extension

## Status

Proposed. Experimental. Off by default. Outside the Supported surface. This ADR extends ADR 0003. Decisions 5, 7 and 10 of ADR 0003 change as this ADR tells.

## Context

ADR 0003 added one structure query: a linear frame, one rigid robot attachment and the robot gravity wrench. Robots that build a structure also have these needs:

- Masses from the robot description.
- More than one grip on the structure at the same time.
- Connections that are not rigid.
- A structure that grows step by step.
- A check of a full path, and a check that a planner can use.

This ADR covers the Motus.NET core only. It adds no Grasshopper or viewer work.

## Decision

1. **Robot physical properties.** `UrdfRobotLoader` reads `<inertial>`: mass, centre-of-mass origin (xyz, rpy) and the inertia values. `KinematicLink.Inertial` keeps them. The link fingerprint does not include them. A link without a mass value has no inertial data. A negative or non-finite mass throws. `LinkMass.FromTree` gives the mass list. A payload or a carried element is one more `LinkMass` on the link that carries it.
2. **Multiple grips.** `StructureMountedRobot.EvaluateGrips` treats the robot as one rigid body on n grips. Each grip has a stiffness for each local DOF: rigid (+∞), spring or released (0). The unknowns are the grip wrenches λ (in grip axes) and the small body motion x about the reference base. The equations are:
   - compatibility for each grip DOF: (C + S) λ − G x = −a₀,
   - equilibrium of the body: Σ Gᵢᵀ λᵢ = W.

   Here C = B K⁻¹ Bᵀ comes from 6n unit-wrench solves on the prepared factor, S = 1/k, a₀ is the self-weight motion and W is the gravity wrench. A released DOF has λ = 0. The total wrench is conserved by construction. The load sharing of an indeterminate case follows the stiffness. The reference grip frames must close the loop with forward kinematics (tolerance 1 mm and 0.01 rad), else the status is `IncompatibleAttachment`. A singular system gives `Mechanism`. The robot body is rigid. Robot compliance can go in the grip springs.
3. **Connections and supports.** `FrameMember.EndA` and `EndB` take a `FrameEndConnection`: a stiffness for each local DOF (+∞ rigid, 0 released, finite spring). The end element gets one extra DOF for each connection DOF that is not rigid. Static condensation removes these DOFs: K_c = A_nn − A_ni A_ii⁻¹ A_in. The solve recovers the element-side end displacements. `FrameSupport.Springs` adds a grounded spring on each DOF that is not fixed. The reactions include the spring forces. Assumptions: the connection has no size, no offset and no mass. Springs are linear and uncoupled in the member local axes. The model has no contact, slip or gaps.
4. **Exact field inside an element.** The displacement inside an element is the end interpolation plus the clamped–clamped response to the loads in that element (point wrenches and uniform load). This is exact for Euler–Bernoulli beams. Grip compliance and deformed frames thus do not depend on the mesh. Before this change, a grip between element nodes was approximately 10 % too stiff in the dual-grip reference case.
5. **Section forces and stress.** A solution gives member end forces. `FrameSection` takes optional A, Wy and Wz. The stress indicator is |N|/A + |My|/Wy + |Mz|/Wz at element ends, element mid-points and point-load positions. `CouplingOptions.MaxStressPa` checks it. This is an indicator for screening, not a code check.
6. **Progressive assembly.** `StagedFrame` prepares one frame for each stage: the members installed so far, their nodes and the supports on those nodes.
   - Accumulate mode: each stage adds the self-weight of its new members on the structure of that stage. New members go in stress-free. They carry only the loads of later stages.
   - Reconstruct mode: each stage is its full self-weight on its structure, as if built at once.
   - `Stage(k)` is a frame view whose self-weight state is the locked-in state. All robot queries of a stage use this view without a change and reuse the factor of that stage.

   The superposition uses the design geometry (small displacements). A new member goes in between the design node positions.
7. **Trajectory validation.** `StructureTrajectoryValidator.Validate` runs the structure query for each joint sample of a path. It reports deflection, rotation, stress, utilisation against the user limits, grip loads, the deformed base and the TCP drift against the rigid structure. Optional hooks: a reach check on the deformed geometry, and a base-frame collision check. The collision scene has capsules on the deformed member centrelines plus a static scene. The result holds at the samples only.
8. **Planner integration.** `StructuralFeasibilityChecker` decorates any `ICollisionChecker`. A state is valid only when all of these are true:
   - the structure query converges,
   - the structural limits hold,
   - the optional TCP drift and reach checks pass,
   - the inner checker passes.

   A base-frame inner checker gets the deformed base and the deformed structure scene. Planners and the trajectory validator take the decorator through `PlanningOptions.CollisionChecker` and `TrajectoryValidationOptions.CollisionChecker`. Without the decorator, nothing changes. `IConstraintChecker` sees only the TCP frame, so it cannot carry this check.
9. **Linear buckling.** `PreparedFrame.LinearBuckling` estimates the smallest-magnitude load factor of (K + λ K_G) φ = 0 by inverse iteration on the prepared factor. K_G is the consistent geometric stiffness from the mid-point axial force of each element (bending terms only). Released ends condense K_G with the elastic map. The estimate does not include torsional or lateral–torsional buckling. It is for screening only.

## Validation

- Closed forms: cantilever tip and interior deflection with a load inside one element, simply supported beam from pinned ends, root rotational spring (PL³/3EI + PL²/k), axial end spring in series, support spring, stress PL/W, cantilever and pinned Euler loads, staged cantilever sag and a stress-free post.
- Statics: three pins share the weight as statics gives. Springs share an indeterminate load in the stiffness ratio. The grip wrenches always sum to the gravity wrench.
- PyNite 3.3.0 (test only): a rigid body on two grips of a fixed–fixed beam, a portal with a pinned beam, support springs, and a staged portal. PyNite models the robot body as a star of members 10⁶ times stiffer, so that case uses a tolerance of 10⁻⁴. The other cases agree to approximately 10⁻¹¹.
- Planner: `JointLinearPlanner` gives the same path with and without the decorator when no limit is set. A deflection limit rejects a heavy goal and a path through a heavy posture. The core `TrajectoryValidator` uses the decorator.

## Risks and open questions

- All of ADR 0003 still applies: linear theory, small displacements, user masses, dense Cholesky for small models only.
- The robot body is rigid between grips. A flexible arm needs a robot stiffness model.
- Each structure query solves 6n unit cases for n grips. A planner that checks many states pays this cost for each state.
- The staged state uses superposition on the design geometry. Large sag before a later member goes in is outside this model.
- The trajectory and planner checks hold at the samples only. No continuous certificate exists for a deforming structure.
- Open: measured connection stiffness for bamboo and timber joints. A sparse solver for larger models. A cache of the grip compliance for a fixed set of grips.

## Consequences

- Existing behaviour stays the same. All new API is opt-in.
- `FrameSection`, `FrameMember` and `FrameSupport` get optional parameters with defaults. Existing calls compile without a change.
