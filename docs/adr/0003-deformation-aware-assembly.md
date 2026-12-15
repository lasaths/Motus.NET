# ADR 0003: Deformation-aware structural assembly, first slice

## Status

Proposed. Experimental. Off by default. Outside the Supported surface. ADR 0004 extends this ADR and changes decisions 5, 7 and 10.

## Context

Robots attach to and move on the structure that they build. The structure is flexible. Self-weight, robot weight and the robot centre-of-mass moment move the attachment. This changes the robot base pose, reach and clearance.

### Audit (master 84a1fd4, Motus.NET 2.4.0)

- `BambooFrameStability` (`src/Motus.Construction/Bamboo`) is the only structural solver. It is a feasibility filter for `BambooBuildSearch` (`Options.Stability`, off by default).
- Method: linear elastic 3D Euler–Bernoulli frame. 6 DOF for each node, 12 DOF for each element. One tube section for all members. Rigid connectors. Fully fixed anchors. Dense matrix and dense Cholesky.
- Self-weight is lumped at element nodes (`mL g / 2` at each end). Gravity is fixed along −Y (viewer convention).
- The robot is one vertical point load at interior element nodes. The centre-of-mass moment is not applied.
- It returns only `Report(Ok, MaxDeflectionM, MaxStressPa, Note)`. It does not return the displacement field, reactions or rotations.
- Each call assembles and factorises the matrix again. It does not keep a prepared model.
- The singular check compares each pivot with the largest diagonal term. Translation and rotation terms have different units, so this threshold mixes units.
- Bug (confirmed): with `ElementsPerMember = 1` a member has no interior node. The robot load case is then not applied, and the report does not tell this. A regression test is added.
- Robot mass: `UrdfLink.Mass` exists, but only `UrdfWriter` reads it. `UrdfRobotLoader` does not read `<inertial>`. `KinematicTree` has no mass data. The settings note says "the URDF has no masses".
- Kinematics: `TreeForwardKinematics.ComputeLinkTransformsInto` gives a world 4×4 (row-major `double[16]`) for each link. `Transforms` has the 4×4 helpers. The new code uses these types. It adds no new vector, matrix or frame type.
- Units: metres, kilograms, newtons, radians, pascals. Robot coordinates are Z-up (URDF). The viewer is Y-up.
- Collision certification (`SegmentCertifier`) assumes a rigid environment.

## Decision

1. **Native versus external solver.** Keep a native, managed linear solver in Motus.NET. It has no new package dependency. An external solver (PyNite) is a test-only reference. It is not a core or test-project dependency. OpenSees, Karamba3D and BriefFiniteElement.NET stay candidates for later reference or nonlinear work.
2. **Beam formulation.** Linear elastic 3D Euler–Bernoulli frame element, small displacements and small rotations. This is the formulation that `BambooFrameStability` uses. No Timoshenko, second-order or co-rotational terms in this slice.
3. **Matrix solver.** Dense symmetric matrix and dense Cholesky, from the existing code. Factorise once in a prepared model. Solve many load cases on the same factor. The pivot check uses the original diagonal term of each DOF, so units do not mix. Sparse storage waits for benchmark data that shows a need.
4. **Structural model.** Small immutable records: `FrameNode`, `FrameSection` (EA, EIy, EIz, GJ, mass per metre), `FrameMember`, `FrameSupport` (a mask of fixed DOFs) and `FrameModel` (with a gravity vector). Each member has its own section. Measured EI and GJ can go in directly. `PreparedFrame` keeps the DOF map, element matrices, the factor and the self-weight solution.
5. **Robot physical properties.** Explicit `LinkMass` records (link name, mass, centre of mass in the link frame). A payload is a `LinkMass` on the link that carries it. Motus does not invent masses. A link without a mass record gives a diagnostic. URDF `<inertial>` import is a later step.
6. **Attachment load mapping.** The robot gravity wrench is `F = m g` and `M = Σ (c_i − p) × m_i g`, about the deformed centreline point `p` of the attachment. The wrench is applied at the exact member parameter. It is not moved to the nearest node. The element load vector is `Bᵀ w`, with `B` the element interpolation (linear axial and torsion, cubic Hermite bending). This is energy-consistent. It conserves force and moment.
7. **Connection representation.** Rigid connections only in this slice, as in `BambooFrameStability`. Supports can fix any subset of the 6 DOFs of a node. Releases, springs and offsets are a later step.
8. **Deformation representation.** The reference model does not change. A solution holds the displacement vector. `EvaluateMember` returns the reference and deformed point and frame at a member parameter, from the same interpolation as the load mapping. The rotation of the frame uses the exact axis-angle rotation of the small rotation vector. No scale factor applies to physical results.
9. **Robot-structure coupling.** One rigid attachment. Fixed-point iteration: deformed attachment frame → robot base → forward kinematics → wrench → solve. It stops on translation and rotation tolerances. If it does not converge in the iteration limit, the status is `NonConvergence`. It does not accept the last iterate silently.
10. **Planner integration.** None in this slice. The new API is a query for one state. Collision certificates are not claimed for a deforming structure. Trajectory post-validation is the next step.
11. **Host and dependency compatibility.** Code goes in `Motus.Construction` (it already holds the frame solver and references `Motus.Geometry`). No Rhino, Grasshopper, Python or commercial dependency. No new project. Managed code only, so the WASM viewer is not affected.
12. **Reuse.** `BambooFrameStability` uses the shared element stiffness and Cholesky kernel. Its loads, report and thresholds do not change. Only the `ElementsPerMember = 1` bug is fixed.

## Literature (primary sources)

- Frame stiffness, equivalent nodal loads, Hermite interpolation: Przemieniecki, *Theory of Matrix Structural Analysis* (1968); McGuire, Gallagher and Ziemian, *Matrix Structural Analysis*, 2nd ed. (2000).
- Consistent loads give exact nodal displacements for prismatic Euler–Bernoulli beams: Tong (1969), AIAA J. 7(1), DOI `10.2514/3.5067`. The analytical tests use this property. Between nodes the cubic interpolation has a discretisation error.
- Sequence planning with linear frame checks for bar structures: Huang et al. (2016) FrameFab, DOI `10.1145/2980179.2982401`; Huang et al. (2021), arXiv 2105.11438, DOI `10.1007/s41693-021-00062-z`. They use linear frame deformation as a constraint during sequencing. They do not couple the robot weight to the deformed base.
- ASAP (Tian et al. 2023, arXiv 2309.16909): physics-based feasibility in assembly sequence planning.
- Discrete Elastic Rods (Bergou et al. 2008, DOI `10.1145/1360612.1360662`): for large bending of active members. Not necessary for small-strain frames. Deferred.
- Centre of mass from forward kinematics: Lynch and Park, *Modern Robotics* (2017).

## File-level plan

| File | Change |
|------|--------|
| `src/Motus.Construction/Structures/FrameKernel.cs` | New. Element stiffness, transform and Cholesky, moved out of `BambooFrameStability`. |
| `src/Motus.Construction/Structures/LinearFrame.cs` | New. Model records, `PreparedFrame`, `FrameSolution`, `MemberWrench`, `EvaluateMember`. |
| `src/Motus.Construction/Structures/StructureMountedRobot.cs` | New. `LinkMass`, `RobotAttachment`, the coupled query and its result. |
| `src/Motus.Construction/Bamboo/BambooFrameStability.cs` | Use the kernel. Fix the `ElementsPerMember = 1` omission. |
| `tests/Motus.Core.Tests/LinearFrameTests.cs` | New. Analytical, equilibrium, mapping, cache and failure tests. |
| `tests/Motus.Core.Tests/StructureMountedRobotTests.cs` | New. Robot wrench, attachment frame, diagnostics, iteration, benchmark. |
| `tests/Motus.Core.Tests/LinearFrameReferenceTests.cs` | New. Compares with the committed PyNite results. |
| `tools/structures/pynite_reference.py` | New. Test-only reference script. |
| `tests/fixtures/structures/` | New. Case definitions (JSON) and reference results (CSV). |
| `docs/METHODS.md`, `docs/roadmap.md`, `CHANGELOG.md` | Method entry, roadmap items, Unreleased entry. |

## Test and validation plan

- Analytical: axial bar, cantilever with tip force, tip moment, uniform load, torsion, simply supported beam (centre load and uniform load), and a cantilever with force and moment between nodes plus self-weight.
- Equilibrium: support reactions balance the applied force and moment. Load mapping conserves force and moment.
- Invariance: a rotated model gives rotated results. Linear superposition holds.
- Cache: the prepared model gives the same result as a new preparation. The factor is not rebuilt for a new robot state.
- Failure: a mechanism gives `Mechanism` with the node and DOF. Bad input throws. Missing mass gives a diagnostic. An iteration limit gives `NonConvergence`.
- Robot: centre of mass and wrench for known link masses; the moment changes with the posture; the base follows the attachment translation and rotation; the reference geometry does not change.
- Reference solver: PyNite 3.3.0 on a cantilever and an L-frame with self-weight and between-node wrenches.
- Benchmark: preparation and solve time for models of increasing size. The numbers are measurements on one machine. They are not targets.
- Physical experiments (handoff section 26): not done. No result in this slice is an experimental validation.

## Risks, assumptions and open questions

- Linear theory: small displacements and rotations, no buckling, no geometric stiffness. Results are not a structural safety statement.
- Rigid connections and ideal supports. For bamboo, connection compliance can be the largest error.
- Stress-free activation at the design geometry. No installation history.
- Single rigid attachment. It transmits the full wrench. A pin or a sliding gripper needs a different mapping.
- Masses come from the user. Wrong masses give wrong results.
- Dense Cholesky has O(n³) preparation and O(n²) solve. This is acceptable only for small models.
- The section reference axis follows `BambooFrameStability` (local z = x × global Y, or × global X when the member is near Y). For a non-circular section the user must align EIy and EIz with these axes.
- Open: which connection stiffness data to measure first; when to start URDF `<inertial>` import; the trajectory post-validation API.

## Consequences

- Existing behaviour stays the same, except that `ElementsPerMember = 1` now applies the robot load.
- New API is experimental and off by default. It does not change any planner.
