# Structural development roadmap

**Objective.** Given a target assembly, robot, tools, stock and engineering limits, find a sequence and motion that satisfy every required check through construction, including temporary states. If the search cannot demonstrate feasibility, report the governing failure or uncertainty and the search limits.

**Handoff, 21 December 2026.** Read the [current TODOs, reproduction steps and results](structural-todos.md) first. Continue temporary brace optimisation from [#119](https://github.com/lasaths/Motus.NET/pull/119). The implementation and this roadmap are on separate branches. Checkboxes track integration and review. Branch evidence is listed below.

**Status.** Experimental track. Baseline reviewed at [4a213ab](https://github.com/lasaths/Motus.NET/commit/4a213ab37d63da6bf1b7e6c8beb4fee12d273d60). S10–S27 continue the [nine coverage areas](structures/limitations.md). They are work identifiers, independent of [product milestones](roadmap.md) and release versions. Individual slices can have evidence while their wider package remains open. No controller integration or hardware authorisation is in scope.

## Start here on every task

1. Read [AGENTS.md](../AGENTS.md), [analysis and assumptions](structural-analysis.md), [engineering API](structures/README.md), [validation](structures/validation.md) and [limitations](structures/limitations.md). Check current master, open PRs and fixtures before assigning new work. A branch, demo or proposed interface is not a shipped feature.
2. Select one unchecked deliverable below with satisfied prerequisites. Use the current TODOs to avoid repeating completed branch work. State the affected physical assumptions, units, failure mode and expected observation in the PR.
3. Add a failing case or independent reference first. Keep construction behaviour opt-in and preserve public APIs and default replay. Do not regenerate golden outputs merely to resolve a disagreement.
4. Record the command, platform, input revision, tolerance rationale, observed error, limitations and PR link in the evidence table. Update the coverage and validation docs with changed behaviour. Only mark an item complete after review and merge.

## Baseline and gaps

| Existing work to reuse | Gap to close |
| --- | --- |
| [Frame and staging code](../src/Motus.Construction/Structures) includes 3D linear beams, springs, releases, staged loads, multi-grip equilibrium, linear buckling and an optional drift correction. | Establish a validity envelope per formulation. The drift correction holds axial forces fixed and does not update contact geometry or grip sharing. |
| [PyNite fixtures](../tests/fixtures/structures/reference_cases.json) cover cantilever, L-frame, portal, dual grip, release, spring support and stages. [SciPy cases](structures/validation.md) cover 24 planar combinations. | Map what is compared, including support reactions and signs. A numerical comparison does not establish physical joint stiffness or grip capacity. |
| [Verification](../src/Motus.Construction/Structures/Design/Verification.cs) checks configured elastic criteria. There are three manufacturer I/H profiles and parametric sections. | Section properties, yield strength, connection capacity and code resistance are different inputs. Eurocode resistance remains unsupported. |
| [AssemblyPlanner](../src/Motus.Construction/AssemblyPlanner.cs) searches bamboo sequences and can screen structural states. [Optimisation](structural-analysis.md#multi-objective-assembly-optimisation) ranks confirmed paths for a fixed design. Section studies vary designs for fixed cases. | Regenerate handling geometry, contacts, loads and paths when a design changes. Recheck the *physical* displaced geometry before accepting a candidate. |
| Existing collision replay, optional rigid segment checks and structural sampling answer different questions. | A rigid-path certificate does not cover moving obstacles or a deforming support. Display the coverage of each result separately. |

Follow [ADR 0003](adr/0003-deformation-aware-assembly.md), [ADR 0004](adr/0004-deformation-aware-assembly-core.md) and [ADR 0005](adr/0005-structural-design-boundaries.md). Keep Core responsible for states, units and trajectories, Geometry for transforms, kinematics and collision, and Presets for robot data. Viewers and Grasshopper consume solved fields.

## Architecture and migration

The agreed long-term names are **Motus.Structures** and **Motus.Assembly**. Today both capabilities ship in [Motus.Construction](../src/Motus.Construction/Motus.Construction.csproj). Establish the boundary inside that project first. Preserve its public namespaces and package identity under ADR 0005 while measuring whether separate binaries benefit consumers.

| Target | Owns | Boundary test |
| --- | --- | --- |
| `Motus.Structures` | Material and section data, frame analysis, supports, connections, load history, stability, verification and section studies for prescribed loads | Analyse a steel frame from explicit loads and supports without loading a robot, bamboo cell or sequence planner. |
| `Motus.Assembly` | Task ordering, construction events, ownership, grasp and support changes, robot motion, replay and sequence optimisation | Plan and replay rigid assembly with structural checks disabled and no structural solver initialisation. |

**Interaction** belongs at the boundary. Assembly converts robot postures and construction events into loads, restraints and active members. Structures returns reactions, displacements and check results. Assembly updates physical geometry, rechecks motion and decides whether to replan. Structures must never call back into the sequence planner. Joint design and path optimisation belongs with this orchestration. Keep section-only optimisation in Structures.

### Migration checklist

- [ ] **Map dependencies alongside S10.1.** Inventory public types, project and package references, embedded resources, serialised names and consumers in the viewer and Grasshopper. Identify robot dependencies inside the current Structures folder before moving files.
- [ ] **Separate responsibilities in place.** Use Assembly and Structures folders plus internal namespaces for new code. Keep robot-specific adapters on the assembly side. Move existing code incrementally with boundary tests. Avoid parallel models or speculative projects.
- [ ] **Decide on extraction after both boundary tests pass.** Record a successor ADR with measured dependency or independent distribution benefits, upgrade costs and the proposed dependency graph. If separate binaries add no practical benefit, retain the two logical modules in one package. This decision does not block the first coupled demonstration.
- [ ] **If extracting, preserve consumers.** Keep structural integration optional for rigid plans. Verify package dependencies as well as runtime behaviour. Document the mapping from existing public types, support old callers through a compatibility package or adapters, and explicitly version breaking namespace changes. Type forwarding alone cannot rename a public type.
- [ ] **Prove compatibility before retiring the old package.** Build a consumer against the previous package and test it against the proposed upgrade. Exercise both NuGet and project-reference builds, legacy plan loading, the embedded Warren plan, Grasshopper and all viewer routes. Require unchanged engineering results and default replay. Publish migration and rollback instructions before removing any compatibility layer.

## First integrated milestone

**Prove that deformation can change the plan.** Begin with a small deterministic fixture before the Warren truss. A full catalogue, nonlinear solver and dynamic simulation are separate work streams. The first experiment is limited to declared linear, small-displacement, quasi-static assumptions with known supports, loads and grip capacities.

- [ ] **S10.1 — Evidence inventory.** In [validation.md](structures/validation.md), map each reference case to the degrees of freedom, load types, quantities actually asserted, units, tolerance and omitted effects. Reproduce the committed results. Explain differences between reference and Motus idealisations, especially the stiff-link grip approximation. Open a failing regression for each unexplained discrepancy.
- [ ] **S10.2 — Displacement oracle.** Add a closed-form beam case with an interior maximum and a rigid translation case. Verify absolute translation, member chord deviation, rotation and governing location independently. Rotate the model and loads together. Check invariant magnitudes and transformed reactions. Include a mechanism that must fail explicitly.
- [ ] **S13.1 + S16.1 — State and loads.** Use a fixed support, a known robot mass, an eccentric payload and a defined attachment. Record external forces and moments about a common origin, grip reactions and residuals. Transfer the payload between support and grip without counting gravity twice or losing it.
- [ ] **S17.1 — Clearance counterexample.** Use two parallel faces with known relative normal motion. Synthetic fixture values of 15 mm nominal gap, 12 mm closure and 5 mm required clearance give 3 mm remaining and a failed check. Verify the fixture is within its model assumptions. Repeat with zero load, reversed displacement and equal rigid translation of both faces. Compare exact geometric distance with the independent result. Never subtract a scalar maximum displacement from every clearance.
- [ ] **S17.2 — Planner response.** Reject the original path, find a deterministic alternative or report bounded search exhaustion, then replay from fresh state. Include a case with no acceptable candidate. Record the first failed stage, time, bodies, measured gap and limit. Changing visual amplification must leave all verdicts identical.
- [ ] **S19.1 + S25.1 — Warren replay.** Repeat with a supported bamboo build including a clamp swap, placement and release. Compare nominal and coupled results, report the critical intermediate state and preserve the default shipped plan. Show the same sample and units in the report and viewer.
- [ ] **S20.1 — Independent transfer case.** Use an externally supported UR10e handling a steel member. Model robot base reactions separately from the loads actually transmitted into the assembly. Compare two section orientations and regenerate the grasp, path and collision geometry for each. The web demo alone cannot verify this.

These slices establish a working loop. They do not close every phase below.

## Calculation and acceptance contract

For each candidate, consider the initial state, approaches, every change of support or ownership, pre- and post-event equilibrium, motion intervals, temporary connections, fastening, release and the final structure. An acceptable final structure cannot compensate for a failed intermediate state.

1. Freeze the design, active topology, reference geometry, support conditions, load case, time, robot state and allowed contact pairs for the trial. Carry forward construction history exactly once. Discard trial state on rejection.
2. Derive link and payload loads from the actual pose and mass properties. Resolve relative frames at the active grips. Report missing mass, stiffness or capacity separately from an explicitly specified zero.
3. Solve equilibrium, update physical member and attachment frames, recompute robot base, reach, reactions and any constrained joint solution. Update displacements relative to the reference state, never by adding the same deflection repeatedly. At fixed joint coordinates evaluate the resulting tool error. For a fixed world target re-solve IK and recheck joint limits and branch continuity.
4. Iterate until scaled force, moment, translation, rotation and contact compatibility residuals all meet recorded tolerances. Define absolute floors, maximum iterations and handling of oscillation, singularity, invalid numbers and loss of contact before testing. A converged geometric iteration does not establish that the underlying structural theory is applicable.
5. Apply required structural, stability, attachment, effort, reach, tracking and collision checks to the same converged state. Use section geometry, physical deformation and current workpiece ownership. Limit contact exemptions to named bodies and events. Use conservative broad-phase rejection and exact narrow-phase checks. Bound curved-member discretisation error or report the clearance as unresolved.
6. Refine near events, low clearance and rapidly varying response. Record sample spacing and unchecked intervals. Report **sampled** unless a conservative bound covers robot and structure motion throughout each interval. If continuous evidence is requested but unavailable, return an unsupported or unresolved result.
7. Replay a selected candidate with fresh state, bypassing search shortcuts. Persist the input fingerprint, solver settings, section sources, governing sample, utilisation components and failure diagnostics. Cross-check playback against the solved matrices.

### Limits and status

- Use SI internally. Always report maximum absolute translation in metres, its position, stage, case and time. Apply the configured project threshold through the appropriate API (`MaxDeflectionM` in assembly stability or `MaxTranslationM` in design verification). Keep the chord-relative limit `L / SpanDivisor` independent. A rigidly displaced straight member can have zero chord deviation and excessive travel.
- Preserve `Passed`, `Failed`, `Unsupported`, `InsufficientData` and `NumericalFailure`. Only explicit passes satisfy required checks. Keep disabled criteria visible as omitted. A missing required limit must not produce a pass. Report the first failure and worst result separately. Neither `CollisionFree` nor `PeakUtilisation` alone establishes feasibility.
- Distinguish a rejected candidate, incomplete input, numerical failure, unsupported behaviour and exhausted search. No solution found within a budget is not proof of impossibility.
- Changes to sections, roll, topology, loads, contacts, grip, supports, task order, solver settings or criteria invalidate affected results. Reuse a factor only for identical stiffness and constraints. Test warm versus cold evaluation and rollback. Avoid concurrent use of process-wide bamboo planning state.

## Work packages and completion tests

Dependencies below apply to the capability under test. Early prototypes can use explicitly restricted inputs. Each acceptance test needs a passing case, a failing or unsupported case and reproducible evidence.

### A. Mechanics and design data

| ID | Depends on | Deliverable and exit test |
| --- | --- | --- |
| S10 Numerical verification | Existing references | Audit local axes, assembly, constraints, reactions, distributed and point loads, torsion, biaxial bending, releases, moving loads and construction history. Compare analytical, independent FE and dense/sparse results. Publish refinement, conditioning and equilibrium residuals for beams, a spatial frame, a truss and a slender column. |
| S11 Materials and sections | S10 unit and axis conventions | Start with IPE and HE, then IPN, channels, angles, RHS/SHS/CHS, solid and custom sections. Separate geometry, grade and measured properties for steel, aluminium, timber and bamboo. Verify mass, centroid, principal axes, inertia, moduli, shear areas, torsion, warping and shear centre where applicable. Round-trip units and verify rotated asymmetric sections and physical solids. |
| S12 Design checks | S10, S11 and relevant S13–S14 capabilities | Start with a declared steel scope under EN 1990, 1991 and 1993. Pin edition, jurisdiction, National Annex, combinations and temporary situations. Check SLS and ULS separately, classification, interaction, buckling and connections. Reproduce independently reviewed worked examples and unsupported cases per clause. Track timber and aluminium separately under EN 1995 and 1999. |

For S11–S12 retain original values, unit conversions, document revision, table or clause, licence and reviewer. Use an official source where available. Otherwise require at least three independent sources for numerical data, identify common upstream tables and quarantine disagreements. Secondary sources cannot establish normative requirements. Never infer grades from elasticity, adopt universal displacement limits or redistribute restricted standards text.

### B. Connections, stability and dynamics

| ID | Depends on | Deliverable and exit test |
| --- | --- | --- |
| S13 Connections | S10 | Extend releases and springs to eccentric, semi-rigid, partially fastened and removable supports. Verify rigid and pinned limits, transmitted moments, connection activation and release without spurious forces. Distinguish stress-free installation from forced fit. |
| S14 Nonlinear response | S10, S13 | Verify geometric stiffness and global and local second-order effects before imperfections, corotational members, large rotations and material or connection nonlinearity. Compare equilibrium paths and critical loads with independent solutions. Detect divergence and unstable branches. Do not interpret linear eigenvalues as resistance. |
| S15 Dynamics | S10, S13, S16 mass model | Validate mass matrices, natural frequencies and mode shapes first. Add acceleration, braking, moving loads, damping and transient response with time-step convergence and energy checks. State when quasi-static screening is inadequate. |

### C. Robot–structure interaction

| ID | Depends on | Deliverable and exit test |
| --- | --- | --- |
| S16 Robot loading | S10 and defined supports | Extend existing URDF inertials and multi-grip sharing. Check distributed mass, offsets, payload ownership, joint effort, support reactions and eccentric moments for a pose sweep. Demonstrate total force and moment balance at handoff. |
| S17 Coupled planning | S10, S13.1, S16.1, verified section geometry | Implement the loop above. Demonstrate a nominal pass becoming a physical clearance failure, a successful alternative, an unresolved iteration and a budget-limited rejection. Require S14 or S15 wherever the simpler assumptions fail. |
| S18 Grip mechanics | S13, S16, S17 and measured data | Model normal force, friction, slip, local crushing, torsion, compliance and load sharing. Include variable bamboo wall thickness and diameter. Compare with independent grip tests. Reject an otherwise reachable grasp when capacity is exceeded. |

### D. Construction planning

| ID | Depends on | Deliverable and exit test |
| --- | --- | --- |
| S19 State transitions | S13, S16, S17 | Track stored, gripped, transported, positioned, temporarily connected, fastened, released and verified states. Support intermediate shared ownership. Verify rollback, support removal, failed fastening and deterministic replay at event boundaries. |
| S20 General sequencing | S19, relevant S11 and S18 checks | Transfer the Warren case to steel, then timber, space frames, reciprocal and modular assemblies. Search access, insertion, dependencies, temporary support and regrasp choices. Include a feasible final frame with an infeasible erection order. |
| S21 Multi-robot coordination | S18–S20 | Extend aerial and industrial handoff to simultaneous support, cooperative lift and shared payloads. Validate timing, relative poses, reaction transfer and inter-robot collision at and between ownership changes. |

### E. Optimisation and performance

| ID | Depends on | Deliverable and exit test |
| --- | --- | --- |
| S22 Structural choices | S10–S13, S17 | Expand discrete sizing to material, roll, support, connection and topology alternatives. Rebuild mass, grasp surfaces, collision solids and loads. Match exhaustive enumeration on a small benchmark. |
| S23 Joint optimisation | S20, S22 and applicable S21 | Compare design, order and path together. Normalise mass, time, energy, deformation and embodied carbon against recorded references. Keep mandatory checks hard. Report Pareto alternatives, missing objective data and search budgets. Reproduce scores and dominance from exported results. |
| S24 Scaling | Profile from S10 onward | Benchmark sparse ordering, incremental updates, factor reuse, bounded caching, parallel independent studies and adaptive checks. Publish runtime and peak memory by model size. Require identical verdicts, deterministic tie-breaking and bounded numerical differences against the reference path. |

### F. Evidence and release

| ID | Depends on | Deliverable and exit test |
| --- | --- | --- |
| S25 Visualisation | Begin with S10, add S17 and S19 fields | Show original, physical and amplified geometry, displacement, forces, moments, stress, utilisation, reactions, stability modes and clearance. Select governing stage, member and robot posture. Compare numerical overlays with exported fields. Magnification must never affect analysis or collision. |
| S26 Physical validation | Design tests alongside S10, S13, S16 and S18 | Progress from beam to connected frame, mounted robot, bamboo grip and instrumented assembly. Define sensors, repeatability, uncertainty and tolerances before measurement. Separate calibration from held-out validation. Publish residuals and limits of applicability. |
| S27 Supported scope | Evidence for every claimed capability | Publish solver and material coverage, versioned data, reproducible reports, independent engineering review, failure diagnostics, performance and compatibility results. Require ADR, METHODS and tests before changing supported status. Keep unverified capabilities experimental. |

## Verification and handoff

From the repository root, follow the [build instructions](../AGENTS.md#build-and-test) first. Run focused tests during development, then the full suite before merge.

```bash
dotnet test tests/Motus.Core.Tests/Motus.Core.Tests.csproj -c Release --filter "FullyQualifiedName~StructuralReferenceTests|FullyQualifiedName~LinearFrameReferenceTests|FullyQualifiedName~StructuralDomainTests|FullyQualifiedName~FrameConnectionTests|FullyQualifiedName~FrameBucklingTests|FullyQualifiedName~MultiGripTests"
dotnet test Motus.NET.slnx -c Release --no-build
```

See the [planar generator](../scripts/structures/reference_beam.py) and [PyNite generator](../tools/structures/pynite_reference.py). Regenerate references in an isolated checkout, compare against committed fixtures and review changes independently. Preserve Linux x64 shipped-plan equality and cross-platform replay tests. Report skipped tests explicitly.

| Work item | Evidence and scope | Remaining decision |
| --- | --- | --- |
| Baseline S10 | [Planar reference tests](../tests/Motus.Core.Tests/StructuralReferenceTests.cs), [PyNite comparisons](../tests/Motus.Core.Tests/LinearFrameReferenceTests.cs), [domain tests](../tests/Motus.Core.Tests/StructuralDomainTests.cs) | The rows below record branch-specific runs. Reproduce after integration. |
| S10.1 and dependency inventory | [PR #96](https://github.com/lasaths/Motus.NET/pull/96) · [Ubuntu evidence run at 6149ad3](https://github.com/lasaths/Motus.NET/actions/runs/50608565383/job/156159470258) | 49 snapshot rows reproduced exactly at stored precision. 25 focused .NET tests passed. Peak scaled spatial error 7.41 × 10⁻⁵ at dualgrip B against 10⁻⁴. Review and merge pending. |
| S10.2 | [PR #97](https://github.com/lasaths/Motus.NET/pull/97) · [Ubuntu at 25ab9fc](https://github.com/lasaths/Motus.NET/actions/runs/50610357780/job/156165102352) | Analytical peak 0.80190227 mm at x/L = 0.449243. Bound error ≤ 3.62 × 10⁻¹³ m and sampled location error ≤ 1.07 × 10⁻⁵ of span, below 2 × 10⁻¹¹ m and 10⁻⁴ respectively. No general location tolerance is implied. |
| S13.1 and S16.1 | [PR #98](https://github.com/lasaths/Motus.NET/pull/98) · [Ubuntu at a5d8e9a](https://github.com/lasaths/Motus.NET/actions/runs/50610535940/job/156165681119) | Prescribed load split in five states including both endpoints. Residuals below 10⁻⁶ N and 10⁻⁶ N·m per component. Contact-driven load sharing remains open. |
| S17.1 and S17.2 | [PR #99](https://github.com/lasaths/Motus.NET/pull/99) · [Ubuntu at dbc5977](https://github.com/lasaths/Motus.NET/actions/runs/50610608861/job/156165919936) | Nominal 15 mm. Loaded 3 mm at 0.6 s against 5 mm. Retraction and replay pass including 100× graphics. Both budget and candidate exhaustion tested. Sampled XY fixture only. |
| S19.1 and S25.1 | [PR #101](https://github.com/lasaths/Motus.NET/pull/101) · [Ubuntu at 52694c2](https://github.com/lasaths/Motus.NET/actions/runs/50611892283/job/156169887762) | 78 tests passed. Seven placement fields and unchanged shipped task order. The standalone HTML report and JSON use the same solved samples. See S25.2 for the nominal viewer binding; see #111–112 for the solved overlay. |
| S20.1 | [PR #102](https://github.com/lasaths/Motus.NET/pull/102) · [Ubuntu at 8b5c7cc](https://github.com/lasaths/Motus.NET/actions/runs/50643910397) | 37 focused tests plus the steel and original block cycles. 383 steel plan points, 536 exported samples, 281 moving grip checks and 60 jaw-opening checks. The wider grasp fails the opening screen. Additional [seating evidence at 9e506c1](https://github.com/lasaths/Motus.NET/actions/runs/50644257939/job/156271160760): five tests passed; worst seated corner error 1.45 × 10⁻¹⁰ m over the sampled cycle. Conservative envelope check; full contact physics remains open. |
| S25.2 | [PR #110](https://github.com/lasaths/Motus.NET/pull/110) · [Ubuntu at 5fa30cc](https://github.com/lasaths/Motus.NET/actions/runs/50648367563) | Replay uses inverse smoothstep and the exact 0/1/2 load state. Seven previously logged peaks match the embedded plan's key, clamp and held flag; maximum independently recalculated joint interpolation error 9.19 × 10⁻¹⁴ degrees. 86/86 focused .NET tests passed at 5fa30cc, including a match against the shipped motion. The viewer compile error was corrected and its [build passed at f18d70e](https://github.com/lasaths/Motus.NET/actions/runs/50649000831/job/156286023391). Follow-up viewer evidence is recorded below. |
| S25.3–4 | [#111](https://github.com/lasaths/Motus.NET/pull/111) and [#112](https://github.com/lasaths/Motus.NET/pull/112) | Solved centrelines and Chrome seek check for historical playback. Keep display amplification separate from analysis. |
| S11 catalogue | [#104](https://github.com/lasaths/Motus.NET/pull/104), [#108](https://github.com/lasaths/Motus.NET/pull/108), [#109](https://github.com/lasaths/Motus.NET/pull/109) merged to master | HE 100 A/B, IPE 120, HE 120 A/B and IPN 120/140/160. Wider catalogue and design checks remain open. |
| Robot mass | [#113](https://github.com/lasaths/Motus.NET/pull/113) | Assumed 15 kg excluding the cane. Keep historical 1 kg replay tests explicit. |
| S14.1–3 | [#114](https://github.com/lasaths/Motus.NET/pull/114), [#115](https://github.com/lasaths/Motus.NET/pull/115), [#116](https://github.com/lasaths/Motus.NET/pull/116) | At MD key 85, fixed-wrench C# peak 35.039 mm and moving gravity 34.453 mm. Single posture with linear installation history. Full nonlinear path remains open. |
| S13 connectors | [#117](https://github.com/lasaths/Motus.NET/pull/117) | Unstaged linear sensitivity from 34.586 to 35.541 mm with illustrative bending and slip springs. Calibration remains open. |
| S13 supports | [#118](https://github.com/lasaths/Motus.NET/pull/118) and [#119](https://github.com/lasaths/Motus.NET/pull/119) | Prop installation, forced fit, tightening, release and staged force retention. [Sampled Warren comparison](structural-todos.md) with three braces. Minimum count, stiffness, reactions and earlier release remain open. |

### Review order

Review #96 before #97. The Warren branch proceeds through #98, #99, #101, then #110 through #119 in sequence.
The steel branch #102 starts from #97. Preserve both sets of workflow filters
when combining the branches. Verify the target branch and full platform CI
after each integration. The focused runs exercise overlapping subsets.
Do not sum their test counts. Record the reviewer and final commit before
checking the boxes above.

### Warren reproduction

Use the Linux commands in validation.md on the corresponding branch.
Set `MOTUS_EVIDENCE_DIRECTORY` to an empty output directory and select
`FullyQualifiedName~BuildSearch_WithStabilityCheck`. Reopen warren-peaks.html
and compare the selected placement with warren-peaks.json. JSON values are in
metres. The rendered labels show mm. The dashed line marks undeformed geometry.
Display amplification is 100×. PlaybackFraction uses the final normalised
timeline, including pauses. It has no time unit.

For the historical **1 kg** replay the governing sample is the MD carry at key 90, segment fraction 0.36981132,
playback 0.656046662 in the original #101 artifact. #110 corrects the
smoothstep timeline mapping to approximately 0.656649625 without changing the
linear structural segment fraction or displacement. AM supports the robot. The active frame under self-weight
alone peaks at 0.09697 mm. The coupled peak is 2.35424 mm against a 5 mm test
limit. These maxima may occur at different points. Never use their difference
as relative collision displacement. A placement identifies the activity, not
the member that displaced most. At load transitions several states can share a
playback coordinate. Preserve payload and clamp metadata alongside the time.
The replay does not establish physical support compliance or continuous clearance.

### Steel transfer reproduction

Run the Linux workflow on #102, or use the pinned Python dependencies in
`.github/workflows/steel-transfer.yml` and the reference-test filter
`FullyQualifiedName~SteelTransferStructuralReferenceTests`. Run
`python3 scripts/viewer-cad.py --steel-reference --reactions steel-reactions.csv`.
The original block cycle is a separate regression. The steel mode uses a
temporary output directory so it cannot overwrite the viewer cycle.

The 600 mm IPE 100 weighs 47.591253 N in this model. Its catalogue area and
steel density give 8.0855 kg/m. The ideal pedestal carries 372.341493 N with
the payload and 324.750240 N without it. The arm is externally supported.
Only payload weight transfers to the destination. The installed cantilever
is a separate boundary condition. Rolling the section by a quarter turn
changes its calculated tip translation from 0.00358 to 0.03848 mm.
The 83 mm opening command leaves 28 mm total envelope clearance in the first
orientation and a 17 mm shortfall in the second. Reject the wider top grasp
before trajectory generation. These dimensions describe a bounding box,
not flange contact or a verified grasp.

The motion experiment uses the pinned robot bundle, six arm collision meshes,
a gripper box and the CAD finger separation. It explicitly allows the attached
part to touch the two stations. The 55 mm travel check applies during lift,
transfer and lowering. During stationary jaw opening the destination supports
the member while Motus retains logical attachment until detach. Check the
forward-kinematic centre against the intended destination within 1 mm.
This tolerance is an experimental input. It does not specify installation fit.

The demonstration mass URDF and CAD bundle use different bases and TCPs.
Premultiply the inertial model by a half turn about global Z. Postmultiply
its tool transform by a negative quarter turn about local X. Verify every
mass-bearing link and the corrected TCP against the CAD matrices at every
sample. Match drivers by joint name. Express the carried centre through the
corrected tool offset. The observed maximum matrix component discrepancy
was 7.84 × 10⁻¹⁰ rounded up, below the 10⁻⁷ numerical alignment threshold.

The reaction audit sums the arm link weights about the world origin using
the CAD poses, then compares this result with the fixed-base Motus solve.
The peak pedestal moment was 109.09506 N·m. The largest component discrepancy
was below 6.44 × 10⁻⁹ N·m. The checks allow 10⁻⁵ N·m and 10⁻⁷ N, to accommodate
rounded joint origins while detecting load duplication and sign errors.
The CSV reports SI values. Source and destination reactions follow a prescribed
ownership rule. They are not contact-solver predictions.

### Integrated in 2.7.0

The `2.7.0` integration branch brings together the merged S11 steel section catalogue (`#104`, `#108`, `#109`: IPE 100/120, HE 100/120 A/B, IPN 120/140/160), the Warren structural stack `#96`–`#120` (15 kg assumed robot mass demand, corotational cross-checks, elastic connector sensitivity, staged temporary bracing, temporary support optimisation with 8-subset/stiffness/reaction/unilateral/early-release screening, preserved `StagedFrame` prop-release history, explicit global equilibrium verification, opt-in public consumer API, and the `AT1` `50.027 MPa` stress flag), `#102` (S20.1 UR10e steel transfer gravity separation), and the S25 temporary-support viewer overlay in `Motus.Viewer`.

### Next experiments

With [Warren support optimisation](structural-todos.md) completed in `#120`, the following independent tasks remain open:

1. Review the #102 sampled seating and orientation tests, including the rotated
   counterexample with unchanged centre. The conservative station envelope
   check rejects unresolved contacts outside the declared intervals; exact
   flange contact and continuous clearance remain open.
2. Replace the massless tool approximation with measured gripper, adapter and
   finger data. Verify friction, grip capacity, payload offsets and dynamic
   effects before drawing conclusions about physical handling.
3. Exercise an alternative approach for the wider roll only with suitable grip
   geometry. Carry all section and pose changes through collision and load checks.
4. For the historical viewer, preserve the #111–112 browser checks when extending the overlay to a new load case.

**Release policy.** Report progress by demonstrated capability. The original proposed 2.1–3.0 labels overlap existing product work and are not reserved. Assign release numbers through the main roadmap only after evidence review. A passing simulation does not establish regulatory compliance, physical safety or permission to operate hardware.
