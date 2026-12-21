# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [2.7.0] - 2026-12-21

Structural planning remains experimental and opt-in. The checks support planning and preview only. They do not certify code compliance, hardware capacity or continuous collision clearance. Folds the untagged `2.6.0` work with the full `2.7.0` structural, collision-preview, branding and viewer additions.

### Added

- **Temporary support optimisation, staged bracing and public consumer API (`#96`–`#120`):** Opt-in temporary joint bracing, elastic prop installation and release with retained rest positions, preserved `StagedFrame` prop-release history across stage rebuilds, explicit common-origin global force and moment equilibrium checks, 8-subset/stiffness/reaction/unilateral/early-release screening (`TemporarySupportOptimiser`), corotational beam cross-checks, elastic connector sensitivity, and a minimal opt-in public API (`TemporarySpring`, signed reactions, and staged release) with default unbraced nominal behaviour unchanged.
- **S25 temporary-support viewer overlay:** Interactive prop markers, braced vs released comparison, release timeline ticks, uplift/limit pills, and per-prop reaction drill-down in `Motus.Viewer` (`BambooTrussViewer`), keeping `.grip-states`, `.disp-pill`, and `.support-pill` clear of one another.
- **Steel section catalogue and S20.1 steel transfer reference (`#102`, `#104`, `#108`, `#109`):** Verified IPE 100/120, HE 100/120 A/B, and IPN 120/140/160 section data, plus separated UR10e pedestal vs installed steel gravity transfer reference tests and seating checks.
- **Assembly optimisation and sparse structural solver (folded from untagged `2.6.0`):** Compare replay-verified bamboo assembly plans by estimated duration, stress utilisation, displacement and estimated energy; minimum-mass feasible design selection with member roll, global/chord-relative displacement limits, and SVG deformation plots; optional sparse static factorisation and parallel load cases/design studies.
- **Motus.Core 05B branding (`#100`):** Embedded 05B geometric package icon, dedicated `Motus.Core` package README quick start, and centered repository README badge.
- **Structural roadmap and documentation (`#95`):** Added [structural development roadmap](docs/structural-development-roadmap.md) and [structural TODOs](docs/structural-todos.md), plus [analysis methods](https://github.com/lasaths/Motus.NET/blob/v2.7.0/docs/structural-analysis.md), [engineering API](https://github.com/lasaths/Motus.NET/blob/v2.7.0/docs/structures/README.md) and [limitations](https://github.com/lasaths/Motus.NET/blob/v2.7.0/docs/structures/limitations.md).

### Fixed

- **Consistent collision checks, motion edits and rendered poses (`#94`):** Check carried bodies against robot links and each other even after pickup empties the scene, add `AttachTimeSpan.IsHeldAt`, validate replay frames against articulated Robotiq CAD, invalidate stale viewer task plans, separate manual and support jaws, and dispose Bamboo renderers cleanly.
- Account for physical cane lengths, temporary supports, carried loads, clamp reactions and installation mismatch during structural confirmation; improve mixed-load buckling checks, amplified drift reporting, multi-grip compatibility and force transfer at displaced attachments.

### Performance

- `StructureMountedRobot.EvaluateGrips` caches the grip compliance (6n unit solves for n grips) for each stiffness factor and grip set. Repeated queries with the same grips, for example along a path or in a planner, now solve it once. Stage views of a `StagedFrame` share the cache. Results do not change. (ADR 0004, open item)

## [2.5.0] - 2026-12-16

Structural analysis remains experimental and opt-in. Deformed member capsules provide sampled screening only. Published native libraries are stubs with managed fallbacks.

### Behaviour changes

- Default planning does not change from 2.4.0. The structural checks apply only when you add `StructuralFeasibilityChecker` or call `StructureTrajectoryValidator`.
- When you use the structural checks, a link without a mass value blocks acceptance. Give an explicit zero mass for a massless link.
- If you upgrade from 2.3.0 or earlier: the 2.4.0 planning rules stay in force. Planners return no path when a result is approximate, partial or not validated. Code that used a partial path must handle a failed result.

### Added

- Experimental deformation-aware structure query (ADR 0003), off by default. `PreparedFrame` is a linear elastic 3D Euler–Bernoulli frame with per-member sections, a configurable gravity vector, supports for each DOF, consistent self-weight, reactions and a deformed member frame at any member parameter. It factorises the stiffness once and reuses the factor for each new load case. `StructureMountedRobot.Evaluate` applies the robot gravity force and centre-of-mass moment at one rigid attachment and returns the deformed attachment frame, the robot base and the link frames. Masses come from the user; a link without a mass gives a diagnostic.
- Test-only reference script `tools/structures/pynite_reference.py` and its results in `tests/fixtures/structures`.
- `UrdfRobotLoader` reads `<inertial>` (mass, centre of mass, inertia) into `KinematicLink.Inertial`. `LinkMass.FromTree` gives the masses for the structure query. A negative mass throws. A link without a mass value has no inertial data. (ADR 0004)
- `StructureMountedRobot.EvaluateGrips`: a robot on several grips (rigid, spring or released DOFs). The grip wrenches conserve the total wrench and share an indeterminate load by stiffness. Grips that do not close the loop give `IncompatibleAttachment`.
- Member end connections (`FrameEndConnection`: released, spring or rigid for each local DOF), support springs (`FrameSupport.Springs`), member end forces and a stress indicator with `CouplingOptions.MaxStressPa`.
- `StagedFrame`: a structural state for each assembly stage, in accumulate mode (new members go in stress-free) or reconstruct mode. `Stage(k)` gives a frame view for the robot queries of that stage.
- `StructureTrajectoryValidator`: a sampled check of a joint path on the deformed structure (limits, utilisation, TCP drift, optional reach and collision hooks).
- `StructuralFeasibilityChecker`: an opt-in `ICollisionChecker` decorator that adds the structure check to the planners and the trajectory validator.
- `PreparedFrame.LinearBuckling`: a linear buckling load factor estimate for screening.

### Changed

- The displacement field inside a frame element now includes the clamped response to the loads in that element. Deformed frames between element nodes are exact for Euler–Bernoulli beams. Values at element nodes do not change.

### Fixed

- `BambooFrameStability.Check` with `ElementsPerMember = 1` now applies the robot load at the member end nodes. Before, the robot load case was dropped without a message.
- Preserved the three-argument `KinematicLink` constructor used by consumers compiled against 2.4.0. URDF editing retains the inertial origin, orientation and inertia tensor.
- Structural checks reject invalid inputs and report missing link masses. Supply explicit zero masses for massless links. Incomplete mass data blocks acceptance by default.
- Staged members now start at displaced joints. Displacement limits include bounds on motion inside elements.
- Native library start-up: concurrent callers now wait until the preload completes. Before, a caller could see the native library as missing during the first load.

## [2.4.0] - 2026-12-14

### Fixed

- Preview sampling uses the stored joint coordinates. It no longer wraps prismatic positions or bounded rotary moves at a full turn. Invalid inputs are rejected. (#67)
- Trajectory validation rejects malformed timing and joint data, checks self-collision even with an empty environment, and uses recorded base poses where the collision checker supports them. Unsupported base motion fails validation. These are not continuous swept-volume guarantees. (#68, #72)
- Mixed sphere–mesh checks now detect attached payload contact after translating the robot base. (#69)
- Collision checks reject edges they cannot sample within the safe step budget and preserve mapped robot coordinates. Managed RRT-Connect and its simplifier reject unverified joins and shortcuts. (#71, #75, #78, #79)
- Numerical IK checks the true angular residual and evaluates joint limits before accepting a solution. (#73)
- Native planning keeps OMPL validity callback data alive through a solve and retains independent start, goal and path states for grouped robots. These changes apply to full native builds; the default NuGet release still ships native stubs. (#80, #81)
- Native planning rejects approximate and over-capacity routes instead of returning a partial path. Grouped sphere checks run in full robot joint order. Managed RRT-Connect verifies that fixed-base shortcuts respect TCP constraints. (#82)

### Performance

- Reduced temporary allocations in managed triangle overlap, rigid transforms, and sphere–mesh and sphere–box checks. (#63–#66)
- Reused forward-kinematics scratch space for imported-mesh collision checks, scanned triangles directly for single-sphere contacts, and improved nearest-neighbour scans on larger six-axis RRT trees. (#74, #76, #77)

### Test coverage and documentation

- Added a robot test matrix and regressions for every bundled preset. (#70)
- Documented AI assistance and what maintainers verify. Motus remains a planning, preview and export tool, not a live robot controller. (#60)

## [2.3.0] - 2026-11-25

### Binary compatibility

2.3.0 is a stable release. Motus.NET 2.3.0 and Motus.Grasshopper 2.3.0 ship in lockstep. Source code that compiles against 2.2.0 compiles against 2.3.0 with no change. But some public signatures have a new optional parameter, and one default behaviour changes. Thus you must compile again each assembly that you compiled against 2.2.0. If you do not, the old assembly can stop with a `MissingMethodException`.

- `BambooTrussLayout.MemberDef`: the constructor and `Deconstruct` have a new last parameter, `FeedIndex` (`int`, default 0).
- `BambooTrussLayout.StructureMember`: the constructor and `Deconstruct` have a new last parameter, `Feed` (`FeedSpot?`, default null).
- `BambooTrussPlanner.LandingCandidates(MemberDef member, bool includeStock = true)`: new optional parameter.
- `UrdfCollisionLoader.LoadTree(XElement robotRoot, KinematicTree tree, string urdfDirectory, string? tipLinkForTool = null, UrdfMeshSource source = UrdfMeshSource.Collision)`: new optional parameter `source`.
- `TreeFkCollisionChecker(RobotModel robot, KinematicTree tree, SerialJointChain? tipChain = null, IReadOnlyList<string>? planJointNames = null, IReadOnlyList<double>? treeDriverHome = null, IReadOnlyList<AttachedBody>? attached = null, TreeSelfCollision? selfCollision = null)`: new optional parameter `selfCollision`.
- **Behaviour change:** tree self-collision is on by default. `CollisionCheckerFactory` (and thus the planners and the session cache) checks each tree link against the other tree links. Some plans for tree robots can change, or fail where they found a path before. To turn it off, give a `TreeFkCollisionChecker` with `selfCollision: null` as `PlanningOptions.CollisionChecker`.

### Added

- Dark studio renderer for the shipped Warren truss plan (`tools/studio/`): an adapter from `BambooTrussDefaultPlan.json`, Clean and Annotated 3-pane videos, and a storyboard. Look: background `#111214`, locked jaws Signal Vermilion `#E64A19`, open jaws graphite, matte bamboo. See `tools/studio/README.md` and `docs/media/warren_truss_dark_storyboard.png`.
- Opt-in box prefilter for pose collision checks (`RobotMeshCollisionChecker.BoxPrefilter`, default off; tower harness `BOXPRE=1`). Before the exact test of a robot part against a scene mesh (or a mesh part against a box), the checker compares the two oriented bounding boxes. If they are apart by more than 1 µm, the pair is clear and the exact test is not run. If not, the exact test decides. The prefilter never reports a collision, so every verdict and every plan stays the same. The clearance margin is already in the grown obstacles, so the prefilter works for each `ClearanceMarginM`.
- `SegmentCertifier` and `ICertifiableSegment` in Motus.Core: a generic certifier for the clearance between two samples (bisection, chain motion bound, growth quantum). `BambooSegmentCertifier` is now a thin adapter. Its public API does not change.
- Rigidity rule for grid shells that are not planar (`BambooStructureGraph.IsPlanar`). A planar structure uses the 2D triangle rule, as before (Warren does not change). A spatial structure uses first-order rigidity.
- Anchor-to-anchor walk: `BambooTrussPlanner.WalkToAnchor`, `BambooBuildSearch.Options.AnchorWalks` (default off) and `BambooBuildSearch.Mode.Walk`.
- One stock spot for each member (opt-in): `BambooTrussLayout.FeedSpot`, `StructureMember.Feed`, `MemberDef.FeedIndex`, `BambooTrussLayout.FeedSpots`, `FeedSpotsInUse`, `UsesFeedSpots`, `StoreAt`, `FeedPegObjects` and `BambooReachMap.Stock(member)`. A layout without feed spots does not change.
- Build search options. All are off by default. They change only the candidate order, the skips and the RRT budgets. The collision checks and the clearance do not change. `NearestFirst`, `PlacedFootholds`, `StagedConfirm` with `StagedRrtIters` (`Result.Deferred` counts the deferred confirmations), `Reposition` with `MaxRepositions` (`Mode.Reposition`, `Choice.RepositionTo`, `Choice.RepositionF`), `LandPrecheck`, `RelayPrecheck` and `ConstrainedFirst`.
- `BambooReachMap.SiteGrid`: one clamp-site grid for the scene check and the build search, with the same sites in the same order.
- Build-search outcome log: each row has the stand, the node, the position and layout-free features (`FeatureVersion` 1). Opt-in `Sorted` rows list each sorted candidate before the search tries it. Logging only: the search order does not change.
- Example: a 3×3 grid-shell dome as Site JSON (`tests/fixtures/gridshell_dome3x3`), with a load test and an opt-in build test (`MOTUS_DOME_BUILD=1`, 24/24). See README.
- Tree link-to-link collision (G1): `TreeFkCollisionChecker(..., selfCollision: new TreeSelfCollision(clearanceM, allowedPairs))` tests every pair of geometry on two different tree links in both directions, each against the other grown by the clearance. `TreeAdjacency.AllowedPairs(tree, geometryLinks, fixedSiblingsTouch)` gives the adjacent pairs. Scene (SRDF) allowed pairs also apply. `TreeFkCollisionChecker.LastHit` names the first failing pair. With self-collision on, mesh pairs and scene capsules use a conservative broad phase; the exact tests decide (agreement test at 2 mm and 3 mm). The constructor parameter is off when null; `CollisionCheckerFactory` turns it on (see Changed).
- `CollisionGeometry.Grow(o, d)` (public): the cached clearance grow that was `BambooTrussCollision.Inflate`. Returns `o` for d = 0 and rejects a non-finite or negative d.
- `SegmentDistance.PointSegmentSq` and `SegmentDistance.SegmentSegmentSq` (public): the exact segment distances of the narrow phase.
- `UrdfCollisionLoader.LoadTree(..., source: UrdfMeshSource.Visual)` loads `<visual>` geometry (CAD meshes) instead of `<collision>`.

### Changed

- Bamboo planner speed. The results do not change: the same IK answers, the same collision verdicts and the same plans (bit for bit). `BambooGripKinematics.SolveGrip` uses no heap memory in its loop and does not compute the current gripper pose two times. `BambooTrussCollision.Contacts` makes the grown obstacles, clamp flags and mesh axes one time per hold state, not for each pose. `RobotMeshCollisionChecker` computes each link world matrix one time per pose, and the scene loop uses the matrices of the self-collision pass (the same products). The mount-part memo keeps two results, as the scene memo does. The reach-query cache stores the layout fingerprint one time and holds 600 000 queries (before: 250 000), so the second scene check in the build search uses the first one's answers.
- Reach grid speed. The results do not change (bit for bit). Kinematic reach queries (no collision check) do not use the target line's touch object in the cache key, because the answer does not depend on it. Thus relay lines with the same parked pose share one answer. In `SolveGrip`, a Jacobian column runs the arm chain again only from its own joint, with the cosines and sines of the other joints kept from the current pose. The loop computes only the slot axis and origin of the free gripper, because it reads no other values.
- Collision clearance (`MotionConstraints.ClearanceMarginM`, default 2 mm) is one setting. The planner and the final scan always use the same value. `Validate` rejects a non-finite value. The default does not change. The tower harness accepts `CLEARANCE_MM` (unset = 2). Path sampling must stay finer than the clearance.
- Plans for non-UR robots can change, because IK now finds answers that it did not find before.
- Build search: transit cache. The search planner keeps each RRT transit path. The key has every input of the path: scene, held cane, jaws, start, goal, RRT budget and random-stream position. The search uses a kept path only after an exact clearance check in the current scene. The replay planner does not use the cache.
- Collision speed: each collision object keeps its world bounding box, and the scene and BVH stay the same between the margin passes. The broad phase is still exact.
- Build search structure. The behaviour does not change. Search and replay use one move interpreter (`BambooMoveRunner`). The cell state is one value (`CellState`). Candidate generation is in `BambooFrontier`. The backtrack-search kernel and the replay contract are in the internal namespace `Motus.Construction.Search`. The public API, the options and the log text do not change.
- Release workflow: a tag with `-` makes a GitHub pre-release. If the CHANGELOG has no section for that tag, its notes come from the section of the base version (the part before `-`). A stable tag does not change.
- **Behaviour change:** `CollisionCheckerFactory` (and so `GetOrCreate`, the planners and the session cache) now checks tree robots link against link (G1). A missed link contact was a safety bug. Default (`CollisionCheckerFactory.DefaultTreeSelfCollision`): no clearance, as the serial self-check, and these pairs are allowed: adjacent geometry links, fixed siblings, links joined only by fixed joints (for example two bases fixed to `world`), and links of one mimic group (gripper fingers). SRDF pairs in the scene are also skipped. Plans for tree robots whose links can touch each other can now fail where they passed before. No shipped fixture or test changed its result. Opt-out: build `new TreeFkCollisionChecker(..., selfCollision: null)` and pass it as `PlanningOptions.CollisionChecker`.

### Deprecated

- `PoEJacobian.EstimateConditionJjT` is back, with its 2.2.0 behaviour, as an `[Obsolete]` method. A change after 2.2.0 removed it. That breaks SemVer for a minor release. Do not use it: its Gershgorin bound is infinite for most real Jacobians. It will be removed in 3.0.0.
- `BambooTrussCollision.Inflate`: use `CollisionGeometry.Grow`. Removed in 3.0.

### Fixed

- Numerical IK (`NumericalInverseKinematics`) now converges from a seed that is not the answer. Before, it failed for all non-UR robots (0/40). Now: 40/40 each for UR10e URDF, rail + UR10e, Panda, KR 210 URDF, KR 10 and iiwa 7. Causes: `PoEJacobian.JacobianBody` multiplied the transforms in the wrong order; the finite-difference step had the wrong sign; a singularity estimate that was almost always infinite stopped the solve at iteration 1. The solve does not use `PoEJacobian.EstimateConditionJjT` now (see Deprecated).
- `UrdfUniversalRobotsKinematics` also tries the base frame without the Rz(π) turn, so analytic UR IK works on `ur10e.urdf`. Each answer is still checked with the URDF FK.
- `CollisionMeshCache` (shared mesh BVH cache): a cache hit must also have the same mesh vertices and indices. Before this fix, two different meshes with the same 32-bit `ContentHash` shared one BVH, and the second mesh was tested with the bounding boxes of the first. A collision could then show as clear. Results for meshes that do not collide by hash do not change.
- URDF loaders (`UrdfRobotLoader`, `UrdfCollisionLoader`) fail closed. When a number attribute is absent, the loader uses the default, as before. When the attribute is present but is not a finite number (for example `abc`, `NaN`, `1e999`, or a triple with fewer than three values), the load stops with an `InvalidDataException` that names the joint or collision. Before this fix, a bad limit became ±π, a bad radius became 0.05 m, and `NaN` was accepted. All shipped fixtures load the same as before.
- `UrdfFixedChain.TryTipAttachOffset` and `UrdfWriter.TryParse` read numbers the same fail-closed way. `UrdfFixedChain` throws the `InvalidDataException`. `UrdfWriter.TryParse` returns false with the message in its errors. Before this fix, a bad fixed-joint origin became 0, and a bad link mass was ignored.
- `XacroPreprocessor`: a macro that calls a macro (or itself) now stops with a `NotSupportedException` that names the two macros. Before this fix, the nested call was silently removed from the output.
- `CollisionCheckerSessionCache`: the cache key now includes the tool geometry, the link geometry, the base frame, the tool frame and the tree driver home. A cache hit must also pass a full equality check. Before this fix, a changed tool, base or tool frame could get the old checker, and a pose that collides could show as clear. Results for unchanged inputs do not change.
- URDF mesh `scale` is applied (uniform or per axis). Before, it was ignored, so a scaled mesh (for example a CAD STL in millimetres with `scale="0.001 0.001 0.001"`) was loaded at the wrong size. A scale ≤ 0 stops the load with an `InvalidDataException`. No shipped fixture uses `scale`.

## [2.2.0] - 2026-10-29

### Added

- Motus.Construction build search: opt-in physics-aware sequencing (`BambooBuildSearch.Options.Stability`, `BambooFrameStability`), a linear frame check of each partial structure under self-weight and robot clamp load.
- Motus.Construction planner: opt-in certified segments (`MotionConstraints.CertifiedSegments`, `BambooSegmentCertifier`), proving robot ↔ environment clearance between samples by conservative advancement; `BambooTrussScan.UncertifiedSegments()`.
- Motus.Construction build search: opt-in TAMP aids (`BambooBuildSearch.Options.Tamp`): lazy reach preconditions, failure and dead-end memory, a JSONL outcome log and a confirm-rate prior from earlier logs; every kept choice is still planner-confirmed.
- `AssemblyPlanRequest.Search` (optional `BambooBuildSearch.Options`, default null = unchanged): search the sequence live with e.g. `Stability` / `Tamp`; certified segments go through `Settings` (`MotionConstraints.CertifiedSegments`).

## [2.1.0] - 2026-10-22

### Added

- **Motus.Construction** (new library, target 2.1.0): the bamboo work cell, truss layout, planner, build search, scan and
  playback moved out of Motus.Viewer into `Motus.Construction.Bamboo`; `AssemblyPlanner` plans an assembly for the
  bound/fixture cell or a custom URDF (`RobotDefinition`), reusing the shipped Warren plan when the robot chain matches
  `bamboo_icd` by value. Build search can checkpoint and resume (`BAMBOO_SEARCH_CHECKPOINT`).

- Robot-independent `TaskInstance` / `TaskPath`, typed pick/place/walk/park views, sequence rules, and task-path reachability and sampled collision validation.
- Experimental Motus.Viewer `/bamboo-truss`: Warren truss preview, shared planner/scan collision rules, reach-map scene checks, structure graph, and bounded planner-confirmed build search with targeted landings and relay placement.
- `ICollisionContactReporter` / `CollisionContact`: `RobotMeshCollisionChecker.FindContacts` names every colliding
  body pair (self, scene, tool, attached) by collision-geometry / scene-object name.
- `RobotMeshCollisionChecker(robot, chain, attached, selfCollisionMinLinkGap)` — configurable self-collision gap
  (default 4 unchanged).
- URDF `<collision name="...">` is used as the collision-geometry name when present.
- Motus.Viewer `/bamboo`: full Motus collision for the hung ICD bamboo arm (`BambooIcdCell`, `BambooMotionScan`,
  `BambooIcdIk`); URDF regenerated to hang under the pole with the drawn collision boxes.

### Changed

- Collision clearance: bamboo planner/scan checks grow every obstacle by `MotionConstraints.ClearanceMarginM`
  (default 2 mm); grasped/clamped contacts stay exempt. Verdicts still come from exact shapes; bounding volumes are
  used only as a conservative broad phase.
- Exact capsule tests: capsule vs sphere/capsule/box/plane/mesh use exact segment distances (BVH-culled for meshes),
  OR-ed with the previous inner-sphere chain so no verdict becomes less conservative; grazing contacts stay exact.
- Exact narrow phase in `CollisionGeometry`: box–box (OBB SAT), box/mesh (triangle–OBB SAT), mesh vs
  box/sphere/capsule/plane per triangle, denser capsule sampling. Previously boxes were a corner/centre sphere
  cloud (over-reporting by up to a half-extent) and meshes vs primitives sampled vertices with 1 cm spheres.
- Allowed pairs may name individual collision geometries as well as `link:i` aliases (self, scene, attached).

### Fixed

- Retiming defaults follow each joint's coordinate unit: meters use m/s and m/s² defaults; revolute joints keep rad/s and rad/s² defaults. Two-point rest-to-rest timing observes velocity as well as acceleration limits.
- Deep bamboo planner checkpoints restore the random stream across independently explored branches; edited task data invalidates the shipped plan cache.
- Task validation rejects unsupported frame overrides and invalid/non-finite inputs instead of silently validating a different problem.
- Hardening: build-search options are validated and bounded by a confirmation budget (best confirmed prefix and stop
  reason reported when incomplete); the shipped plan cache is structurally validated before reuse; viewer diagnostics
  surface planner errors instead of falling back silently; degenerate triangles fall back to edge distances.

## [2.0.0] - 2026-09-19

### Added

- Public product / Yak GA SemVer line: Motus.NET **2.0.0** coordinated with Motus.Grasshopper + yak `motus` **2.0.0**.
- Supported vs advanced surface documented (`docs/supported-surface.md`).

### Changed

- Package identity **1.9.0 → 2.0.0** after host-product 1.9.0.


## [1.9.0] - 2026-09-19

### Changed

- Roadmap experimental mobility: document tip-shipped HolonomicSE3 / H2 / Go2 (not GH GA); NuGet publish may lag.
- `PickPlaceCycle.Expand / `ExpandMany`: empty `TouchBodies` throws `ArgumentException` (fail-closed; Detach-at-place needs gripper contact names).
- Roadmap Milestone 12: Motus.Grasshopper NuGet-default path marked done; remaining “all hosts” narrowed to non-GH consumers.
- Package/`Directory.Build.props` / `motus-net.version` aligned to **1.9.0** (coordinated cut after shipped **1.8.0**).

## [1.8.0] - 2026-09-19

### Added

- `FreeFlyerHullCollisionChecker` (`IBaseFrameCollisionChecker`): sphere hull at per-sample base frame for HolonomicSE3 free-flyer collision (clear/blocked RRT smoke).
- Aerial `TrajectoryExport` honesty: `Family=aerial` JSON/CSV emit `bodyPose` (m + RPY rad) and `waypointsQ=not_ur_movej` — never `jointsRadians` / MoveJ columns.
- Experimental Unitree Go2 meshless fixture (`tests/fixtures/unitree_go2/go2_minimal.urdf`) + LoadTree/FK/stance smoke — mammal quad ≠ insectoid `Family=legged` Walk; cites `unitree_ros` `go2_description`.
- `MobilityModel.HolonomicSE3` + `MobilityBoundsSE3`: offline SE(3) free-flyer mobility (x/y/z + RPY) with singularity Status near pitch ±π/2; managed sampling appends +6 dims beside existing HolonomicSE2.
- `Units.AerialFamily` / `IsAerial` — Family gate so aerial body poses are not treated as UR MoveJ radians.
- Docs: `docs/adr/0001-holonomic-se3-aerial.md`, `docs/aerial.md`; meshless fixture `tests/fixtures/aerial/free_flyer_box.urdf`.
- Catalog URDF fixtures + smoke tests (Panda, UR10e+Robotiq minimal); experimental Unitree H2 meshless fixture + smoke tests.
- `RegressionMatrixLogicTests` — CI coverage for Motus.Grasshopper `docs/regression-matrix.md` rows that cannot run Rhino GUI on GitHub runners (serial LIN/joint/RRT, Stewart meters export, HolonomicSE2, Tool Cap schema, IK Status, PlanBodyPath, Example 10 Touch, export TotgLite default).
- Roadmap Path to 2.0: public SemVer jumps **0.17.0 → 1.8.0 → 1.9.0 → 2.0.0** (no empty 1.0–1.7 NuGet line).

### Changed

- Development package/`Directory.Build.props` / `motus-net.version` aligned to **1.8.0** (next coordinated cut after shipped **0.17.0**).

## [0.17.0] - 2026-09-19

### Added

- `TransferSegment` and `MotionProgramRequest.TransferPlannerFactory`: inject RRT-Connect for joint-space travel between Cartesian hover poses while keeping precise LIN approaches/retracts.
- `PickPlaceOptions` with opt-in sampling transfers and explicit gripper `TouchBodies`; segment-local `AllowedCollisionPairs` keep all other objects checked.
- `Trajectory.AttachSpans` carries attachment geometry, source names, TCP-local poses and release poses through retiming and JSON/CSV export.
- Multi-object pick/place and carried-object obstacle-routing regressions; all four retimers checked for dwell/event/export consistency.

### Fixed

- Pick/place opens and detaches at placement before retraction; released workpieces remain in the collision scene.
- Motion programs honor the supplied robot-only checker and serial chain, validate attach/detach transitions, reject duplicate/missing attachments, and check tool-state warnings against each segment's scene.
- Retiming preserves SET/WAIT durations and stops at program/attachment boundaries. Export retimes once with the selected algorithm; CSV uses invariant numbers and escaped JSON cells.
- Mesh detach restores geometry at its release pose; attachment lookup is case-insensitive.

### Changed

- Development package/version files and Grasshopper pin aligned to **0.17.0**.

## [0.16.0] - 2026-09-03

### Added

- `AttachSegment` / `DetachSegment` motion primitives; `IndustrialMotionPlanner` mutates scene/attached mid-program and returns `AttachTimeSpan` windows on `PlanningResult`.
- `PickPlaceCycle.Expand` / `ExpandMany` — one brick cycle → LIN/SET/Attach/Detach segment list.

### Changed

- Cartesian LIN stays on the previous waypoint via `IInverseKinematics.TrySolveNear` before the multi-start `TrySolve` hunt (UR analytic + seed-only numerical). Grasshopper plane goals from default home no longer run full numerical IK at every 5 mm step.

## [0.15.0] - 2026-08-02

### Added

- `ToolCapabilities.WidthSchema` — custom jaw-width Cap (meters) for hosts beyond Robotiq2F85.
- `ToolParameterBinding.WidthBinding` — Cap-agnostic width→driver `ToolDriverBinding` factory.
- `UrdfWriter.TryParse` + `ToXml(..., inlineMeshes: true)` — RobotDescription round-trip with optional inline mesh payloads (GH Tool Internalise); rejects non-finite numerics and meshes over `MaxInlineMeshVertices`.
- `CartesianGoalSolver` surfaces `NumericalIkFailureReasons` (`NoConvergence` / `SingularJacobian` / `InvalidInput`) in reach Status when numerical IK is used.

## [0.14.0] - 2026-08-02

### Added

- `LeggedGait.PlanBodyPath` — Motus Plan gait synthesis entry: body-path polyline → `TryBuild` (default `PathFollowBodyPose`) → `ValidateForPlan` (hard SSM + optional collision). Rebuilds full-driver `ToPreset` when `AxisCount != DriverCount`. Shared Walk defaults (`DefaultSpeedMetersPerSecond` / step / lift / stance).
- Honesty Status warning `PlanBodyPathHonestyWarning` (Family=legged body-path ≠ TCP LIN; Q full-driver radians ≠ UR MoveJ).

### Changed

- `ValidateForPlan` remains adapter-only; `PlanBodyPath` omits the adapter-only warning after synthesis.
- `docs/METHODS.md` / roadmap: Plan body-path synthesis in-scope; Walk stays rich UI.

## [0.13.2] - 2026-07-28

### Added

- `TreeFkCollisionChecker` — scene collision via TreeFK for tip path + side-branch drivers (e.g. UR + DKP). Plan q may be tip-only or tip+branches; unmatched drivers use `treeDriverHome`.
- `UrdfCollisionLoader.LoadTree` — collision geometry for every tree link (public API).
- `CollisionCheckerFactory` / session cache overloads for tree-aware checkers.

## [0.13.1] - 2026-07-27

### Fixed

- Stewart `CreateClassic` now crosses leg pairs within each 120° sector (b0→p1, b1→p0). Non-crossed pairing made the home pose Jacobian singular, so Plan start FK failed with `Jacobian ill-conditioned` on example 08.
- Stewart numerical FK dropped the mixed-unit FD condition gate (false singular ~1e10); seed guess uses mid-stroke height.

## [0.13.0] - 2026-07-27

### Added

- **N-leg Walk stack:** `LeggedMechanism` / `LegDefinition`, `GaitSchedule` (Song–Waldron duty factor β + phase offsets), `ILegIkSolver` (`LegIk3RSolver`, `NumericalLegIkSolver` seed-only), `IBodyPoseSolver` (`PathFollowBodyPose`, `TerrainSupportBodyPose` with session factory)
- `LeggedGait.TryBuild(LeggedMechanism, IBodyPoseSolver?, …)` — `DriverOffsets` packing, IK-fail legs excluded from support, degenerate SSM counted
- `LeggedMechanism.ValidateAndCalibrate` — assemble + FK↔IK residual gate before Walk
- `GaitSchedule.Auto` — `G = max(2, ⌈N/(N−3)⌉)`; hex tripod `[[0,2,4],[1,3,5]]`; N=4 crawl; N≤3 rejected unless `AllowDynamicGait`
- `LeggedLayout.ToMechanism()` adapter; HexMithi/QuadSmoke remain NET factories (`QuadSmoke` sets `AllowDynamicGait`)

### Changed

- HexMithi swing groups corrected from degenerate `[[1,3,4],[0,2,5]]` to alternating tripod `[[0,2,4],[1,3,5]]`
- `LeggedMethodRefs.DescribeStack` / `docs/METHODS.md` document `GaitSchedule` and mechanism Walk

## [0.12.0] - 2026-07-27

### Added

- `UrdfRobotLoader.LoadTreeXacro` for supported xacro subset expansion into full `KinematicTree`, plus a tiny UR-description-style xacro fixture with tip/tool link coverage
- `RetimerAlgorithm.Totg` managed TOPP-RA-style retimer with `TotgMethodRefs` DOI provenance and JSON export retime provenance
- `PathConstraints`, `PositionConstraint`, `OrientationConstraint`, `IConstraintChecker`, and planner `planning.constraint_violation` diagnostics
- Managed `SamplingPlannerId.PrmStar` and `ChompLiteSmoother` / `SamplingPlannerId.ChompSmooth` with DOI-backed `PlanningMethodRefs`
- Stewart managed collision (`StewartCollisionChecker`), Stewart LIN collision validation, and Stewart stroke-space sampling planner support with `StewartMethodRefs`
- Managed holonomic SE(2) sampling via `PlanningOptions.Mobility`, `MobilityBounds`, trajectory base-frame overrides, and `MobilityMethodRefs` (LaValle)
- `LeggedGait.ValidateForPlan` adapter for full-driver gait SSM/collision validation with structured `PlanningResult`
- `docs/METHODS.md` method catalog for xacro, LIN, PoE, TOTG, constraints, RRT-Connect, PRM*, CHOMP-lite, Stewart, and legged stacks
- `LeggedGait.TerrainHeight` callback — plant/land on uneven ground; body Z = terrain(x,y) + BodyZ clearance (null = flat Z=0)
- `MobilityModel.HolonomicSE2` optional Z for terrain-following base frames
- `PlanningMessageCodes.InvalidInput` for bad caller data distinct from unavailable planners

### Fixed

- `LegIk3R` default branch is elbow-up (knee high); elbow-down drove femur tips through the ground on stance plants (zigzag sticks)
- Group-map sampling coverage for full-driver subsets beyond a serial tip path; locked joints are re-embedded from the request start state

## [0.11.0] - 2026-07-26

### Added

- **Modern Robotics PoE stack** (Lynch & Park): `ScrewMath` (SO(3)/SE(3) Exp/Log/Adjoint with π and near-identity guards), `ProductOfExponentials` (URDF `SerialJointChain` → space/body screws + home `M`, `FKinSpace`/`FKinBody`), `PoEJacobian` (`JacobianSpace`/`JacobianBody`)
- `NumericalIkOptions` / `NumericalIkResult` / `NumericalIkFailureReasons` — injectable NR tolerances and named Status (`NoConvergence`, `SingularJacobian`, `InvalidInput`)
- Serial-URDF numerical IK path uses analytic body Jacobian + `MatrixLog6` body-twist error when PoE screws are available (DH-only stays finite-diff)

### Changed

- `KinematicsResolver.CreateInverseKinematics` wires non-UR serial chains through PoE-backed `NumericalInverseKinematics`
- Legged gait/IK hardening: method DOI refs (`LeggedMethodRefs`), static-stability helpers, expanded round-trip / plant tests

## [0.10.0] - 2026-07-26

### Added

- **Legged kinematics** (`Family=legged`): `LegIk3R` analytic 3-DOF leg IK (coxa yaw + femur/tibia pitch), `LeggedLayout` N×3R insectoid layouts (`HexMithi`, `QuadSmoke`), `LeggedGait` duty-cycle foot-target gait preview (flat-ground, planted feet, tripod/biped swing groups)
- `Units.LeggedFamily` / `Units.IsLegged(RobotPreset)` — legged family marker; joints are radians (not Stewart meters)
- Rigorous legged kinematics tests: FK↔IK round-trips, Z=0 plant targets, hex/quad gait builds, elbow-branch regression (`q1=γ+α`), rejection of invalid layouts/paths/axis mismatches

## [0.9.1] - 2026-07-24

### Fixed

- Serial PlanBundle JSON shape restored (no spurious \amily\ / unit fields); Stewart-only export branch

## [0.9.0] - 2026-07-24

### Added

- Stewart/Gough parallel platform stack (`Family=stewart`): `StewartPlatform`, `StewartRobot`, `StewartInverseKinematics`, `StewartForwardKinematics`, `StewartCartesianPathPlanner`, `StewartPlatformLoader`
- `KinematicsSolveResult` / `KinematicsReason` structured IK/FK outcomes (stroke, singular, FK diverge, ΔL jump)
- `JointCoordinateUnit` (`Radians` / `Meters`) on `JointLimit`; factories `JointLimit.Radians` / `JointLimit.Meters`

### Changed

- `JointLimit` exposes `Min`/`Max`/`Unit`/`MaxVelocity`/`MaxAcceleration`; legacy `MinRadians` aliases retained
- `ICollisionChecker.SegmentCollisionFree` parameter renamed to `configurationStep` (unit matches joint coordinates)
- `TrajectoryExport` labels Stewart joints as meters; serial keeps radians
- `KinematicsResolver` rejects serial FK/IK factories for `Family=stewart` (use Stewart APIs)

## [0.8.0] - 2026-07-22

### Added

- `RobotDescription` / `UrdfLink` / `UrdfJoint` / `UrdfGeometry` — in-memory URDF authoring (Assemble, Attach, Explode, TipTcp, HomeQ)
- `RobotDescriptionSession.Project` — description → `KinematicTree` + optional tip extract (defaults tip to `TipLink`)
- `KinematicTree.Attach` — rotation-aware graft of a mechanism tree (driver-index remap, join-name / root checks)
- `UrdfWriter` / `UrdfName` / `StlWriter` — serialize descriptions (+ optional mesh sidecars); relative mesh paths only
- `ToolDriverBinding` + `ToolDefinition.Bindings` — declarative Cap→driver map; skips mesh-squash when bindings set
- `ToolCapabilities.Robotiq2F85DefaultBindings` — `robotiq_left_knuckle` width binding

### Changed

- `ToolParameterBinding.ApplyInto` accepts optional explicit bindings (Wave 3) ahead of Robotiq heuristics

## [0.7.2] - 2026-07-19

### Added

- `ToolParameterBinding` — Robotiq 2F-85 width → primary knuckle driver q (TreeFK + mimic)
- `JointTableTrees.FromRows` — branching/serial kinematic trees from one joint table
- `MobilityModel.HolonomicSE2` / `Fixed` — base-frame hook for non-fixed cells

### Changed

- `KinematicsResolver` analytic UR IK only when AxisCount == 6 (N-DOF / rail → numerical)

## [0.7.1] - 2026-07-19

### Added

- `KinematicTree` / `TreeForwardKinematics` / `ReachSampling` — kinematic tree FK with mimic expansion, tip-chain extract for legacy TCP, capped Halton reach samples
- `UrdfRobotLoader.LoadTree` + URDF `<mimic>` parse; `Load` wraps tip extract and exposes `UrdfRobot.Tree`
- `SerialKinematicTrees.FromLengths` — parametric serial / rail+arm trees for Grasshopper Motus Serial Chain
- Transforms `*Into` helpers for zero-alloc TreeFK hot path

## [0.7.0] - 2026-07-19

### Added

- `CollisionShape.Plane` / `CollisionObject.Plane` — infinite half-space (Motus local +X free); O(1) signed-distance tests in managed checkers
- Plane obstacles auto-allow proximal `link:-1..1` pairs (robot + floor at origin)

## [0.6.9] - 2026-07-19

### Fixed

- Plane-goal LIN keeps IK on one joint branch (no random reseed / π-scale flips) so wrist exits stay continuous
- Managed RRT-Connect materializes `JointState` copies when group embedding reuses a scratch buffer — stops aliasing both segment ends / path waypoints onto one array

## [0.6.8] - 2026-07-18

### Changed

- Further mesh-collision / planning hot-path allocation cuts: reuse FK and link-transform buffers, skip unchanged BVH rebuilds, hash allowed pairs, densify post-RRT paths without re-running `JointLinearPlanner` validation
- Root README tightened for quicker install / first-plan guidance

## [0.6.7] - 2026-07-18

### Changed

- **Managed mesh collision hot path** — keep robot link meshes in local space; pose-only transforms with AABB broadphase and conservative link envelopes before triangle SAT (no per-state world-mesh vertex copies)
- **`CollisionObject.ContentHash`** — geometry fingerprint computed once at construction; BVH / session caches use it instead of re-hashing verts
- **`BvhNode.GetPotentialTriangles`** — caller-owned list overload to avoid per-query allocations
- **`RobotMeshCollisionChecker.SegmentCollisionFree`** — reuses joint buffer via `JointState.Wrap`
- **`PlanningCollision.ValidateTrajectory`** — skips redundant `SegmentCollisionFree` when consecutive waypoints already lie within the step size
- BVH caches keyed by content hash (not mesh name) in `MeshCollisionChecker` / `AttachAwareCollisionChecker`

### Added

- `Transforms.TransformPointInto` — allocation-free point transform
- `JointState.Wrap` — adopt an existing joint buffer without copying
- `Example03CollisionRrtPerfTests` — UR10e + ColSphere scenario aligned with Motus.Grasshopper `examples/03_collision_rrt.ghx`

## [0.6.6] - 2026-07-13

### Added

- Plan contract metadata in `TrajectoryExport`: `contractVersion`, `units`, `frameConvention`, optional `diagnostics`, optional `provenance`
- `PlanningMessage`, `PlanningMessageSeverity`, and `PlanningMessageCodes` for machine-readable planner diagnostics
- `PlanBundleContractTests` golden fixtures for joint/cartesian/sampling/motion-program export payloads

### Changed

- `PlanningResult` now carries structured `Messages` alongside existing `Errors`/`Warnings`
- `SamplingPlanner` and collision preflight paths emit typed planning message codes on failures

## [0.6.4] - 2026-07-12

### Added

- **`ToolCollisionPlacement`** — shared tool collision world matrix (FK tip vs TCP placement)
- **`ToolDefinition.GeometryInFlangeFrame` / `GeometryAttachOffset`** — host-supplied tool collision frames
- **`RobotCollisionModel.ToolGeometryInFlangeFrame` / `ToolGeometryAttachOffset`** — planning collision model metadata
- **`UrdfFixedChain.TryTipAttachOffset`** — fixed URDF chain from last actuated link to tip (e.g. wrist_3 → tool0)

### Fixed

- **Robotiq 2F-85 tool collision** — bundled `robotiq_2f85` mesh placed at FK tip with wrist_3→tool0 offset instead of mis-rotated TCP frame (fixes false start-configuration collisions vs visuals)
- **`RobotModel.WithTool`** — propagates tool attach offset into session collision model
- **`RobotMeshCollisionChecker` / `FclCollisionChecker`** — honor tool attach offset during planning collision checks

## [0.6.3] - 2026-07-12

### Added

- **Sampling planner registry** — `SamplingPlannerId`, `SamplingPlannerRegistry`, `SamplingPlanner` façade with managed + native backends
- Registered planners: RRT-Connect (managed fallback), RRT*, AORRTC, LBKPIECE, AIT*, EIT*, BLIT*, ParallelRace meta-planner
- `ManagedRrtConnect`, `NativeOmplPlanner`, `ParallelRacePlanner`, `PlanningPipeline` — shared planning pipeline
- `VampValidationBackend` stub (Phase 5 hook)
- Native C ABI: `motus_ompl_plan`, `motus_ompl_planner_available`, planner IDs 2–6; goal_bias wired for RRT-Connect
- `CollisionMeshCache`, `CollisionCheckerSessionCache`, `CollisionCheckerFactory.GetOrCreate` — mesh BVH + checker reuse
- `scripts/build-native-full.sh/.ps1`; Linux release workflow ships full native (Win/Mac remain stubs)
- `PlanningProfileBenchmarks`, `PlannerComparisonBenchmarks`, `SamplingPlannerRegistryTests`

### Changed

- `RrtConnectPlanner` — obsolete thin wrapper over `SamplingPlanner`
- `RrtConnectOptions` / `OmplPlannerOptions` — alias `SamplingPlannerOptions`
- `RobotMeshCollisionChecker`, `AttachAwareCollisionChecker` — shared mesh BVH cache
- `motus_ompl_ompl.cpp` — planner factory switch with conditional OMPL 2.0 planners (AORRTC, BLIT*)

## [0.6.2] - 2026-07-12

### Added

- `PlanningCollision.ValidateEndpoints` — fast-fail when start or goal is already in collision
- `OmplPlannerOptions.ReportIteration` — optional managed RRT progress callback

### Changed

- `RobotMeshCollisionChecker` — tool geometry checked against scene obstacles; attached-body vs link checks fixed
- `JointLinearPlanner`, `CartesianLinearPathPlanner`, `RrtConnectPlanner` — endpoint validation before planning
- Managed RRT loop reports iteration progress periodically

## [0.6.1] - 2026-07-11

### Added

- **Actuated tool state** — `EndEffectorState`, `ToolCapabilities`, `ToolStateTimeline` annotate trajectory waypoints with gripper parameters
- `MotionProgramValidation.ValidateToolStates` — pre-plan schema check for `SetToolStateSegment` / segment `TargetState`
- `ToolStateCollision.ValidateTrajectory` — per-waypoint collision warnings using width-scaled tool geometry
- `CartesianGoalSolver.TryReachFromStart` — reach Cartesian goals from a known start configuration
- `UrdfUniversalRobotsKinematics` — improved URDF universal-robots IK routing for bundled/tool-offset models
- `PlanningCollisionTests` — LIN validates link envelopes; TCP-on-chord sphere can pass when capsules clear

### Changed

- `ToolDefinition.GeometryForState` — width-scaled gripper collision for actuated tools
- `IndustrialMotionPlanner` — applies tool-state timeline and emits `ToolStateCollision` warnings
- `TrajectoryExport` / `TrajectorySampler` — optional `toolState` per waypoint

## [0.6.0] - 2026-07-10

### Added

- **Session tools** — `ToolDefinition`, `RobotModel.WithTool`, export `SessionToolFrame` when session TCP differs from preset
- `ToolDefinition.FromPreset(RobotModel)` — build tool from bundled preset tool frame + collision
- `HomePoseResolver` + bundled `viewer_presets.json` in `Motus.Presets`
- `TrajectorySampler.AtTime` — joint interpolation along trajectories (shortest-angle joint lerp)
- Public `StlReader.Read` in `Motus.Presets`
- **Xacro (minimal)** — `XacroPreprocessor.Expand`, `UrdfRobotLoader.LoadXacro` (includes, properties, simple macros, `${arg}`; no `$(find)`)
- **Industrial blend execution** — TCP-path truncation at segment corners; exact-stop fallback warning when infeasible
- UR10e preset: Robotiq 2F-85 TCP offset + tool collision box

### Changed

- `IndustrialMotionPlanner` — feasible blend radii truncate segment exits/entries instead of always exact-stop
- `docs/urdf-import.md` — documents in-process xacro tier

## [0.5.1] - 2026-07-10

### Added

- `FastDhFk` — allocation-free DH FK for collision hot paths (link xyz only)
- `PlansMultiGoalSequenceAroundObstacle` — multi-goal RRT regression with timing output

### Changed

- `SphereCollisionChecker` — fast DH/xyz collision path for bundled presets (reused buffers, zero alloc per check)
- `LinkEnvelopeCollision` — xyz-based sphere/box obstacle checks without `Frame` allocations
- `Transforms` — `FromDhInto` / `MultiplyInto` for in-place matrix ops

### Fixed

- Multi-goal obstacle planning perf gate now measures plan time only (`planMs < 500`) for CI stability under parallel load

## [0.5.0] - 2026-07-09

### Added

- Motion-program API for mixed `PTP/LIN/CIRC` (`MotionProgramRequest` + segment types)
- `IndustrialMotionPlanner` for mixed motion programs
- Trajectory export includes motion metadata (`motionType`, `segmentIndex`, `blendRadiusMeters`)
- `Grasshopper01PlaneGoalTests` — UR5e example-01 TCP/LIN regression coverage

### Changed

- `TrajectoryExport` retime default now uses `RetimerAlgorithm.TotgLite`
- `TrajectoryRetimer` supports `RetimerAlgorithm.TotgLite`

### Fixed

- `UrAnalyticInverseKinematics` — Hawkins row-major analytic IK now agrees with `DhForwardKinematics`; fixes IK/LIN from distant seeds (e.g. viewer home → example-01 TCP goal)
- `RrtConnectPlanner` rejects non-positive `StepRadians`
- Collision segment stepping guards against non-positive step values
- `FclCollisionChecker` scene hash now invalidates on obstacle orientation/extent changes

## [0.4.0] - 2026-07-05

### Added

- `PlanningContext`, `AttachedBody`, `PlanningGroup`, `JointIndexMap` — attach at TCP hides scene obstacle; SRDF-style groups
- `Motus.Native` — unified P/Invoke to `motus_native` (OMPL + FCL C ABI); per-RID stubs for Win/Mac/Linux NuGet (managed fallback on desktop)
- `CollisionCheckerFactory`, `AttachAwareCollisionChecker`, `FclCollisionChecker` (FCL when native built; C# mesh fallback)
- `MotusCapabilities.Describe()` — runtime probe for hosts (Grasshopper, CLI)
- Group-aware RRT-Connect — locked joints via `PlanningOptions.GroupMap`; SRDF `LoadGroups` → `PlanningContext.ForGroup`
- Native OMPL: motion validator, `max_plan_time_sec`, `OmplPlannerId` (RRT-Connect, RRT*), native path simplification via `motus_ompl_simplify_path`
- Native FCL: box/sphere/capsule upsert, attach, allowed pairs (`motus_fcl_*`) — Linux CI build; desktop stubs
- JSON preset `toolCollision` field; UR5e/UR10e bundled tool volumes
- URDF tip-link collision → `RobotCollisionModel.ToolGeometry`
- `SrdfLoader.LoadGroups`, `LoadEndEffectors`
- Official `tests/fixtures/ur10e/ur10e.srdf` (MoveIt config, pairs with unmodified `ur10e.urdf`)
- `docs/rhino-host.md` — Rhino 8 Win/Mac deployment guide
- CI matrix: Windows, macOS, Ubuntu; `native-integration` job (Linux OMPL+FCL with `MOTUS_NATIVE_FULL` tests)
- Tests: attach/detach RRT, group lock, SRDF→ForGroup→RRT, native smoke (Linux), URDF tip collision, FK cross-checks, kr210 fixtures
- URDF viewer improvements; `scripts/build-native-stub.sh` / `.ps1`

### Changed

- `RrtConnectPlanner` — group planning space; native validity embeds locked joints
- `CartesianLinearPathPlanner` — uses `CollisionCheckerFactory` with `AttachedBodies`
- `PresetLoader` — resolves bundled robots from plugin/`AppContext.BaseDirectory`
- `RobotMeshCollisionChecker` — tool geometry + attached bodies on mesh path

### Fixed

- `CollisionCheckerFactory` — no double-wrap of `AttachAwareCollisionChecker` on mesh checker
- Native OMPL iteration vs time budget; `setRange` always applied
- URDF mesh loader rejects paths outside the asset directory
- Native runtime tests match stub vs full-native CI profiles (`MOTUS_NATIVE_FULL`)

## [0.3.3] - 2026-07-05

### Added

- `RobotModel.JointNames` metadata for URDF chain order and bundled UR presets (`BundledJointNames`)
- `TrajectoryExport` emits `jointNames` and optional per-point named `joints` map for viewer round-trip
- URDF FK cross-check tests (`UrdfFkCrossCheckTests`, `fk_cases.json`) and `viewer_presets.json` home/demo paths
- Dev URDF viewer (`tools/urdf-viewer`) with TCP path, named joint export, and Z-up handling

### Fixed

- `Transforms.Multiply` / `TransformPoint` column-major composition bug affecting FK and collision poses
- `CartesianLinearPathPlanner` LIN trajectories retimed via `TrajectoryRetimer` (seconds, not frame indices)
- `RobotMeshCollisionChecker` accepts optional `SerialJointChain` for URDF kinematics

### Changed

- `PresetLoader` attaches joint names to bundled robot models
- `UrdfRobotLoader.ToModel()` passes through `JointNames`
- Version bumped to **0.3.3**

## [0.3.2] - 2026-07-03

### Fixed

- Publish `Motus.OMPL.Native` on NuGet so `Motus.OMPL.NET` restores cleanly

## [0.3.1] - 2026-07-03

### Added

- UR10e preset `collisionLinks` and `tests/fixtures/ur10e_collision.urdf`

### Fixed

- `RrtConnectPlanner` honors `PlanningOptions.CollisionChecker` (e.g. `RobotMeshCollisionChecker`) instead of always using internal sphere envelopes
- `native-ompl` CI: CMake link against Ubuntu `libompl-dev`, OMPL 1.5 `PathGeometric` API compatibility

## [0.3.0] - 2026-07-02

### Added

- `RobotCollisionModel`, `LinkCollisionGeometry`, and JSON preset `collisionLinks` (capsule/box/mesh)
- `RobotMeshCollisionChecker` — FK-transformed per-link collision with sphere fallback
- URDF `<collision>` import and `SrdfLoader` for allowed collision pairs
- `RetimerAlgorithm.Bottleneck` path-wide retiming (default for `TrajectoryExport` when `retime=true`)
- `Transforms.TransformPoint`, `IFkSolver.ComputeLinkTransforms`
- Optional `native-ompl` CI job (Ubuntu + `libompl-dev`)
- `tests/fixtures/ur5e_collision.urdf`, `docs/urdf-import.md`, Phase 2 regression tests

### Changed

- Denser swept capsule sampling scaled by max joint delta per segment
- UR IK: enumerate analytic branches with FK verify; multi-seed numerical fallback (±10% joint span)
- `PresetLoader.LoadRobotModelByName/FromFile` returns `RobotModel` with optional collision model
- UR5e preset includes approximate per-link collision capsules
- Version bumped to **0.3.0**

## [0.2.0] - 2026-07-02

### Added

- `PlanningOptions.CollisionChecker` and `PlanningCollision` segment validation on planned paths
- `TrajectoryRetimer` — trapezoidal joint-space retiming; `TrajectoryExport` `retime` flag
- `CartesianLinearPathPlanner.PlanToResult` — LIN planning with optional collision validation
- BVH mesh collision enabled in `MeshCollisionChecker`; `CollisionObject.Mesh` for triangle obstacles
- `motus-net.version` semver file for downstream consumers
- Native OMPL implementation (`motus_ompl_ompl.cpp`) behind `MOTUS_USE_OMPL=ON`

### Changed

- `JointLinearPlanner` / `CartesianLinearPlanner` fail loudly when a collision scene is set without a checker
- `NumericalInverseKinematics` prefers continuity (minimum joint delta from seed)
- `RrtConnectPlanner` passes collision checker through segment interpolation; native P/Invoke when OMPL is built
- Version bumped to **0.2.0**
- `UrInverseKinematics` — analytic IK for Universal Robots presets
- SRDF-lite `CollisionScene.AllowedPairs`; capsule link-envelope sampling
- `TrajectoryExport.Export()` with retime + validate; jerk-aware retimer
- URDF prismatic joints in serial chains

## [0.1.0] - 2026-06-28

Initial public release.

### Added

- **Motus.Core** — neutral robot model, joint states, trajectories, `IPlanner`
  interface, `JointLinearPlanner`, trajectory validation (limits, velocity,
  acceleration, optional collision), and JSON/CSV export.
- **Motus.Geometry** — DH forward kinematics, numerical inverse kinematics
  (UR/KUKA profiles), `SphereCollisionChecker`, and `CartesianLinearPlanner`.
- **Motus.OMPL.NET** — pure C# collision-aware RRT-Connect joint-space planner
  and `PathSimplifier` (no native OMPL dependency).
- **Motus.Presets** — JSON preset loader with bundled UR and KUKA defaults
  (approximate public datasheet values for planning/visualization only).

[Unreleased]: https://github.com/lasaths/Motus.NET/compare/v1.9.0...HEAD
[1.9.0]: https://github.com/lasaths/Motus.NET/compare/v1.8.0...v1.9.0
[1.8.0]: https://github.com/lasaths/Motus.NET/compare/v0.17.0...v1.8.0
[0.17.0]: https://github.com/lasaths/Motus.NET/compare/v0.16.0...v0.17.0
[0.16.0]: https://github.com/lasaths/Motus.NET/compare/v0.15.0...v0.16.0
[0.15.0]: https://github.com/lasaths/Motus.NET/compare/v0.14.0...v0.15.0
[0.14.0]: https://github.com/lasaths/Motus.NET/compare/v0.13.2...v0.14.0
[0.13.2]: https://github.com/lasaths/Motus.NET/compare/v0.13.1...v0.13.2
[0.13.1]: https://github.com/lasaths/Motus.NET/compare/v0.13.0...v0.13.1
[0.13.0]: https://github.com/lasaths/Motus.NET/compare/v0.12.0...v0.13.0
[0.12.0]: https://github.com/lasaths/Motus.NET/compare/v0.11.0...v0.12.0
[0.11.0]: https://github.com/lasaths/Motus.NET/compare/v0.10.0...v0.11.0
[0.10.0]: https://github.com/lasaths/Motus.NET/compare/v0.9.1...v0.10.0
[0.9.1]: https://github.com/lasaths/Motus.NET/compare/v0.9.0...v0.9.1
[0.9.0]: https://github.com/lasaths/Motus.NET/compare/v0.8.0...v0.9.0
[0.8.0]: https://github.com/lasaths/Motus.NET/compare/v0.7.2...v0.8.0
[0.7.2]: https://github.com/lasaths/Motus.NET/compare/v0.7.1...v0.7.2
[0.7.1]: https://github.com/lasaths/Motus.NET/compare/v0.7.0...v0.7.1
[0.7.0]: https://github.com/lasaths/Motus.NET/compare/v0.6.9...v0.7.0
[0.6.9]: https://github.com/lasaths/Motus.NET/compare/v0.6.8...v0.6.9
[0.6.8]: https://github.com/lasaths/Motus.NET/compare/v0.6.7...v0.6.8
[0.6.7]: https://github.com/lasaths/Motus.NET/compare/v0.6.6...v0.6.7
[0.5.0]: https://github.com/lasaths/Motus.NET/compare/v0.4.0...v0.5.0
[0.4.0]: https://github.com/lasaths/Motus.NET/compare/v0.3.3...v0.4.0
[0.3.3]: https://github.com/lasaths/Motus.NET/compare/v0.3.2...v0.3.3
[0.3.2]: https://github.com/lasaths/Motus.NET/compare/v0.3.1...v0.3.2
[0.3.1]: https://github.com/lasaths/Motus.NET/compare/v0.3.0...v0.3.1
[0.3.0]: https://github.com/lasaths/Motus.NET/compare/v0.2.0...v0.3.0
[0.2.0]: https://github.com/lasaths/Motus.NET/compare/v0.1.0...v0.2.0
[0.1.0]: https://github.com/lasaths/Motus.NET/releases/tag/v0.1.0
