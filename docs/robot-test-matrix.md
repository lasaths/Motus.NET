# Motus robot test matrix

**226 distinct tests passed, plus three passing reruns with the full UR10e + Robotiq mesh bundle,** on Linux x64 and .NET 8, including all 14 bundled robot presets. The Grasshopper plug-in compiled for both target frameworks. Interactive Rhino and hardware were not tested. **Two mixed attachment cases failed on the tested baseline and pass in a separate, unmerged fix; see [K].**

**Source:** combined #63–66 performance stack and #67 trajectory sampler, core tree 163802512e8a0ca2b4634defb2cbc2388a20b1b3 (60e20fe before the added test-only commit). Grasshopper source 51f7d25, built against this combined core. SDK 8.0.428, runtime 8.0.34. This is offline fixture evidence, not a claim about a newer master revision, package, continuous clearance, or real-world calibration.

## Bundled JSON presets

Every row passed **load → FK at two in-limit configurations → joint-linear plan and limits → midpoint sampler → radian-labelled JSON**. All 14 also met the seeded IK gate: at least 38 of 40 off-answer solves reached an FK pose within 1 mm and 0.01 rad of its target. The target poses came from the same internal FK model; this is convergence coverage, not external calibration. The planner smoke deliberately used an **empty scene** and no collision checker. The matrix lists additional tests only where model identity is known.

| Exact preset | Import/model | FK / IK | Collision / attachments | Planning / validation | Preview / export |
|---|---|---|---|---|---|
| UR3e (6 axes) | JSON | FK; off-answer IK ≥38/40 [E] | Not tested | Joint-linear / limits | Sampler + JSON |
| UR5e (6 axes) | JSON | FK; off-answer IK ≥38/40 [C,E] | Link/tool/attachment fixtures [C]; collision RRT [E] | Joint-linear / limits; TCP LIN and managed RRT [E,O] | Sampler + JSON; retimed export [E] |
| UR10e (6 axes) | JSON | FK; off-answer IK ≥38/40 [E] | Configured model with blocking-sphere RRT [O]; no full vendor mesh claim | Joint-linear / limits; Example 03 managed RRT [O] | Sampler + JSON |
| UR16e (6 axes) | JSON | FK; off-answer IK ≥38/40 [E] | Not tested | Joint-linear / limits | Sampler + JSON |
| UR20 (6 axes) | JSON | FK; off-answer IK ≥38/40 [E] | Not tested | Joint-linear / limits | Sampler + JSON |
| UR30 (6 axes) | JSON | FK; off-answer IK ≥38/40 [E] | Not tested | Joint-linear / limits | Sampler + JSON |
| KUKA KR 6 R900 (6 axes) | JSON | FK; off-answer IK ≥38/40 [E] | Not tested | Joint-linear / limits | Sampler + JSON |
| KUKA KR 10 R1100 (6 axes) | JSON | FK; off-answer IK ≥38/40; named unreachable rejection [E] | Not tested | Joint-linear / limits | Sampler + JSON |
| KUKA KR 16 R2010 (6 axes) | JSON | FK; off-answer IK ≥38/40 [E] | Not tested | Joint-linear / limits | Sampler + JSON |
| KUKA KR 22 R1610 (6 axes) | JSON | FK; off-answer IK ≥38/40 [E] | Not tested | Joint-linear / limits | Sampler + JSON |
| KUKA KR 60 R2100 (6 axes) | JSON | FK; off-answer IK ≥38/40 [E] | Not tested | Joint-linear / limits | Sampler + JSON |
| KUKA KR 120 R2700 (6 axes) | JSON | FK; off-answer IK ≥38/40 [E] | Not tested | Joint-linear / limits | Sampler + JSON |
| KUKA LBR iiwa 7 R800 (7 axes) | JSON | FK; off-answer IK ≥38/40 [E] | Not tested | Joint-linear / limits | Sampler + JSON |
| KUKA LBR iiwa 14 R820 (7 axes) | JSON | FK; off-answer IK ≥38/40 [E] | Not tested | Joint-linear / limits | Sampler + JSON |

The roster is from resources/robots/{UR,KUKA}/*.json. No ABB robot preset or model fixture was found in the checked-in catalog. Motus’s offline planning support tiers are documented in [Supported vs advanced surface](https://github.com/lasaths/Motus.NET/blob/22646c88427957522178fed08ec94c2f10853f66/docs/supported-surface.md), not inferred from this smoke test.

## Imported models and other mechanisms

A check belongs to the tested fixture, not to the brand’s full model. **Not tested** is a gap, not a failure. No row implies Rhino execution.

| Model or fixture | Import/model | FK / IK | Collision / attachments | Planning / validation | Preview / export |
|---|---|---|---|---|---|
| UR10e recorded URDF | 6 tip axes [C] | Serial vs PoE FK; independent FK; off-answer IK ≥38/40 [C,E,R] | Reference scene is not vendor mesh certification [R] | RRT obstacle scenario [R] | Not run in Rhino |
| UR10e + Robotiq minimal (experimental) | 6 arm axes; gripper mimic in tree [C] | Driver changes finger motion [C] | Meshless; no robot/gripper mesh clearance claim | Joint-linear plan and limits [C] | Not run in Rhino |
| UR10e + Robotiq Grasshopper bundle | Actual packaged URDF and link meshes [V] | Kinematic path exercised by RRT [V] | Six collision links and a blocking sphere confirmed [V] | Managed Example 03 found a four-waypoint route [V] | No Rhino run |
| UR10e pick/place and aerial handoff fixture | Test geometry [C] | Home TCP and reachable transfer [C] | Contact/attachment in pick/place [C] | Single-brick Example 11 and handoff mini-tower logic [C] | Headless example logic, not the live plug-in |
| Rail + UR10e / standalone lift | URDF rail; metric prism [C,E] | Lift travel; rail UR10e off-answer IK ≥38/40 [C,E] | Separate 5 m TreeFK rail: detects midrail obstacle with clear endpoints [C] | Validator rejects that segment [C] | Joint sampler agrees with checked rail position [C] |
| KUKA KR 210 R3100 ultra | Minimal URDF, 6 axes; not a bundled preset [C] | Independent FK; off-answer IK ≥38/40 [R,E] | No vendor mesh claim | Reference RRT obstacle scenario [R] | Not run in Rhino |
| Franka Panda minimal | 7 arm axes; gripper driver and mimic [C] | Mimic separation; round trip; off-answer IK ≥38/40 [C,E] | No mesh collision test | Joint-linear plan and limits [C] | Not tested |
| Stewart Classic (advanced) | JSON round trip; six leg lengths in metres [C] | Home/translation/tilt FK–IK; invalid and stroke-limited requests [C] | Named synthetic obstacle case [C,E] | TCP LIN, multi-point path, sampling in metre coordinates [C,E] | Metre-valued export/handoff logic [E] |
| Holonomic SE(2) (advanced generic fixture) | Mobility configuration, not a named robot model [E] | Base yaw quarter-turn [E] | No model-specific mesh clearance | Joint goals use SE(2) planning options [E] | Not run in Rhino |
| Free-flyer / Holonomic SE(3) (experimental) | URDF has zero actuated axes [C] | RPY conversion and bounds checks [E] | Clear hull with colliding payload; attachment/handoff [C] | Body planning and hold; handoff to arm cases [C,O] | Body-pose JSON/CSV, not MoveJ radians [C] |
| Unitree Go2 minimal (experimental) | Meshless tree; 12 drivers, 3-axis leg extraction [C] | Stance FK and foot movement [C]; no IK test | Not tested | No locomotion planner tested | Not tested |
| Unitree H2 minimal (experimental) | Meshless tree; 31 drivers, 7-axis left-arm extraction [C] | Home/arm FK [C]; no IK test | Not tested | Left-arm group locks non-arm drivers [C]; no balance/locomotion claim | Not tested |
| Generic quadruped / hexapod (advanced, not Unitree) | Layout round trip; 12/18 DOF [C] | Leg IK/FK and rejection [C] | Generic path collision case, static stability gate [C] | Terrain/gait cases and deterministic body plan [C,E] | Trajectory output logic; no Rhino run |
| ICD Bamboo arm / Warren truss (experimental) | URDF/spec, 5 axes [C] | Home FK and reachable task cases [C] | Mesh checker, contact-positive, intended contacts, and held-strut cases [C] | Task planning; bounded seven-member search and live Warren plan identity verified | Offline verification, not Blazor or Rhino runtime |
| Synthetic sphere–mesh attachments, both directions [K] | Synthetic geometry, not a catalog model | Common base offset ±2 m | **Baseline fails both; fix passes both.** Clear and allowed-contact controls also checked. | Regression coverage on draft #69, not counted in the 226 passes | Not tested |
| Two-link synthetic serial fixture | URDF/Xacro variants [C] | FK–IK and PoE parity [C] | No real-arm mesh claim | Imported-model RRT [C] | Generic golden JSON/CSV contracts tested separately [C] |

## Test evidence and host status

- **[E] 45 passed**: expanded core selection. Includes 14 per-model smoke cases and a catalog sentinel, the 18 off-answer IK cases (14 exact presets plus four imported fixtures) and the unreachable case, plus headless regression-matrix logic, serial/rail tree construction, and mobility/Robotiq driver tests.
- **[C] 150 passed**: selected imported robots, motion/attachment fixtures, Stewart, legged and aerial paths, export contracts, Bamboo, and the 11 sampler tests.
- **[P] 6 passed**: complete preset test project. **[O] 24 passed**: complete sampling-planner test project. This used the managed backend; native unavailability behavior is checked but native execution is not credited.
- **[R] 1 passed**: mandatory Node urdf-loader reference test, with 23 FK cases (including 16 viewer cases across UR10e and KR210) and both RRT scenarios passing. The optional no-dependency skip path was not used.
- **[V] 3 passed**: repeat Example 03 against the actual Motus.Grasshopper mesh bundle (not the JSON fallback). RobotMeshCollisionChecker reported six collision links and RRT returned four waypoints around the fixture obstacle. This is separate from the managed-fallback Example 03 execution in [O]. The opt-in mesh guard requires the named sibling Robotiq fixture and collision meshes. Three tests passed with the fixture, and all three opted-in tests rejected the no-bundle control with the required diagnostic; default smoke tests still passed without the bundle.
- **[K] Mixed attachment contacts:** both sphere-payload/mesh-link and mesh-payload/sphere-link tests reproduced a false clear on pristine 2.3.0 and the uncorrected #66 stack. [Draft #69](https://github.com/lasaths/Motus.NET/pull/69) passes both, with 17 focused passes on its base and 7 when combined with #66. This is a separate synthetic test, not a failure of the UR10e scenario or proof of general continuous clearance.
- **Warren stack integration:** both two-member traces match #66 byte for byte: 39,352 decisions each, 563 contacts, zero replay mismatches, with and without optional OBB filtering. All eight AssemblyPlanner cases passed, including bounded seven-member build-order search with stability and collision replay. A separate 15-test combined-source run passed the live seven-member Warren plan identity and shipped-plan replay, with independent triangle and transform regressions. These separate runs are not added to the 226 count. An independently filtered 507-test managed Core run passed on the same combined production tree, excluding assembly, Bamboo, slow, native and performance cases; it overlaps the recorded coverage and is not added to that count. The distinct opt-in 24-member dome run does not yet have a verified result.
- **Grasshopper:** build passed for net8.0 and net8.0-windows with 0 warnings and 0 errors; both copied the tested core binary. No Rhino 8 UI/runtime or hardware run. Windows/macOS target compilation is not runtime verification on those operating systems.

## Highest-priority additions

1. **Run real Rhino 8 on Windows and macOS.** Exercise Quick Plan, changed-input/stale-plan rejection, tool attachment and Example 10, and inspect Waypoints/Export. Repeat Stewart metre handoff warnings in the Rhino host.
2. **Add model-specific collision fixtures.** Build on the verified UR10e + Robotiq mesh RRT with payload, tangent, allowed-touch and moved-base cases. For other shipped UR/KUKA presets, use sourced geometry and independent hit/no-hit references rather than treating empty-scene joint planning as collision coverage.
3. **Strengthen IK across presets.** Add near-singular, clamped and unreachable targets with independent FK residuals; the new seeded reachable sweep does not cover those conditions. Keep approximate preset geometry separate from imported/reference geometry.
4. **Broaden trajectory and assembly validation.** Check actual base poses and fail closed when no compatible checker is available. Add independent geometry edge cases and report what discrete sampling cannot establish. Compare true sequence search and checkpoint/cache invalidation with larger fixtures.

## Reproduction

Use SDK 8 and direct project commands from the repo root. The .slnx needs a newer SDK. Run Motus.Core.Tests with the BundledRobotMatrixTests, NumericalIkSeedTests, RegressionMatrixLogicTests, SerialKinematicTreesTests and Wave2TreeTests class-name filters for [E]. The [C] fixture run covered CatalogRobotSmokeTests, VerifiedKinematicsTests, PoEParityTests, UrdfImportTests, UrdfTreeRobotiqParityTests, Unitree, StewartPlatformIkTests, LeggedGaitTests, Aerial, BambooArmTests, BambooIcdCollisionTests, AttachPlanningTests, TreeFkCollisionCheckerTests, TreeForwardKinematicsTests, TrajectorySamplingConsistencyTests, ExportTests, and PlanBundleContractTests. Run the Motus.Presets.Tests and Motus.OMPL.Tests projects without filters for [P,O]. For [V], place Motus.Grasshopper alongside Motus.NET, set MOTUS_REQUIRE_ROBOTIQ_MESH=1, and filter to Example03CollisionRrtPerfTests. For [R], install the locked Node dependencies in tools/urdf-viewer, set MOTUS_REQUIRE_URDF_FK=1, and filter to UrdfFkCrossCheckTests. Tests used DOTNET_PROCESSOR_COUNT=2 and MOTUS_PREFER_MANAGED_PLANNER=1. Record raw test-run results so cases can be traced by exact fixture and test name.
