<p align="center">
  <img src="resources/branding/motus-readme-badge.svg" width="112" height="112" alt="Motus logo">
</p>

# Motus.NET

.NET 8 **host-agnostic** motion-planning core for models, FK/IK, collision, sampling and Cartesian planners, retiming, export and robotic assembly planning. [Repository version](motus-net.version)

**New to Motus?** [Start with Motus.Core](src/Motus.Core/README.md) to plan and export a joint move in a .NET 8 console app using just one package.

<a href="docs/media/warren_truss_dark_annotated_detailed.mp4" aria-label="Bamboo arm placing the 7 members of a Warren truss over a pit, from the shipped AssemblyPlanner plan"><img src="docs/media/warren_truss_dark_annotated_detailed.gif" alt="Bamboo arm placing the 7 members of a Warren truss over a pit, from the shipped AssemblyPlanner plan" width="100%"></a>

*The shipped `AssemblyPlanner` plan for the 7-member bamboo Warren truss (21 tasks, collision-free). This Dark studio video shows that plan. [Open the truss replay](https://lasaths.github.io/Motus.NET/bamboo-truss/) · [Explore the arm](https://lasaths.github.io/Motus.NET/bamboo/) · [UR10e + Robotiq pick and place](https://lasaths.github.io/Motus.NET/ur10e/) · [Run locally](src/Motus.Viewer/README.md).*

| Motus.NET | [Motus.Grasshopper](https://github.com/lasaths/Motus.Grasshopper) |
|-----------|-------------------------------------------------------------------|
| Versioned libraries on [nuget.org](https://www.nuget.org/profiles/lasaths) | Rhino/GH UI that calls these APIs |
| Owns math, units, Status contracts, method DOIs | Thin components + examples |

The libraries have no UI or vendor runtime dependencies and no live robot I/O. The optional [Motus.Viewer](src/Motus.Viewer/README.md) Blazor app exercises the same libraries in the browser with bamboo-arm and truss previews. Algorithm catalog: [docs/METHODS.md](docs/METHODS.md) · citations: [docs/REFERENCES.bib](docs/REFERENCES.bib).

Bundled presets (UR family) and **URDF / xacro** loaders; analytic IK for Universal Robots, numerical IK for generic chains. Parallel **Stewart** (`Family=stewart`, leg lengths in meters) and **legged** gait preview (`Family=legged`, radians) are first-class siblings of serial tip chains.

Licensed under [MIT](LICENSE).

## Contents

- [Packages](#packages)
- [Quick start](#quick-start)
- [Assembly planning](#assembly-planning)
- [Experimental surface](#experimental-surface)
- [Planners](#planners)
- [Methods](#methods)
- [Algorithms and references](#algorithms-and-references)
- [Context: attach, groups, SRDF](#context-attach-groups-srdf)
- [Units and export](#units--export)
- [Build and test](#build--test)
- [Releases](#releases)
- [Safety](#safety)
- [Attribution](#attribution)

## Packages

```bash
dotnet add package Motus.Core
dotnet add package Motus.Geometry
dotnet add package Motus.OMPL.NET
dotnet add package Motus.Presets
dotnet add package Motus.Construction   # assembly planning (experimental)
```

| Package | Role |
|---------|------|
| [`Motus.Core`](https://www.nuget.org/packages/Motus.Core) | Models, `IPlanner`, validation, `PlanningContext`, JSON/CSV export |
| `Motus.Geometry` | FK/IK, mesh/sphere collision, LIN / industrial motion programs |
| `Motus.OMPL.NET` | Sampling planners (managed RRT-Connect by default; native OMPL when built) |
| `Motus.Presets` | JSON presets + `UrdfRobotLoader` / xacro |
| `Motus.Native` | Optional P/Invoke to `motus_native` (OMPL + FCL) |
| `Motus.Construction` | `AssemblyPlanner`: pick / carry / place / walk sequence for a member structure, replay-checked for collisions (experimental) |

**Rhino / desktop:** managed planning and C# mesh collision are the default — no Linux `.so` required. See [docs/rhino-host.md](docs/rhino-host.md). Stub/NuGet builds often expose only `RrtConnect` in the planner registry; extra OMPL IDs need a full native build. Check `MotusCapabilities.Describe()`.

## Quick start

For a runnable Core-only example, see [Motus.Core quick start](src/Motus.Core/README.md#plan-and-export-a-joint-move). The example below also uses robot presets, collision checking, and sampling planners.

```csharp
var robot = PresetLoader.LoadRobotModelByName("UR10e");
var start = HomePoseResolver.HomeOrZeros(robot);
var goal = new JointState(/* radians */);

var scene = new CollisionScene(new[] {
    CollisionObject.Sphere("obstacle", Frame.Identity, 0.1)
});
var checker = CollisionCheckerFactory.Create(robot);
var opts = new PlanningOptions {
    CollisionScene = scene,
    CollisionChecker = checker
};

var result = SamplingPlanner.Create(checker, new SamplingPlannerOptions {
    PlannerId = SamplingPlannerId.RrtConnect,
    MaxIterations = 4000
}).Plan(new PlanningRequest(robot, start, goal, opts));

if (result.Success)
    File.WriteAllText("plan.json", TrajectoryExport.ToJson(result.Trajectory!));
```

URDF:

```csharp
var robot = UrdfRobotLoader.Load("robot.urdf", new UrdfLoadOptions {
    BaseLink = "base_link",
    TipLink = "tool0"
});
var fk = KinematicsResolver.CreateFkSolver(robot.Preset, robot.Chain);
```

## Assembly planning

`Motus.Construction` plans how a robot builds a structure of members (nodes + member lines) on a site, then replays the plan through Motus collision checks.

```csharp
using Motus.Construction;

// The shipped example: a 7-member bamboo Warren truss over a pit, built by the bamboo_icd cell
// (tests/fixtures/bamboo_icd/bamboo_icd.urdf). UseShippedPlan returns the embedded plan when the
// input matches it; otherwise it plans live (minutes).
var plan = AssemblyPlanner.Plan(AssemblyPlanner.WarrenTrussExample with
{
    RobotUrdfXml = File.ReadAllText("bamboo_icd.urdf"),
    UseShippedPlan = true,
});
// 21 tasks, collision-free: True (collision-free)

Console.WriteLine($"{plan.Tasks.Count} tasks, collision-free: {plan.CollisionFree} ({plan.Verdict})");
```

Pass your own `Structure`, `Site`, `Obstacles` or `RobotUrdfXml` on `AssemblyPlanRequest`; every field is optional. Motus.Grasshopper wraps this as the **Assembly** panel (Structure / Site / Plan / Preview).

**[Structural analysis](docs/structural-analysis.md)** is optional during live build search. A 3D beam model estimates how the partially built structure bends under its own weight, the robot and the carried member. The guide explains how to enable the checks, which loads they include and what a passing result means. `plan.CollisionFree` reports the collision replay only.

**[Structural engineering API](docs/structures/README.md)** compares rolled steel sections, verifies global and span-relative displacements, and exports deformation plots. See the [validation cases](docs/structures/validation.md) and [limitations](docs/structures/limitations.md).

The [structural development roadmap](docs/structural-development-roadmap.md) tracks the work needed to recheck reach, grip and clearance as the structure deforms during assembly.

**[Multi-objective assembly optimisation](docs/structural-analysis.md#multi-objective-assembly-optimisation)** compares replay-verified sequences and robot paths by estimated duration, peak stress utilisation, maximum displacement and estimated drive energy. Set `Search.Optimisation` alongside `Search.Stability` to enable it. The report includes the first feasible score, the selected cost and the search limits reached.

## Experimental surface

Not GA; APIs may change: `Motus.Construction` assembly planning; aerial free-flyer (`Family=aerial`, HolonomicSE3, [docs/aerial.md](docs/aerial.md)); humanoid (Unitree H2) and quadruped (Unitree Go2) fixtures. Tiers: [docs/supported-surface.md](docs/supported-surface.md).

## Planners

| Planner | When to use |
|---------|-------------|
| `JointLinearPlanner` | Free-space joint interpolation |
| `CartesianLinearPathPlanner` | True TCP-linear (LIN) after IK |
| `SamplingPlanner` | Obstacles — RRT-Connect / PRM* / … via registry |
| `IndustrialMotionPlanner` | Mixed PTP / LIN / CIRC programs |

Prefer `SamplingPlanner` + `CollisionCheckerFactory.Create` (or `GetOrCreate` for session reuse) over the obsolete `RrtConnectPlanner` wrapper.

```csharp
// Motion program
var planner = new IndustrialMotionPlanner(robot.Preset);
var result = planner.Plan(new MotionProgramRequest(robot, start, new MotionSegment[] {
    new PtpSegment(ptpGoal, blendRadiusMeters: 0.004),
    new LinSegment(linGoal, stepMeters: 0.005),
    new CircSegment(via, circGoal, arcSamples: 12)
}));
```

Pick/place programs support explicit gripper contact, obstacle-aware transfers, and attachment timelines that survive retiming and export. See [docs/pick-place.md](docs/pick-place.md).

Robot-independent task data (`TaskInstance`, `TaskPath`, `CoreTasks`) and sequence rules describe pick, place, walk, and relay park operations. `TaskPathValidator` checks reachability and sampled joint-space collision; it does not execute tasks. See [docs/tasks.md](docs/tasks.md).

## Methods

This section tells what Motus does, in simple words. The full table with units, failure codes and citations is in [docs/METHODS.md](docs/METHODS.md).

### Robot models and kinematics

- `UrdfRobotLoader` reads a URDF file. It also reads a small subset of xacro.
- Motus calculates forward kinematics (FK) with the Product of Exponentials (PoE) method.
- Analytic IK solves Universal Robots arms. Numerical IK solves other serial chains with the body Jacobian.
- Stewart platforms use leg lengths in meters. Legged robots use joint angles in radians.

### Collision checks

Motus checks each pose against the robot links, the tool, attached bodies and the scene objects.

- Spheres, bounding boxes and BVH trees are the broad phase. They only remove pairs that cannot touch.
- An exact narrow phase gives the result for each remaining pair.
- An allowed pair (for example, jaw plates on the clamped object) does not count as a contact.
- A clearance margin grows each obstacle. Then any part closer than the margin is a contact.

### Path planning

- `JointLinearPlanner` interpolates in joint space. It can check each sample for collision.
- `TrajectorySampler` previews the stored joint coordinates linearly, like the default discrete segment check. It does not choose a different turn for a rotary joint or wrap a linear axis. If you unwrap waypoints, do so before validation.
- `CartesianLinearPathPlanner` moves the TCP on a straight line. It solves IK at each sample.
- `SamplingPlanner` finds a path around obstacles. RRT-Connect is the default. PRM* is also available.
- CHOMP-lite smooths a path after planning. It keeps each changed segment collision-free.
- `IndustrialMotionPlanner` runs mixed PTP, LIN and CIRC programs.

### Constraints and timing

- Path constraints limit the TCP position and orientation during a plan.
- The TOTG retimer adds time to a path. It obeys the velocity and acceleration limit of each joint.

### Groups and mobile bases

- A planning group plans only the selected joints. The other joints stay at the start values.
- Holonomic SE(2) mobility adds base x, y and yaw to the sampling space.
- Holonomic SE(3) mobility adds x, y, z, roll, pitch and yaw for a free-flyer.
- Legged gait uses a duty factor schedule. Motus checks the static stability margin (SSM) of each step.

### Assembly search and replay

See the [assembly example](#assembly-planning) for the shipped plan. During live search,

1. The planner finds a build order for the members.
2. For each member, it plans pick, carry, place and walk motions.
3. A replay checks every motion with the same Motus collision check.

Experimental options are off by default:

- The [structural check](docs/structural-analysis.md) screens candidate build stages for support, deflection and stress. During confirmation it samples robot postures and accounts for the moment caused by the offset between the clamp and the centre of mass.
- Certified segments prove that a motion between two samples has no robot-to-environment contact.
- TAMP search aids change the order in which the planner tries candidates. The planner still confirms each kept choice.

## Algorithms and references

Canonical detail (API, units, failure codes): [docs/METHODS.md](docs/METHODS.md). BibTeX: [docs/REFERENCES.bib](docs/REFERENCES.bib).

<details>
<summary><strong>Method catalog</strong> — area, behavior, citations (click to expand)</summary>

| Area | What Motus does | References |
|------|-----------------|------------|
| URDF / xacro | In-process xacro subset → kinematic tree (`LoadTreeXacro`) | [docs/urdf-import.md](docs/urdf-import.md) |
| Joint LIN | Free-space joint interpolation + optional collision | Deterministic managed |
| Cartesian LIN | TCP-linear path, IK per sample | Deterministic managed |
| PoE FK / numerical IK | Modern Robotics screws + body Jacobian for URDF serial | Lynch & Park, *Modern Robotics* |
| TOTG retime | Managed TOPP-RA-style retiming (`RetimerAlgorithm.Totg`) | Pham & Pham 2018, DOI [10.1109/TRO.2018.2819195](https://doi.org/10.1109/TRO.2018.2819195) |
| Path constraints | MoveIt-shaped position/orientation checks | Sucan et al. 2012, DOI [10.1109/MRA.2012.2205651](https://doi.org/10.1109/MRA.2012.2205651) |
| RRT-Connect | Default sampling (managed; native OMPL optional) | Kuffner & LaValle, ICRA 2000; [OMPL](https://ompl.kavrakilab.org/) |
| PRM* | Managed roadmap sampling | Karaman & Frazzoli 2011, DOI [10.1177/0278364911406761](https://doi.org/10.1177/0278364911406761) |
| CHOMP-lite | Post-process smoother | Zucker et al. 2013, DOI [10.1177/0278364913488805](https://doi.org/10.1177/0278364913488805) |
| Stewart / Gough | Leg-length IK/FK, stroke-space collision/RRT (`Family=stewart`, **meters**) | Merlet; Dasgupta & Mruthyunjaya — see METHODS |
| Group / tree planning | `PlanningGroup` / `GroupMap` over named drivers | Kinematic-tree ADRs / METHODS |
| Holonomic SE(2) | Base x/y/yaw appended to sampling | LaValle, *Planning Algorithms* (2006) |
| Legged gait | Duty-cycle gait + SSM validation (`Family=legged`, **radians**) | Lynch & Park; Song & Waldron; McGhee & Frank — see METHODS |

</details>

## Context: attach, groups, SRDF

```csharp
var ctx = PlanningContext.Create(robot, scene)
    .Attach("workpiece", workpieceBox, tcpLocalFrame)
    .ForGroup(SrdfLoader.LoadGroups("robot.srdf")[0]);

var checker = CollisionCheckerFactory.Create(robot, attached: ctx.Attached);
var result = SamplingPlanner.Create(checker).Plan(
    new PlanningRequest(robot, start, goal, ctx.ToPlanningOptions()));
```

Non-group joints stay locked at the start configuration.

## Units & export

Internal units: **radians**, **seconds**, **meters** (`Motus.Core.Units` for °↔rad). Stewart configurations are **meters** (leg stroke); legged joints are **radians**.

`TrajectoryExport.ToJson` emits the **PlanBundle** contract for Grasshopper and control adapters:

- `contractVersion` / `exportVersion` — schema compatibility
- `units`, `frameConvention` — semantics
- `diagnostics` — machine-readable planner messages
- `provenance` — optional `plannerId`, seed, settings hash

Additive optional fields are safe; removing/renaming fields requires a major `contractVersion` bump.

## Build & test

Requires .NET 9+ SDK to open the `.slnx`; libraries target `net8.0`.

```bash
dotnet build Motus.NET.slnx
dotnet test Motus.NET.slnx
```

Optional native library:

```bash
cmake -S native -B native/build -DMOTUS_USE_OMPL=ON -DMOTUS_USE_FCL=ON
cmake --build native/build
# Linux: export LD_LIBRARY_PATH=native/build
```

Benchmarks: `benchmarks/Motus.Benchmarks` (BenchmarkDotNet).

### Shipped bamboo-truss plan (viewer)

The viewer embeds a pre-computed default plan (`src/Motus.Construction/Bamboo/BambooTrussDefaultPlan.json`). The
planner is a sampling search over dense collision checks, and last-ulp differences between platform math
libraries (glibc / Windows CRT / Apple libm) can lead it to a different, equally valid plan. So:

- **Linux x64 is the reference platform**: there the live plan must match the shipped plan structurally (same keys,
  labels, modes, grasp sites; numbers within 1e-6). Regenerate on Linux x64 with
  `BAMBOO_TRUSS_WRITE_PLAN=1 dotnet test tests/Motus.Core.Tests --filter ShippedDefaultPlan_IsIdenticalToLivePlanning`.
- **Every platform** checks that the shipped plan loads, builds all 7 members PTP-only and replays Motus
  collision-clear, and that its own live plan is complete and collision-clear.

### 3×3 gridshell dome example (experimental)

The file `tests/fixtures/gridshell_dome3x3/dome3x3.site.json` is a `BambooTrussLayout.Site` in JSON. It has 16 nodes,
24 canes, 12 anchors and one stock spot for each cane. The two canes at the start corner P00 use the site stock.
Load it with `JsonSerializer.Deserialize<BambooTrussLayout.Site>`. It is example data. The `bamboo_icd` fixture and
the Warren defaults do not change.

To build the dome and check it, do the steps that follow (Linux x64, approximately 40–50 min on 8 cores):

1. Run `MOTUS_DOME_BUILD=1 dotnet test tests/Motus.Core.Tests -c Release --filter Dome3x3_Example_BuildsComplete_ReplaysAndIsClear`.
2. Make sure that the test passes. The test uses `AnchorWalks`, `LandPrecheck`, `ConstrainedFirst` and `MaxRejected = 250`.
   It makes sure that the search places 24/24, that a fresh planner builds the same order, and that the 2 mm scan is clear.

Without `MOTUS_DOME_BUILD=1` the test does nothing. The default test suite does not build the dome.

## Releases

Tag `vX.Y.Z` → [release workflow](.github/workflows/release.yml) builds, tests, packs, publishes to [nuget.org](https://www.nuget.org/profiles/lasaths), and creates a GitHub Release.

Changelog: [CHANGELOG.md](CHANGELOG.md). See [NuGet](https://www.nuget.org/profiles/lasaths) for published versions. The next package version is set in `Directory.Build.props` and `motus-net.version`. Merging a branch does not publish packages; only a version tag does.

## Safety

Motus does **not** command physical robots. Presets and URDF imports are planning defaults — verify limits and calibration before hardware use. See [docs/safety.md](docs/safety.md).

See [AI Assistance and Transparency](#ai-assistance-and-transparency) for the voluntary disclosure of AI-assisted development.

## Attribution

- Managed RRT-Connect implements Kuffner & LaValle (ICRA 2000). Native path uses [OMPL](https://ompl.kavrakilab.org/) (BSD-3-Clause) when built.
- Robot presets are approximate public-datasheet values for planning/visualization only.

### AI Assistance and Transparency

Motus.NET has been developed with the assistance of generative artificial intelligence (AI), including large language models (LLMs), for software architecture, source code generation, algorithm implementation, refactoring, debugging, testing, and technical documentation.

The project maintainers retain responsibility for the final implementation, technical decisions, and maintenance of the software. AI-generated contributions are subject to the same review, testing, and validation requirements as human-authored contributions.

The use of AI does not constitute independent verification, certification, or a guarantee of correctness, reliability, or safety. Users must independently validate the software and its outputs before deployment, particularly in physical robotic systems and safety-critical applications.

This disclosure is provided voluntarily in the interest of transparency, accountability, and responsible AI-assisted software development, with reference to the transparency principles of [Regulation (EU) 2024/1689 (European Union Artificial Intelligence Act)](https://eur-lex.europa.eu/eli/reg/2024/1689).

The use of generative AI does not modify the project's MIT licence or the applicable licences and attribution requirements of third-party components.
