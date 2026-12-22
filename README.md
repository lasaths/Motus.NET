<p align="center">
  <img src="resources/branding/motus-readme-badge.svg" width="112" height="112" alt="Motus logo">
</p>

# Motus.NET

.NET 8 **host-agnostic** motion-planning core for robot models, FK/IK, collision checks, sampling and Cartesian planners, retiming, export, and robotic assembly planning. [Repository version](motus-net.version)

**New to Motus?** [Start with Motus.Core](src/Motus.Core/README.md) to plan and export a joint move in a .NET 8 console app with one package.

<a href="docs/media/warren_truss_dark_annotated_detailed.mp4" aria-label="Bamboo arm placing the 7 members of a Warren truss over a pit, from the shipped AssemblyPlanner plan"><img src="docs/media/warren_truss_dark_annotated_detailed.gif" alt="Bamboo arm placing the 7 members of a Warren truss over a pit, from the shipped AssemblyPlanner plan" width="100%"></a>

*The shipped `AssemblyPlanner` plan for the 7-member bamboo Warren truss (21 tasks, collision-free). This Dark studio video shows that plan. [Open the truss replay](https://lasaths.github.io/Motus.NET/bamboo-truss/) · [Explore the arm](https://lasaths.github.io/Motus.NET/bamboo/) · [UR10e + Robotiq pick and place](https://lasaths.github.io/Motus.NET/ur10e/) · [Run locally](src/Motus.Viewer/README.md).*

| Motus.NET | [Motus.Grasshopper](https://github.com/lasaths/Motus.Grasshopper) |
|-----------|-------------------------------------------------------------------|
| Versioned libraries on [nuget.org](https://www.nuget.org/profiles/lasaths) | Rhino/GH UI that calls these APIs |
| Owns math, units, Status contracts, method DOIs | Thin components and examples |

The libraries have no UI dependencies, no vendor runtime dependencies, and no live robot I/O. The optional [Motus.Viewer](src/Motus.Viewer/README.md) Blazor app runs the same libraries in the browser with bamboo-arm and truss previews. Algorithm catalog: [docs/METHODS.md](docs/METHODS.md) · citations: [docs/REFERENCES.bib](docs/REFERENCES.bib).

Motus.NET includes bundled presets (UR family) and **URDF / xacro** loaders. Analytic IK solves Universal Robots arms, and numerical IK solves generic serial chains. Parallel **Stewart** (`Family=stewart`, leg lengths in meters) and **legged** gait preview (`Family=legged`, radians) are first-class siblings of serial tip chains.

Licensed under [MIT](LICENSE).

## Contents

- [Architecture diagrams](#architecture-diagrams)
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

## Architecture diagrams

### Solution and package dependencies

```mermaid
flowchart TB
    Core["Motus.Core (models, IPlanner, PlanningContext, export)"]
    Native["Motus.Native (P/Invoke bindings & bootstrap)"]
    OmplNative["Motus.OMPL.Native (NativeOmpl P/Invoke)"]
    Geom["Motus.Geometry (FK/IK, mesh/FCL collision, LIN, Stewart, legged)"]
    Presets["Motus.Presets (JSON presets, URDF/xacro, SRDF)"]
    OmplNet["Motus.OMPL.NET (SamplingPlanner, RRT-Connect, PRM*, CHOMP-lite)"]
    Construction["Motus.Construction (AssemblyPlanner, Structures, Bamboo)"]
    Viewer["Motus.Viewer (Blazor WebAssembly app)"]

    OmplNative --> Native
    Geom --> Core
    Geom --> Native
    Presets --> Core
    Presets --> Geom
    OmplNet --> Core
    OmplNet --> Geom
    OmplNet --> Native
    OmplNet --> OmplNative
    Construction --> Core
    Construction --> Geom
    Construction --> Presets
    Viewer --> Core
    Viewer --> Geom
    Viewer --> Presets
    Viewer --> Construction
```

### End-to-end motion and assembly planning pipeline

```mermaid
flowchart LR
    subgraph Inputs["1. Model & Scene"]
        Robot["PresetLoader / UrdfRobotLoader / XacroPreprocessor"]
        Scene["CollisionScene & SrdfLoader"]
        Ctx["PlanningContext (Attach, PlanningGroup)"]
    end

    subgraph Solvers["2. Kinematics & Collision"]
        Kin["KinematicsResolver (PoE FK, Analytic/Numerical IK)"]
        Col["CollisionCheckerFactory (Mesh / Sphere / FCL / AttachAware)"]
    end

    subgraph Planners["3. Planning"]
        JLin["JointLinearPlanner"]
        CLin["CartesianLinearPathPlanner"]
        Samp["SamplingPlanner (RRT-Connect / PRM*)"]
        Ind["IndustrialMotionPlanner (PTP / LIN / CIRC)"]
        Asm["AssemblyPlanner (Motus.Construction)"]
    end

    subgraph Post["4. Post-processing & Check"]
        Smooth["PathSimplifier & ChompLiteSmoother"]
        Retime["TrajectoryRetimer (TOTG)"]
        Check["TrajectoryValidator & SegmentCertifier"]
    end

    subgraph Output["5. Export & Preview"]
        Export["TrajectoryExport.ToJson (PlanBundle) / CSV"]
        Web["Motus.Viewer (Blazor WASM)"]
    end

    Robot --> Kin
    Robot --> Col
    Scene --> Ctx
    Ctx --> Col
    Kin --> Planners
    Col --> Planners
    Planners --> Smooth
    Smooth --> Retime
    Retime --> Check
    Check --> Export
    Check --> Web
```

### Core domain, kinematics, and collision model

```mermaid
classDiagram
    class IForwardKinematics {
        <<interface>>
    }
    class IInverseKinematics {
        <<interface>>
    }
    class ICollisionChecker {
        <<interface>>
    }
    class IBaseFrameCollisionChecker {
        <<interface>>
    }
    class IPlanner {
        <<interface>>
    }
    class ITrajectoryValidator {
        <<interface>>
    }
    class IConstraintChecker {
        <<interface>>
    }

    ICollisionChecker <|-- IBaseFrameCollisionChecker
    IForwardKinematics <|.. SerialForwardKinematics
    IInverseKinematics <|.. UrAnalyticInverseKinematics
    IInverseKinematics <|.. NumericalInverseKinematics
    ICollisionChecker <|.. MeshCollisionChecker
    ICollisionChecker <|.. FclCollisionChecker
    ICollisionChecker <|.. AttachAwareCollisionChecker
    IBaseFrameCollisionChecker <|.. StructuralFeasibilityChecker
    IPlanner <|.. JointLinearPlanner
    IPlanner <|.. CartesianLinearPathPlanner
    IPlanner <|.. SamplingPlanner
    IPlanner <|.. IndustrialMotionPlanner

    PlanningContext --> RobotModel : binds
    PlanningContext --> CollisionScene : holds
    IPlanner --> Trajectory : produces
    ITrajectoryValidator --> Trajectory : checks
```

### Native interop bridge (managed default vs optional C++ OMPL and FCL)

```mermaid
flowchart LR
    subgraph Managed["Managed .NET 8 Default (no .so required)"]
        Reg["SamplingPlannerRegistry"]
        MRrt["ManagedRrtConnect & ManagedPrmStar"]
        MMesh["MeshCollisionChecker (C# BVH + exact narrow phase)"]
    end

    subgraph Interop["P/Invoke Layer"]
        NOmplPlan["NativeOmplPlanner"]
        NFcl["FclCollisionChecker"]
        Boot["NativeLibraryBootstrap & NativeSync"]
        NOmpl["Motus.OMPL.Native (NativeOmpl)"]
        NBind["Motus.Native (NativeBindings & FclNativeBindings)"]
    end

    subgraph Cpp["Optional native/ CMake Build (motus_native)"]
        Full["motus_ompl_ompl.cpp + motus_fcl_fcl.cpp (OMPL + FCL)"]
        Stub["motus_ompl_stub.cpp + motus_fcl_stub.cpp (fallback stubs)"]
    end

    Reg -->|"default"| MRrt
    Reg -->|"when native built"| NOmplPlan
    NOmplPlan --> NOmpl
    NOmpl --> Boot
    NFcl --> NBind
    NBind --> Boot
    Boot -->|"MOTUS_USE_OMPL/FCL=ON"| Full
    Boot -->|"stub build"| Stub
    MMesh -.->|"default desktop/Rhino"| Reg
```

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
| [`Motus.Core`](https://www.nuget.org/packages/Motus.Core) | Models, `IPlanner`, checks, `PlanningContext`, JSON/CSV export |
| `Motus.Geometry` | FK/IK, mesh/sphere collision, LIN and industrial motion programs |
| `Motus.OMPL.NET` | Sampling planners (managed RRT-Connect by default, native OMPL when built) |
| `Motus.Presets` | JSON presets and `UrdfRobotLoader` / xacro |
| `Motus.Native` | Optional P/Invoke to `motus_native` (OMPL and FCL) |
| `Motus.Construction` | `AssemblyPlanner`: pick, carry, place, and walk sequence for a member structure, replay-checked for collisions (experimental) |

**Rhino / desktop:** Managed planning and C# mesh collision are the default. You do not need a Linux `.so`. See [docs/rhino-host.md](docs/rhino-host.md). Stub and NuGet builds often expose only `RrtConnect` in the planner registry. Extra OMPL IDs require a full native build. Check `MotusCapabilities.Describe()`.

## Quick start

For a runnable Core-only example, see [Motus.Core quick start](src/Motus.Core/README.md#plan-and-export-a-joint-move). The example below also uses robot presets, collision checks, and sampling planners.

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

`Motus.Construction` plans how a robot builds a structure of members (nodes and member lines) on a site. It then replays the plan through Motus collision checks.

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

Pass your own `Structure`, `Site`, `Obstacles`, or `RobotUrdfXml` on `AssemblyPlanRequest`. Every field is optional. Motus.Grasshopper wraps this as the **Assembly** panel (Structure, Site, Plan, Preview).

### Structural stability and temporary-support screening flow

```mermaid
flowchart TB
    Req["AssemblyPlanRequest (Structure, Site, Obstacles, RobotUrdfXml)"]
    Search["BambooBuildSearch & BacktrackSearch (order & task search)"]
    Stage["Candidate Build Stage (placed members + robot + carried member)"]
    Frame["LinearFrame / StagedFrame / FrameBuckling (3D beam FE model)"]
    Temp["TemporarySpring & TemporarySupportOptimiser (PropRelease)"]
    Feas["StructuralFeasibilityChecker (IBaseFrameCollisionChecker)"]
    Replay["StructureTrajectoryValidator & BambooSegmentCertifier"]
    Plan["AssemblyPlan (Tasks, CollisionFree, Verdict)"]

    Req --> Search
    Search --> Stage
    Stage -->|"optional Search.Stability"| Frame
    Frame -->|"optional props"| Temp
    Temp --> Feas
    Frame --> Feas
    Feas -->|"pass / prune"| Search
    Search --> Replay
    Replay --> Plan
```

**[Structural analysis](docs/structural-analysis.md)** is optional during live build search. A 3D beam model estimates how the partially built structure bends under its own weight, the robot, and the carried member. The guide explains how to enable the checks, which loads they include, and what a passing result means. `plan.CollisionFree` reports the collision replay only.

**[Structural engineering API](docs/structures/README.md)** compares rolled steel sections, checks global and span-relative displacements, and exports deformation plots. See the [validation cases](docs/structures/validation.md) and [limitations](docs/structures/limitations.md).

The [structural development roadmap](docs/structural-development-roadmap.md) tracks the work needed to recheck reach, grip, and clearance as the structure deforms during assembly.

**[Multi-objective assembly optimisation](docs/structural-analysis.md#multi-objective-assembly-optimisation)** compares replay-checked sequences and robot paths by estimated duration, peak stress utilisation, maximum displacement, and estimated drive energy. Set `Search.Optimisation` alongside `Search.Stability` to enable it. The report includes the first feasible score, the selected cost, and the search limits reached.

## Experimental surface

The following APIs are not GA and may change: `Motus.Construction` assembly planning, aerial free-flyer (`Family=aerial`, HolonomicSE3, [docs/aerial.md](docs/aerial.md)), and humanoid (Unitree H2) and quadruped (Unitree Go2) fixtures. Tiers: [docs/supported-surface.md](docs/supported-surface.md).

## Planners

| Planner | When to use |
|---------|-------------|
| `JointLinearPlanner` | Free-space joint interpolation |
| `CartesianLinearPathPlanner` | True TCP-linear (LIN) after IK |
| `SamplingPlanner` | Obstacles — RRT-Connect, PRM*, and registry planners |
| `IndustrialMotionPlanner` | Mixed PTP, LIN, and CIRC programs |

Prefer `SamplingPlanner` with `CollisionCheckerFactory.Create` (or `GetOrCreate` for session reuse) over the obsolete `RrtConnectPlanner` wrapper.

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

Robot-independent task data (`TaskInstance`, `TaskPath`, `CoreTasks`) and sequence rules describe pick, place, walk, and relay park operations. `TaskPathValidator` checks reachability and sampled joint-space collision, and it does not execute tasks. See [docs/tasks.md](docs/tasks.md).

## Methods

This section tells what Motus does in simple words. The full table with units, failure codes, and citations is in [docs/METHODS.md](docs/METHODS.md).

### Robot models and kinematics

- `UrdfRobotLoader` reads a URDF file. It also reads a small subset of xacro.
- Motus calculates forward kinematics (FK) with the Product of Exponentials (PoE) method.
- Analytic IK solves Universal Robots arms. Numerical IK solves other serial chains with the body Jacobian.
- Stewart platforms use leg lengths in meters. Legged robots use joint angles in radians.

### Collision checks

Motus checks each pose against the robot links, the tool, attached bodies, and the scene objects.

- Spheres, bounding boxes, and BVH trees are the broad phase. They only remove pairs that cannot touch.
- An exact narrow phase gives the result for each remaining pair.
- An allowed pair (for example, jaw plates on the clamped object) does not count as a contact.
- A clearance margin grows each obstacle. Then any part closer than the margin is a contact.

### Path planning

- `JointLinearPlanner` interpolates in joint space. It can check each sample for collision.
- `TrajectorySampler` previews the stored joint coordinates linearly, like the default discrete segment check. It does not choose a different turn for a rotary joint or wrap a linear axis. If you unwrap waypoints, do so before validation.
- `CartesianLinearPathPlanner` moves the TCP on a straight line. It solves IK at each sample.
- `SamplingPlanner` finds a path around obstacles. RRT-Connect is the default. PRM* is also available.
- CHOMP-lite smooths a path after planning. It keeps each changed segment collision-free.
- `IndustrialMotionPlanner` runs mixed PTP, LIN, and CIRC programs.

### Constraints and timing

- Path constraints limit the TCP position and orientation during a plan.
- The TOTG retimer adds time to a path. It obeys the velocity and acceleration limit of each joint.

### Groups and mobile bases

- A planning group plans only the selected joints. The other joints stay at the start values.
- Holonomic SE(2) mobility adds base x, y, and yaw to the sampling space.
- Holonomic SE(3) mobility adds x, y, z, roll, pitch, and yaw for a free-flyer.
- Legged gait uses a duty factor schedule. Motus checks the static stability margin (SSM) of each step.

### Assembly search and replay

See the [assembly example](#assembly-planning) for the shipped plan. During live search:

1. The planner finds a build order for the members.
2. For each member, it plans pick, carry, place, and walk motions.
3. A replay checks every motion with the same Motus collision check.

Experimental options are off by default:

- The [structural check](docs/structural-analysis.md) screens candidate build stages for support, deflection, and stress. During replay, it samples robot postures and accounts for the moment from the offset between the clamp and the centre of mass.
- Certified segments prove that a motion between two samples has no robot-to-environment contact.
- TAMP search aids change the order in which the planner tries candidates. The planner still checks each kept choice.

## Algorithms and references

Canonical detail (API, units, failure codes): [docs/METHODS.md](docs/METHODS.md). BibTeX: [docs/REFERENCES.bib](docs/REFERENCES.bib).

<details>
<summary><strong>Method catalog</strong> — area, behavior, citations (click to expand)</summary>

| Area | What Motus does | References |
|------|-----------------|------------|
| URDF / xacro | In-process xacro subset → kinematic tree (`LoadTreeXacro`) | [docs/urdf-import.md](docs/urdf-import.md) |
| Joint LIN | Free-space joint interpolation and optional collision | Deterministic managed |
| Cartesian LIN | TCP-linear path, IK per sample | Deterministic managed |
| PoE FK / numerical IK | Modern Robotics screws and body Jacobian for URDF serial | Lynch & Park, *Modern Robotics* |
| TOTG retime | Managed TOPP-RA-style retiming (`RetimerAlgorithm.Totg`) | Pham & Pham 2018, DOI [10.1109/TRO.2018.2819195](https://doi.org/10.1109/TRO.2018.2819195) |
| Path constraints | MoveIt-shaped position/orientation checks | Sucan et al. 2012, DOI [10.1109/MRA.2012.2205651](https://doi.org/10.1109/MRA.2012.2205651) |
| RRT-Connect | Default sampling (managed, native OMPL optional) | Kuffner & LaValle, ICRA 2000, [OMPL](https://ompl.kavrakilab.org/) |
| PRM* | Managed roadmap sampling | Karaman & Frazzoli 2011, DOI [10.1177/0278364911406761](https://doi.org/10.1177/0278364911406761) |
| CHOMP-lite | Post-process smoother | Zucker et al. 2013, DOI [10.1177/0278364913488805](https://doi.org/10.1177/0278364913488805) |
| Stewart / Gough | Leg-length IK/FK, stroke-space collision/RRT (`Family=stewart`, **meters**) | Merlet, Dasgupta & Mruthyunjaya — see METHODS |
| Group / tree planning | `PlanningGroup` / `GroupMap` over named drivers | Kinematic-tree ADRs / METHODS |
| Holonomic SE(2) | Base x/y/yaw appended to sampling | LaValle, *Planning Algorithms* (2006) |
| Legged gait | Duty-cycle gait and SSM check (`Family=legged`, **radians**) | Lynch & Park, Song & Waldron, McGhee & Frank — see METHODS |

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

Internal units are **radians**, **seconds**, and **meters** (`Motus.Core.Units` converts °↔rad). Stewart configurations use **meters** (leg stroke). Legged joints use **radians**.

`TrajectoryExport.ToJson` emits the **PlanBundle** contract for Grasshopper and control adapters:

- `contractVersion` / `exportVersion` — schema compatibility
- `units`, `frameConvention` — semantics
- `diagnostics` — machine-readable planner messages
- `provenance` — optional `plannerId`, seed, settings hash

Additive optional fields are safe. Removing or renaming fields requires a major `contractVersion` bump.

### Viewer and PlanBundle export data flow

```mermaid
flowchart LR
    Traj["Trajectory & AssemblyPlan"]
    Export["TrajectoryExport.ToJson / ToCsv"]
    Bundle["PlanBundle JSON (contractVersion, units, frameConvention, diagnostics, provenance)"]
    Hosts["External Hosts (Motus.Grasshopper, control adapters)"]
    Shipped["BambooTrussDefaultPlan.json"]
    Viewer["Motus.Viewer Blazor WASM (BambooTrussViewer, BambooViewer, UrPickPlace)"]
    Pages["GitHub Pages (viewer-pages.yml)"]

    Traj --> Export
    Export --> Bundle
    Bundle --> Hosts
    Traj --> Viewer
    Shipped --> Viewer
    Viewer --> Pages
```

## Build & test

Opening the `.slnx` requires the .NET 9+ SDK. All libraries target `net8.0`.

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

The viewer embeds a pre-computed default plan (`src/Motus.Construction/Bamboo/BambooTrussDefaultPlan.json`). The planner runs a sampling search over dense collision checks. Last-ulp differences across platform math libraries (glibc, Windows CRT, Apple libm) can produce a different, equally valid plan.

- **Linux x64 is the reference platform.** There, the live plan must match the shipped plan structurally (same keys, labels, modes, and grasp sites, with numbers within 1e-6). Regenerate it on Linux x64 with `BAMBOO_TRUSS_WRITE_PLAN=1 dotnet test tests/Motus.Core.Tests --filter ShippedDefaultPlan_IsIdenticalToLivePlanning`.
- **Every platform** checks that the shipped plan loads, builds all 7 members PTP-only, and replays collision-clear. It also checks that its own live plan is complete and collision-clear.

### 3×3 gridshell dome example (experimental)

The file `tests/fixtures/gridshell_dome3x3/dome3x3.site.json` is a `BambooTrussLayout.Site` in JSON. It has 16 nodes, 24 canes, 12 anchors, and one stock spot for each cane. The two canes at the start corner P00 use the site stock. Load it with `JsonSerializer.Deserialize<BambooTrussLayout.Site>`. It is example data. The `bamboo_icd` fixture and the Warren defaults do not change.

To build the dome and check it, run these steps (Linux x64, approximately 40–50 min on 8 cores):

1. Run `MOTUS_DOME_BUILD=1 dotnet test tests/Motus.Core.Tests -c Release --filter Dome3x3_Example_BuildsComplete_ReplaysAndIsClear`.
2. Make sure that the test passes. The test uses `AnchorWalks`, `LandPrecheck`, `ConstrainedFirst`, and `MaxRejected = 250`. It checks that the search places 24/24 members, that a fresh planner builds the same order, and that the 2 mm scan is clear.

Without `MOTUS_DOME_BUILD=1`, the test does nothing. The default test suite does not build the dome.

## Releases

Tag `vX.Y.Z` triggers the [release workflow](.github/workflows/release.yml). That workflow builds, tests, packs, publishes to [nuget.org](https://www.nuget.org/profiles/lasaths), and creates a GitHub Release.

Changelog: [CHANGELOG.md](CHANGELOG.md). See [NuGet](https://www.nuget.org/profiles/lasaths) for published versions. `Directory.Build.props` and `motus-net.version` set the next package version. Merging a branch does not publish packages. Only a version tag publishes packages.

## Safety

Motus does **not** command physical robots. Presets and URDF imports are planning defaults. Check limits and calibration before hardware use. See [docs/safety.md](docs/safety.md).

See [AI Assistance and Transparency](#ai-assistance-and-transparency) for the voluntary disclosure of AI-assisted development.

## Attribution

- Managed RRT-Connect implements Kuffner & LaValle (ICRA 2000). Native path uses [OMPL](https://ompl.kavrakilab.org/) (BSD-3-Clause) when built.
- Robot presets are approximate public-datasheet values for planning and visualization only.

### AI Assistance and Transparency

Motus.NET has been developed with the assistance of generative artificial intelligence (AI), including large language models (LLMs), for software architecture, source code generation, algorithm implementation, refactoring, debugging, testing, and technical documentation.

The project maintainers retain responsibility for the final implementation, technical decisions, and maintenance of the software. AI-generated contributions are subject to the same review, testing, and validation requirements as human-authored contributions.

The use of AI does not constitute independent verification, certification, or a guarantee of correctness, reliability, or safety. Users must independently validate the software and its outputs before deployment, particularly in physical robotic systems and safety-critical applications.

This disclosure is provided voluntarily in the interest of transparency, accountability, and responsible AI-assisted software development, with reference to the transparency principles of [Regulation (EU) 2024/1689 (European Union Artificial Intelligence Act)](https://eur-lex.europa.eu/eli/reg/2024/1689).

The use of generative AI does not modify the project's MIT licence or the applicable licences and attribution requirements of third-party components.
