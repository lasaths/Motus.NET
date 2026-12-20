# Structural and assembly dependencies

This inventory describes master at `4a213ab`. Keep both logical modules in
[Motus.Construction](../../src/Motus.Construction/Motus.Construction.csproj)
while separating responsibilities. Preserve existing namespaces and package identity.
See [ADR 0005](../adr/0005-structural-design-boundaries.md).

## Public declarations under Structures

| Proposed responsibility | Existing types |
| --- | --- |
| Motus.Structures model and solve | FrameDofs, FrameStatus, FrameNode, FrameSection, FrameEndConnection, FrameMember, FrameSupport, FrameModel, MemberWrench, MemberPoint, MemberEndForces, FrameSolution, PreparedFrame, MatrixStorage, IFrameAnalysis, ElasticFrameAnalysis |
| Materials, verification and reporting | Evidence, PropertySource, ElasticMaterial, SectionProfile, EuropeanSections, CheckStatus, DesignCheck, DesignCriteria, FrameVerification, BucklingResult, FrameSvg |
| Stages and section studies | AssemblyStage, StagingMode, StagedFrame, SectionChoice, SectionCandidate, StageLoad, CaseCheck, SectionEvaluation, SectionStudy, SectionSearch |
| Motus.Assembly robot coupling | StageRobotPose, GripCapacity, GripStiffness, RobotGrip, GripLoad, MultiGripResult, LinkMass, RobotAttachment, CouplingOptions, StructureMountedRobotResult, StructureMountedRobot |
| Planning and trajectory checks | StructuralFeasibilityChecker, TrajectorySampleContext, StructureCollisionScope, TrajectoryCheckOptions, TrajectorySample, TrajectoryReport, StructureTrajectoryValidator |

The folder is mixed. SectionSearch constructs TreeForwardKinematics and evaluates
mounted robots. Separate pose evaluation from section enumeration before moving
the search. Split joint validation from StructuralInputs. Keep StaticEffort,
StructureMountedRobot and its grip implementation with the robot adapter.
StructuralFeasibilityChecker wraps a Core collision checker. StructureTrajectoryValidator
also uses Core and Geometry. Preserve the reported collision scope for each sample.
BambooFrameStability and PreparedFrame share FrameKernel. Keep a single kernel.

## Compatibility checks before extraction

- The packable project references Core, Geometry and Presets. Pass member loads and
  frame results across the boundary. Keep kinematics, collision and presets on
  the assembly side. Check that the solver builds without a reverse dependency.
- Viewer and Core.Tests have internal access. Compile both and run playback and
  structural tests before changing visibility. Also build Motus.Benchmarks,
  the tower1x2 fixture harness and the video deformation harness.
- Preserve the embedded name `Motus.Construction.BambooTrussDefaultPlan.json`,
  its owning assembly and BambooTrussMotion.LoadCachedDefaultPlan lookup.
  Load the existing JSON through PlanCache and compare task signatures and
  playback before and after any move. Audit serialized field and type names
  before changing contracts. This inventory does not establish round-trip compatibility.
- [Motus.Grasshopper](https://github.com/lasaths/Motus.Grasshopper/tree/dead2f1f6f308827c8972c318046f0d6db15f8a4)
  selects local projects or packages in build/MotusNetLocal.props and
  build/MotusNetPackages.props. Check GH1 MotusAssemblyComponents and AssemblyRhino,
  GH2 AssemblySite, AssemblyStructure, AssemblyPlan and AssemblyPreview, and QaSmoke
  in both modes. Keep the existing Motus.Construction reference available.

The [evidence workflow](../../.github/workflows/structural-evidence.yml) lists
source declarations, selected imports and project consumers. This text scan
cannot prove binary compatibility or detect all reflection-based consumers.
Before publishing a split, compare compiled public signatures and run an
existing consumer against the proposed packages.
