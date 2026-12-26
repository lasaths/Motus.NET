using Motus.Construction.Structures;
using Motus.Core;
using Motus.Geometry;
using Motus.OMPL.NET;

namespace Motus.Core.Tests;

/// <summary>Opt-in structural feasibility through the existing planner and trajectory validator interfaces.</summary>
public class StructuralFeasibilityCheckerTests
{
    const double E = 12e9;
    static readonly FrameSection Tube = FrameSection.Tube(E, E / 2.6, 700, 0.03, 0.005);

    static TreeForwardKinematics Arm()
    {
        var links = new[] { new KinematicLink("base"), new KinematicLink("upper"), new KinematicLink("fore") };
        var joints = new[]
        {
            new KinematicJoint("j1", KinematicJointType.Revolute, 0, 1, 0, 0, 0.1, 0, 0, 0, 0, 1, 0, -3, 3, null, 0, null),
            new KinematicJoint("j2", KinematicJointType.Revolute, 1, 2, 0.3, 0, 0, 0, 0, 0, 0, 1, 0, -3, 3, null, 1, null),
        };
        return new TreeForwardKinematics(new KinematicTree("arm", links, joints, 0, new[] { 0, 1 }));
    }

    static readonly LinkMass[] Masses = { new("base", 2.0, 0, 0, 0.05), new("upper", 1.5, 0.15, 0, 0), new("fore", 1.0, 0.15, 0, 0) };
    static readonly RobotAttachment At = new("AB", 0.6, Transforms.Identity());
    static readonly RobotModel Robot = new(new RobotPreset { AxisCount = 2, JointLimits = new[] { new JointLimit(-3, 3), new JointLimit(-3, 3) } });

    sealed class AlwaysFree : ICollisionChecker
    {
        public int Calls;
        public bool IsCollisionFree(JointState state, CollisionScene scene) { Interlocked.Increment(ref Calls); return true; }
    }

    sealed class BaseRecorder : IBaseFrameCollisionChecker
    {
        public readonly List<(CollisionScene Scene, BaseFrame Base)> Calls = new();
        public bool IsCollisionFree(JointState state, CollisionScene scene) => throw new InvalidOperationException();
        public bool IsCollisionFree(JointState state, CollisionScene scene, BaseFrame baseFrame) { lock (Calls) Calls.Add((scene, baseFrame)); return true; }
    }

    static PlanningResult Plan(ICollisionChecker checker, double[] start, double[] goal) =>
        new JointLinearPlanner().Plan(new PlanningRequest(Robot, new JointState(start), new JointState(goal),
            new PlanningOptions { CollisionChecker = checker, CollisionScene = new CollisionScene(), MaxJointStepRadians = 0.1 }));

    static double PeakTranslation(PreparedFrame f, double q1) =>
        StructureMountedRobot.Evaluate(f, Arm(), Masses, new[] { q1, 0.0 }, At).Solution!.MaxTranslationM;

    static double PeakStress(PreparedFrame f, double q1) =>
        StructureMountedRobot.Evaluate(f, Arm(), Masses, new[] { q1, 0.0 }, At).Solution!.MaxStressPa;

    [Fact]
    public void WithoutLimits_ThePlanIsUnchanged()
    {
        var f = PreparedFrame.Prepare(LinearFrameTests.Cantilever(2.0, Tube));
        var plain = Plan(new AlwaysFree(), new[] { -1.5, 0.0 }, new[] { 1.5, 0.0 });
        var inner = new AlwaysFree();
        var structural = new StructuralFeasibilityChecker(inner, f, Arm(), Masses, At);
        var withStructure = Plan(structural, new[] { -1.5, 0.0 }, new[] { 1.5, 0.0 });
        Assert.True(plain.Success && withStructure.Success);
        Assert.Equal(plain.Trajectory!.Points.Select(p => p.JointState.Positions), withStructure.Trajectory!.Points.Select(p => p.JointState.Positions));
        Assert.True(structural.Checks > 0);
        Assert.Equal(structural.Checks, inner.Calls);
        Assert.Equal(0, structural.StructuralRejects);
    }

    [Fact]
    public void DeflectionLimit_RejectsTheGoal_AndThePathThroughTheHeavyPosture()
    {
        var f = PreparedFrame.Prepare(LinearFrameTests.Cantilever(2.0, Tube));
        // The arm straight out along +X (q1 = 0) gives the largest moment and the largest deflection.
        double low = PeakTranslation(f, -1.5), high = PeakTranslation(f, 0.0);
        Assert.True(high > low);
        var limit = (low + high) / 2;
        var o = new TrajectoryCheckOptions { Coupling = new CouplingOptions { MaxTranslationM = limit } };

        var checker = new StructuralFeasibilityChecker(new AlwaysFree(), f, Arm(), Masses, At, o);
        var toGoal = Plan(checker, new[] { -1.5, 0.0 }, new[] { 0.0, 0.0 });
        Assert.False(toGoal.Success);
        Assert.Contains("translation", checker.LastFailure);

        // Both ends are light postures; the straight joint path sweeps through q1 = 0.
        var through = new StructuralFeasibilityChecker(new AlwaysFree(), f, Arm(), Masses, At, o);
        Assert.True(through.IsCollisionFree(new JointState(new[] { -1.5, 0.0 }), new CollisionScene()));
        Assert.True(through.IsCollisionFree(new JointState(new[] { 1.5, 0.0 }), new CollisionScene()));
        var swept = Plan(through, new[] { -1.5, 0.0 }, new[] { 1.5, 0.0 });
        Assert.False(swept.Success);
        Assert.True(through.StructuralRejects > 0);
    }

    [Fact]
    public void SamplingPlanner_FindsAPathThatKeepsDeflectionAndStressUnderTheLimit()
    {
        var f = PreparedFrame.Prepare(LinearFrameTests.Cantilever(2.0, Tube));
        // Same-side query: both ends stay light, the straight joint path clips the loaded band.
        double[] start = [-1.5, 1.5], goal = [-1.0, -1.5];
        var startD = Peak(f, start); var goalD = Peak(f, goal);
        var mid = new[] { (start[0] + goal[0]) / 2, (start[1] + goal[1]) / 2 };
        var midD = Peak(f, mid);
        Assert.True(midD.TranslationM > startD.TranslationM && midD.TranslationM > goalD.TranslationM);
        Assert.True(midD.StressPa > startD.StressPa && midD.StressPa > goalD.StressPa);
        var deflectionLimit = (Math.Max(startD.TranslationM, goalD.TranslationM) + midD.TranslationM) / 2;
        var stressLimit = (Math.Max(startD.StressPa, goalD.StressPa) + midD.StressPa) / 2;
        Assert.True(startD.TranslationM <= deflectionLimit && goalD.TranslationM <= deflectionLimit);
        Assert.True(midD.TranslationM > deflectionLimit);
        var options = new TrajectoryCheckOptions
        {
            Coupling = new CouplingOptions { MaxTranslationM = deflectionLimit, MaxStressPa = stressLimit }
        };

        var linear = new StructuralFeasibilityChecker(new AlwaysFree(), f, Arm(), Masses, At, options);
        Assert.True(linear.IsCollisionFree(new JointState(start), new CollisionScene()));
        Assert.True(linear.IsCollisionFree(new JointState(goal), new CollisionScene()));
        Assert.False(Plan(linear, start, goal).Success);

        var checker = new StructuralFeasibilityChecker(new AlwaysFree(), f, Arm(), Masses, At, options);
        var planned = Sample(checker, start, goal, 4000);
        Assert.True(planned.Success, string.Join("; ", planned.Errors));
        Assert.True(checker.StructuralRejects > 0, "the planner must reject at least one over-limit sample");

        var path = planned.Trajectory!.Points.Select(p => p.JointState.Positions.ToArray()).ToList();
        var replay = StructureTrajectoryValidator.Validate(f, Arm(), Masses, path, At, options);
        Assert.True(replay.AllValid, $"replay failed at sample {replay.FirstFailure}");
        Assert.All(replay.Samples, s =>
        {
            Assert.True(s.MaxTranslationM <= deflectionLimit);
            Assert.True(s.MaxStressPa <= stressLimit);
        });
        Assert.Contains(path, q => q[1] < 0);

        var wall = new StructuralFeasibilityChecker(new AlwaysFree(), f, Arm(), Masses, At,
            new TrajectoryCheckOptions { Coupling = new CouplingOptions { MaxTranslationM = (PeakTranslation(f, -1.5) + PeakTranslation(f, 0.0)) / 2 } });
        Assert.True(wall.IsCollisionFree(new JointState(new[] { -1.5, 0.0 }), new CollisionScene()));
        Assert.True(wall.IsCollisionFree(new JointState(new[] { 1.5, 0.0 }), new CollisionScene()));
        Assert.False(Sample(wall, [-1.5, 0.0], [1.5, 0.0], 800).Success);
    }

    static PlanningResult Sample(ICollisionChecker checker, double[] start, double[] goal, int iterations) =>
        new SamplingPlanner(Robot.Preset, new SamplingPlannerOptions
        {
            PlannerId = SamplingPlannerId.RrtConnect, PreferManaged = true,
            StepRadians = 0.2, MaxIterations = iterations, RandomSeed = 7
        }).Plan(new PlanningRequest(Robot, new JointState(start), new JointState(goal),
            new PlanningOptions { CollisionChecker = checker, CollisionScene = new CollisionScene(), MaxJointStepRadians = 0.1 }));

    static (double TranslationM, double StressPa) Peak(PreparedFrame f, double[] q)
    {
        var s = StructureMountedRobot.Evaluate(f, Arm(), Masses, q, At).Solution!;
        return (s.MaxTranslationM, s.MaxStressPa);
    }

    [Fact]
    public void BaseFrameInner_GetsTheDeformedBase_AndTheStructureScene()
    {
        var f = PreparedFrame.Prepare(LinearFrameTests.Cantilever(2.0, Tube));
        var inner = new BaseRecorder();
        var checker = new StructuralFeasibilityChecker(inner, f, Arm(), Masses, At,
            new TrajectoryCheckOptions { MemberRadiusM = 0.03, CapsulesPerMember = 3 });
        var wall = CollisionObject.Sphere("wall", new Frame(5, 0, 0), 0.1);
        Assert.True(checker.IsCollisionFree(new JointState(new[] { 0.3, -0.6 }), new CollisionScene(new[] { wall }), BaseFrame.Identity));
        var r = StructureMountedRobot.Evaluate(f, Arm(), Masses, new[] { 0.3, -0.6 }, At);
        var (scene, b) = inner.Calls.Single();
        Assert.Equal(r.RobotBase![11], b.Frame.Z, 12);
        Assert.True(b.Frame.Z < 0, "the base sits on the sagging member");
        Assert.Equal(4, scene.Objects.Count);
        Assert.Contains(scene.Objects, x => x.Name == "wall");
    }

    [Fact]
    public void CoreTrajectoryValidator_UsesTheDecorator()
    {
        var f = PreparedFrame.Prepare(LinearFrameTests.Cantilever(2.0, Tube));
        var plan = Plan(new AlwaysFree(), new[] { -1.5, 0.0 }, new[] { 0.0, 0.0 });
        var limit = (PeakTranslation(f, -1.5) + PeakTranslation(f, 0.0)) / 2;
        var strict = new StructuralFeasibilityChecker(new AlwaysFree(), f, Arm(), Masses, At,
            new TrajectoryCheckOptions { Coupling = new CouplingOptions { MaxTranslationM = limit } });
        var loose = new StructuralFeasibilityChecker(new AlwaysFree(), f, Arm(), Masses, At);
        var v = new TrajectoryValidator();
        Assert.True(v.Validate(plan.Trajectory!, new TrajectoryValidationOptions { CollisionChecker = loose, CollisionScene = new CollisionScene() }).IsValid);
        Assert.False(v.Validate(plan.Trajectory!, new TrajectoryValidationOptions { CollisionChecker = strict, CollisionScene = new CollisionScene() }).IsValid);
    }

    [Fact]
    public void RequiredGeometryRejectsRigidFallback()
    {
        var f = PreparedFrame.Prepare(LinearFrameTests.Cantilever(2, Tube));
        var options = new TrajectoryCheckOptions { RequireDeformedStructure = true, MemberRadiusM = 0.03 };
        Assert.Throws<ArgumentException>(() => new StructuralFeasibilityChecker(new AlwaysFree(), f, Arm(), Masses, At, options));
        Assert.Throws<ArgumentException>(() => new StructuralFeasibilityChecker(new BaseRecorder(), f, Arm(), Masses, At,
            options with { MemberRadiusM = 0 }));
    }

    [Fact]
    public void RefinedSamplesCheckGripAndActuatorEffort()
    {
        var f = PreparedFrame.Prepare(LinearFrameTests.Cantilever(2, Tube));
        var options = new TrajectoryCheckOptions
        {
            MaxDriverStep = 0.1, MaxDriverEffort = new[] { 0.0, 0.0 },
            GripCapacities = new[] { new GripCapacity(1, 1) }
        };
        var path = new[] { new[] { -0.5, 0.0 }, new[] { 0.5, 0.0 } };
        var report = StructureTrajectoryValidator.Validate(f, Arm(), Masses, path, At, options);
        Assert.Equal(11, report.Samples.Count);
        Assert.False(report.AllValid);
        Assert.Contains(report.Samples[5].Failures, x => x.Contains("grip 0"));
        Assert.Contains(report.Samples[5].Failures, x => x.Contains("driver 0"));
    }

    [Fact]
    public void LocalContactPreservesOtherBodiesAndReplacesOnlyDeclaredProxies()
    {
        var f = PreparedFrame.Prepare(LinearFrameTests.Cantilever(2, Tube));
        var scene = new CollisionScene(new[] { CollisionObject.Sphere("old", new Frame(1, 0, 0), 0.1),
            CollisionObject.Sphere("wall", new Frame(5, 0, 0), 0.1) });
        var result = StructureTrajectoryValidator.DeformedScene(f, f.SelfWeight!, new TrajectoryCheckOptions {
            MemberRadiusM = 0.03, StaticScene = scene, RigidMemberObjects = new HashSet<string> { "old" },
            AllowedContacts = new[] { ("jaw", "AB", 1) }
        });
        Assert.DoesNotContain(result.Objects, obj => obj.Name == "old");
        Assert.Contains(result.Objects, obj => obj.Name == "wall");
        Assert.True(result.IsPairAllowed("jaw", "structure:AB:1"));
        Assert.False(result.IsPairAllowed("elbow", "structure:AB:1"));
        Assert.False(result.IsPairAllowed("jaw", "structure:AB:2"));
    }
}
