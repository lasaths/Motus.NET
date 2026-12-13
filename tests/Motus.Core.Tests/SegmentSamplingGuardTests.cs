using Motus.Geometry;
using Motus.OMPL.NET;
using Motus.Presets;

namespace Motus.Core.Tests;

public sealed class SegmentSamplingGuardTests
{
    [Fact]
    public void DefaultSamplerPreservesOrderedInteriorAndEndpointSamples()
    {
        var samples = new List<double[]>();
        var recorder = new RecordingChecker(state =>
        {
            samples.Add(state.Positions);
            return true;
        });

        Assert.True(Check(recorder, Q(-1, 0), Q(1, 0.125), 0.5));
        Assert.Equal([-1, -0.5, 0, 0.5, 1], samples.Select(q => q[0]));
        Assert.Equal([0, 0.03125, 0.0625, 0.09375, 0.125], samples.Select(q => q[1]));
    }

    [Fact]
    public void DefaultSamplerStopsAtAnInteriorCollision()
    {
        var recorder = new RecordingChecker(state => Math.Abs(state.Positions[0]) > 0.1);

        Assert.False(Check(recorder, Q(-1), Q(1), 0.25));
        Assert.Equal(5, recorder.StateChecks);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(-1)]
    public void FiniteNonpositiveStepRetainsHistoricalResolution(double step)
    {
        var recorder = new RecordingChecker();

        Assert.True(Check(recorder, Q(0), Q(0.002), step));
        Assert.Equal(3, recorder.StateChecks);
    }

    [Theory]
    [InlineData(double.NaN)]
    [InlineData(double.PositiveInfinity)]
    [InlineData(double.NegativeInfinity)]
    [InlineData(double.Epsilon)]
    [InlineData(1e-10)]
    public void InvalidOrExcessiveStepCountDoesNotReachStateChecker(double step)
    {
        var recorder = new RecordingChecker();

        Assert.False(Check(recorder, Q(-1), Q(1), step));
        Assert.Equal(0, recorder.StateChecks);
    }

    [Theory]
    [InlineData(double.NaN)]
    [InlineData(double.PositiveInfinity)]
    [InlineData(double.NegativeInfinity)]
    public void NonFiniteEndpointDoesNotReachStateChecker(double value)
    {
        var recorder = new RecordingChecker();

        Assert.False(Check(recorder, Q(0), Q(value), 0.1));
        Assert.False(Check(recorder, Q(value), Q(0), 0.1));
        Assert.Equal(0, recorder.StateChecks);
    }

    [Fact]
    public void UnequalAxisCountsAreRejectedInBothDirections()
    {
        var recorder = new RecordingChecker();

        Assert.False(Check(recorder, Q(0), Q(0, 0), 0.1));
        Assert.False(Check(recorder, Q(0, 0), Q(0), 0.1));
        Assert.Equal(0, recorder.StateChecks);
    }

    [Fact]
    public void OverflowingDeltaOrInterpolatedSumDoesNotReachStateChecker()
    {
        var recorder = new RecordingChecker();
        var extreme = BitConverter.Int64BitsToDouble(0x7fd5f81da70eb01bL);
        var delta = double.MaxValue - extreme;
        Assert.True(double.IsFinite(delta));
        Assert.True(double.IsPositiveInfinity(extreme + delta));

        Assert.False(Check(recorder, Q(-double.MaxValue), Q(double.MaxValue), double.MaxValue));
        Assert.False(Check(recorder, Q(extreme), Q(double.MaxValue), double.MaxValue));
        Assert.Equal(0, recorder.StateChecks);
    }

    [Fact]
    public void BudgetBoundaryNeverCoarsensTheRequestedStep()
    {
        var recorder = new RecordingChecker(probeLimit: 65_538);

        Assert.True(Check(recorder, Q(0), Q(65_536), 1));
        Assert.Equal(65_537, recorder.StateChecks);
        Assert.False(Check(recorder, Q(0), Q(65_537), 1));
        Assert.Equal(65_537, recorder.StateChecks);
    }

    [Fact]
    public void ZeroAxisFixedBodySegmentStillChecksItsEndpoints()
    {
        var recorder = new RecordingChecker();

        Assert.True(Check(recorder, Q(), Q(), 0.1));
        Assert.Equal(2, recorder.StateChecks);
    }

    [Fact]
    public void TreeCheckerStillDetectsInteriorSelfCollisionAndDoesNotAcceptInfiniteStep()
    {
        var checker = TreeSelfCollisionTests.Checker(0);
        var scene = new CollisionScene();
        var a = Q(-Math.PI / 2, Math.PI);
        var b = Q(Math.PI / 2, Math.PI);
        Assert.True(checker.IsCollisionFree(a, scene), checker.LastHit);
        Assert.True(checker.IsCollisionFree(b, scene), checker.LastHit);

        Assert.False(checker.SegmentCollisionFree(a, b, scene, 0.05));
        Assert.Equal("arm2 vs base", checker.LastHit);
        var allowed = new CollisionScene(allowedPairs: [("arm2", "base")]);
        Assert.True(checker.SegmentCollisionFree(a, b, allowed, 0.05), checker.LastHit);
        Assert.False(checker.SegmentCollisionFree(a, b, scene, double.PositiveInfinity));
    }

    [Theory]
    [InlineData("sphere")]
    [InlineData("mesh")]
    [InlineData("robot-mesh")]
    [InlineData("fcl-fallback")]
    public void SerialBackendsRequireTheirKnownAxisCount(string backend)
    {
        var preset = PresetLoader.LoadByModelName("UR5e");
        var robot = new RobotModel(preset);
        ICollisionChecker checker = backend switch
        {
            "sphere" => new SphereCollisionChecker(preset),
            "mesh" => new MeshCollisionChecker(preset),
            "robot-mesh" => new RobotMeshCollisionChecker(robot),
            // No link geometry means the FCL wrapper uses its managed fallback even when FCL is installed.
            "fcl-fallback" => new FclCollisionChecker(robot),
            _ => throw new ArgumentOutOfRangeException(nameof(backend))
        };
        try
        {
            var home = Q(0, -Math.PI / 2, Math.PI / 2, 0, Math.PI / 2, 0);
            Assert.True(Check(checker, home, home, 0.05));
            Assert.False(Check(checker, Q(0, 0, 0, 0, 0), Q(0, 0, 0, 0, 0), 0.05));
            Assert.False(Check(checker, Q(0, 0, 0, 0, 0, 0, 0), Q(0, 0, 0, 0, 0, 0, 0), 0.05));
            Assert.False(Check(checker, home, home, double.PositiveInfinity));
        }
        finally
        {
            (checker as IDisposable)?.Dispose();
        }
    }

    [Fact]
    public void StewartRejectsMismatchedLegCountBeforeAttemptingFk()
    {
        var robot = StewartRobot.CreateClassic();
        var checker = new StewartCollisionChecker(robot.Platform);
        Assert.False(Check(checker, Q(0.3), Q(0.4), 0.05));
    }

    [Fact]
    public void AttachedWrappersDoNotForwardMalformedEdgesToCustomChecker()
    {
        var inner = new RecordingChecker();
        var preset = PresetLoader.LoadByModelName("UR5e");
        var attached = new AttachAwareCollisionChecker(inner, new DhForwardKinematics(preset),
            preset.BaseFrame, preset.ToolFrame, []);
        var fixedBase = new BaseFrameAttachCollisionChecker(inner, [], preset.BaseFrame);

        Assert.False(Check(attached, Q(-1), Q(1), 1e-10));
        Assert.False(Check(fixedBase, Q(0), Q(double.NaN), 0.05));
        Assert.Equal(0, inner.StateChecks);
    }

    [Fact]
    public void FreeFlyerFixedPoseStillChecksValidEmptyConfigurationButRejectsInvalidInputs()
    {
        var checker = new FreeFlyerHullCollisionChecker(0.1);
        Assert.True(Check(checker, Q(), Q(), 0.05));
        Assert.False(Check(checker, Q(), Q(0), 0.05));
        Assert.False(Check(checker, Q(), Q(), double.NaN));
    }

    [Fact]
    public void MappedSpherePlanningKeepsAValidSubsetAndItsNonzeroLockedWrist()
    {
        var robot = PresetLoader.LoadRobotModelByName("UR5e");
        var checker = new SphereCollisionChecker(robot.Preset);
        var from = Q(0, -Math.PI / 2, Math.PI / 2, 0, Math.PI / 2, 0.45);
        var to = Q(0.35, -1.1, 1.4, 0.15, 1.0, 0.9);
        var map = new JointIndexMap([0, 1, 2, 3, 4], [5]);

        var result = PlanMapped(robot, checker, from, to, map, new CollisionScene());

        Assert.True(result.Success, string.Join("; ", result.Errors));
        Assert.All(result.Trajectory!.Points, point => Assert.Equal(0.45, point.JointState.Positions[5]));
        Assert.Equal(to.Positions[0], result.Trajectory.Points[^1].JointState.Positions[0], 9);
    }

    [Fact]
    public void MappedSpherePlanningNeverChecksAFullLengthPermutationAsRawAngles()
    {
        var robot = PresetLoader.LoadRobotModelByName("UR5e");
        var checker = new SphereCollisionChecker(robot.Preset);
        var from = Q(0, -Math.PI / 2, Math.PI / 2, 0, Math.PI / 2, 0.45);
        var to = Q(0.35, -1.1, 1.4, 0.15, 1.0, 0.9);
        var map = new JointIndexMap([5, 4, 3, 2, 1, 0], []);
        var rawFrom = map.ExtractGroupPositions(from);
        var misplacedLink = new DhForwardKinematics(robot.Preset).ComputeLinkOrigins(rawFrom, robot.Preset.BaseFrame.Frame)[^1];
        var scene = new CollisionScene([CollisionObject.Sphere("raw-order-only block", misplacedLink, 0.02)]);
        Assert.True(checker.IsCollisionFree(rawFrom, new CollisionScene()));
        Assert.True(checker.SegmentCollisionFree(from, to, scene, 0.05));
        Assert.False(checker.IsCollisionFree(rawFrom, scene));

        var result = PlanMapped(robot, checker, from, to, map, scene);

        Assert.True(result.Success, string.Join("; ", result.Errors));
        var points = result.Trajectory!.Points;
        Assert.Equal(from.Positions, points[0].JointState.Positions);
        Assert.Equal(to.Positions, points[^1].JointState.Positions);
        for (var i = 1; i < points.Count; i++)
            Assert.True(checker.SegmentCollisionFree(points[i - 1].JointState, points[i].JointState, scene, 0.05));
    }

    private static PlanningResult PlanMapped(
        RobotModel robot, SphereCollisionChecker checker, JointState from, JointState to,
        JointIndexMap map, CollisionScene scene) =>
        SamplingPlanner.Create(checker, new SamplingPlannerOptions
        {
            PreferManaged = true, MaxIterations = 300, StepRadians = 0.12, GoalBias = 1, RandomSeed = 3
        }).Plan(new PlanningRequest(robot, from, to, new PlanningOptions
        {
            CollisionChecker = checker, CollisionScene = scene, GroupMap = map, MaxJointStepRadians = 0.05
        }));

    private static JointState Q(params double[] values) => new(values);

    private static bool Check(ICollisionChecker checker, JointState a, JointState b, double step) =>
        checker.SegmentCollisionFree(a, b, new CollisionScene(), step);

    private sealed class RecordingChecker(Func<JointState, bool>? isFree = null, int probeLimit = 12)
        : IBaseFrameCollisionChecker
    {
        public int StateChecks { get; private set; }

        public bool IsCollisionFree(JointState state, CollisionScene scene) =>
            ++StateChecks <= probeLimit && (isFree?.Invoke(state) ?? true);

        public bool IsCollisionFree(JointState state, CollisionScene scene, BaseFrame baseFrame) =>
            IsCollisionFree(state, scene);
    }
}
