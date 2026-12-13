using Motus.Core;
using Motus.Geometry;
using Motus.OMPL.NET;
using Motus.Presets;

namespace Motus.Core.Tests;

public sealed class RejectedRrtSimplificationTests
{
    [Fact]
    public void ManagedPlan_DoesNotEmitAnEdgeRejectedByItsOwnSimplificationChecker()
    {
        var (robot, start, goal, scene, oracle) = Fixture();
        var checker = new RecordingChecker(oracle);
        var result = Plan(robot, start, goal, scene, checker, seed: 7);

        Assert.Contains(checker.Segments, check => check.Step == .1 && !check.Clear);
        var emittedAndRejected = result.Trajectory is { } trajectory
            ? trajectory.Points.Zip(trajectory.Points.Skip(1))
                .Count(edge => checker.Segments.Any(check => !check.Clear &&
                    check.A.AsSpan().SequenceEqual(edge.First.JointState.Positions) &&
                    check.B.AsSpan().SequenceEqual(edge.Second.JointState.Positions)))
            : 0;
        Assert.False(result.Success, $"Planner returned success with {emittedAndRejected} emitted edge(s) it rejected at its configured shortcut step.");
        Assert.Null(result.Trajectory);
        Assert.Contains(result.Messages, message => message.Code == PlanningMessageCodes.PathCollision &&
            message.Severity == PlanningMessageSeverity.Error && message.Message.Contains("collision checker rejected"));
    }

    [Theory]
    [InlineData(42)]
    [InlineData(314)]
    public void ManagedPlan_WithAcceptedShortcuts_StillReturnsClearPath(int seed)
    {
        var (robot, start, goal, scene, oracle) = Fixture();
        var checker = new RecordingChecker(oracle);
        var result = Plan(robot, start, goal, scene, checker, seed);

        Assert.True(result.Success, string.Join("; ", result.Errors));
        Assert.Contains(checker.Segments, check => check.Step == .1 && check.Clear);
        var points = result.Trajectory!.Points;
        Assert.Equal(start.Positions, points[0].JointState.Positions);
        Assert.Equal(goal.Positions, points[^1].JointState.Positions);
        Assert.All(points.Zip(points.Skip(1)), edge =>
            Assert.True(oracle.SegmentCollisionFree(edge.First.JointState, edge.Second.JointState, scene, .025)));
    }

    [Fact]
    public void PublicSimplifier_ThrowsInsteadOfReturningARejectedEdgeAfterAValidPrefix()
    {
        var path = new JointState[] { new([0]), new([1]), new([2]), new([3]) };
        var checker = new ScriptedSegmentChecker((from, to) => from == 0 && to == 1);

        var error = Assert.Throws<InvalidOperationException>(() =>
            PathSimplifier.Simplify(path, new(new RobotPreset()), checker, new CollisionScene(), .1));

        Assert.Contains("waypoint 2", error.Message);
        Assert.Contains("waypoint 3", error.Message);
        Assert.Equal(new (double, double)[] { (0, 3), (0, 2), (0, 1), (1, 3), (1, 2) }, checker.Probes);
    }

    [Fact]
    public void PublicSimplifier_TwoPointLegacyPathDoesNotAddNewCollisionChecks()
    {
        var path = new JointState[] { new([0]), new([1]) };
        var checker = new ScriptedSegmentChecker((_, _) => false);

        Assert.Same(path, PathSimplifier.Simplify(path, new(new RobotPreset()), checker, new CollisionScene(), .1));
        Assert.Empty(checker.Probes);
    }

    [Fact]
    public void ConstrainedGoalLegRejection_ReportsIndicesInTheFullInputPath()
    {
        var robot = PresetLoader.LoadRobotModelByName("UR5e");
        var checker = new ScriptedSegmentChecker((_, _) => false);
        var planner = SamplingPlanner.Create(checker, new()
        {
            PreferManaged = true, StepRadians = .5, ConnectThresholdRadians = .6, GoalBias = 1, MaxIterations = 1
        });
        var result = planner.Plan(new PlanningRequest(robot,
            new JointState([0, -1.5, 1.5, 0, 1.5, 0]),
            new JointState([2, -1.5, 1.5, 0, 1.5, 0]), new() { PathConstraints = new PathConstraints() }));

        Assert.False(result.Success);
        Assert.Null(result.Trajectory);
        var diagnostic = Assert.Single(result.Messages);
        Assert.Equal(PlanningMessageCodes.PathCollision, diagnostic.Code);
        Assert.Contains("waypoint 3", diagnostic.Message);
        Assert.Contains("waypoint 4", diagnostic.Message);
        Assert.Equal(new (double, double)[] { (1, 2), (1, 1.5) }, checker.Probes);
    }

    private static PlanningResult Plan(RobotModel robot, JointState start, JointState goal, CollisionScene scene,
        ICollisionChecker checker, int seed)
    {
        var planner = SamplingPlanner.Create(checker, new()
        {
            PreferManaged = true, StepRadians = .2, ConnectThresholdRadians = .00001,
            RandomSeed = seed, GoalBias = .05, MaxIterations = 3500, MaxPathStates = 800
        });
        return planner.Plan(new PlanningRequest(robot, start, goal, new()
        {
            CollisionScene = scene, CollisionChecker = checker, MaxJointStepRadians = .05
        }));
    }

    private static (RobotModel, JointState, JointState, CollisionScene, ICollisionChecker) Fixture()
    {
        var fixture = Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "..",
            "fixtures", "ur10e_collision.urdf"));
        var loaded = UrdfRobotLoader.Load(fixture,
            new UrdfLoadOptions { BaseLink = "base_link", TipLink = "tool0", ModelName = "UR10e" });
        var robot = loaded.ToModel();
        var checker = new RobotMeshCollisionChecker(robot, loaded.Chain);
        var start = new JointState([-1, -.5, .6, -.6, 0, 0]);
        var goal = new JointState([1, -.5, .6, -.6, 0, 0]);
        var mid = new JointState([0, -.5, .6, -.6, 0, 0]);

        var box = robot.CollisionModel!.Links.Single(link => link.LocalGeometry.Shape == CollisionShape.Box);
        var m = new SerialForwardKinematics(loaded.Chain).ComputeLinkTransforms(mid.Positions)[box.LinkIndex];
        var center = box.LocalGeometry.Pose;
        var z = center.Z + .14;
        var world = new Frame(m[0]*center.X + m[1]*center.Y + m[2]*z + m[3],
            m[4]*center.X + m[5]*center.Y + m[6]*z + m[7],
            m[8]*center.X + m[9]*center.Y + m[10]*z + m[11]);
        var scene = new CollisionScene([CollisionObject.Sphere("arm-midpoint-blocker", world, .07)]);
        Assert.True(checker.IsCollisionFree(start, scene));
        Assert.True(checker.IsCollisionFree(goal, scene));
        Assert.False(checker.IsCollisionFree(mid, scene));
        return (robot, start, goal, scene, checker);
    }

    private sealed class ScriptedSegmentChecker(Func<double, double, bool> available) : ICollisionChecker
    {
        public List<(double, double)> Probes { get; } = [];

        public bool IsCollisionFree(JointState state, CollisionScene scene) => true;

        public bool SegmentCollisionFree(JointState from, JointState to, CollisionScene scene, double step)
        {
            var a = from.Positions[0];
            var b = to.Positions[0];
            Probes.Add((a, b));
            return available(a, b);
        }
    }

    private sealed class RecordingChecker(ICollisionChecker oracle) : ICollisionChecker
    {
        public List<(double[] A, double[] B, double Step, bool Clear)> Segments { get; } = [];

        public bool IsCollisionFree(JointState state, CollisionScene scene) => oracle.IsCollisionFree(state, scene);

        public bool SegmentCollisionFree(JointState from, JointState to, CollisionScene scene, double step)
        {
            var clear = oracle.SegmentCollisionFree(from, to, scene, step);
            Segments.Add((from.Positions.ToArray(), to.Positions.ToArray(), step, clear));
            return clear;
        }
    }
}
