using Motus.Core;
using Motus.Geometry;
using Motus.OMPL.NET;
using Motus.Presets;
using Xunit.Abstractions;

namespace Motus.Core.Tests;

public sealed class ManagedRrtConnectJoinTests(ITestOutputHelper output)
{
    [Fact]
    public void ManagedPlan_RejectsBlockedJoinBetweenClearTreeEdges()
    {
        var scene = new CollisionScene([CollisionObject.Box("block", PoseAt(1).Frame, .12, .12, .12)]);
        var hull = FreeFlyerHullCollisionChecker.ForFreeFlyerBox();
        Assert.All(new[] { 0, 0.5, 1.5, 2 }, x => Assert.True(hull.IsCollisionFree(NoJoints, scene, PoseAt(x))));
        Assert.False(hull.IsCollisionFree(NoJoints, scene, PoseAt(1)));

        var checker = new PoseRecorder(hull);
        var plan = Plan(checker, scene, threshold: 1.1);

        // Start tree extends 0 -> 0.5; goal tree extends 2 -> 1.5. The remaining
        // edge has an interior collision at a normal step sample, not just between samples.
        Assert.False(plan.Success,
            $"Accepted a blocked join; emitted x=[{string.Join(", ", plan.Trajectory?.Points.Select(p => p.BaseFrameOverride!.Frame.X) ?? Array.Empty<double>())}], " +
            $"collisions checked at x=[{string.Join(", ", checker.CheckedX)}].");
        Assert.Contains(1, checker.CheckedX);
        output.WriteLine($"Bridge sample at x=1 rejected after {checker.CheckedX.Count} pose queries.");
    }

    [Theory]
    [InlineData(1.1, new double[] { 0, .5, 1.5, 2 }, 9)]
    [InlineData(1.6, new double[] { 0, .5, 2 }, 8)] // Goal root is already within threshold.
    [InlineData(.1, new double[] { 0, .5, 1, 1.5, 2 }, 10)] // Exact duplicate; no extra checker calls.
    public void ManagedPlan_PreservesVerifiedVerticesAndEndpoints(double threshold, double[] expected, int calls)
    {
        var scene = new CollisionScene([CollisionObject.Box("clear-away", new Frame(1, 1, 1), .12, .12, .12)]);
        var checker = new PoseRecorder(FreeFlyerHullCollisionChecker.ForFreeFlyerBox());

        var plan = Plan(checker, scene, threshold);

        Assert.True(plan.Success, string.Join("; ", plan.Errors));
        var vertices = plan.Trajectory!.Points.Select(p => p.BaseFrameOverride!.Frame.X).ToArray();
        output.WriteLine($"Pose queries: {checker.CheckedX.Count}; returned vertices: {string.Join(", ", vertices)}");
        Assert.Equal(expected, vertices);
        Assert.Equal(calls, checker.CheckedX.Count);
    }

    [Fact]
    public void SwappedTrees_ProbeTheBridgeFromTheActualStartSide()
    {
        // Decline the first extension only so the goal-side tree extends first on iteration 2.
        // Use random extension rather than targeting the goal root again after the swap.
        var checker = new PoseRecorder(FreeFlyerHullCollisionChecker.ForFreeFlyerBox()) { RejectQuery = 2 };
        var plan = Plan(checker, new CollisionScene(), threshold: 4, iterations: 2, bias: 0);

        Assert.True(plan.Success, string.Join("; ", plan.Errors));
        var vertices = plan.Trajectory!.Points.Select(p => p.BaseFrameOverride!.Frame.X).ToArray();
        Assert.Equal(3, vertices.Length);
        Assert.Equal(0, vertices[0]);
        Assert.Equal(2, vertices[^1]);
        Assert.Equal(0, checker.CheckedX[4], 12); // Two queries each for the first/second extensions, then the bridge.
        Assert.Equal(vertices[1], checker.CheckedX[^1], 12);
    }

    [Fact]
    public void CancellationBeforeAdditionalBridgeProbe_DoesNotReturnAPlan()
    {
        var checker = new PoseRecorder(FreeFlyerHullCollisionChecker.ForFreeFlyerBox());
        var polls = 0;
        var plan = Plan(checker, new CollisionScene(), threshold: 1.1, cancel: () => ++polls == 2);

        Assert.False(plan.Success);
        Assert.Contains("cancelled", Assert.Single(plan.Errors));
        Assert.Equal(new double[] { 0, .5, 2, 1.5 }, checker.CheckedX);
    }

    [Theory]
    [InlineData(true, new double[] { 0, .5, 1.5, 2 })]
    [InlineData(false, new double[] { 0, 2 })]
    public void FixedBaseMappedBridge_UsesFullStateAndOnlyTakesCheckedShortcuts(bool blocked, double[] expected)
    {
        var robot = new RobotModel(new RobotPreset
        {
            ModelName = "offline mapped join",
            AxisCount = 3,
            JointLimits = [JointLimit.Radians(-1, 1), JointLimit.Meters(-2, 2), JointLimit.Radians(-1, 1)]
        }, jointNames: ["locked", "travel", "lead"]);
        var group = new PlanningGroup("ordered", "base", "tip", ["lead", "travel"]);
        var checker = new LockedAxisRecorder(blocked);
        var planner = SamplingPlanner.Create(checker, new()
        {
            PreferManaged = true, StepRadians = .5, ConnectThresholdRadians = 1.1, GoalBias = 1, MaxIterations = 1
        });
        var plan = planner.Plan(new PlanningRequest(
            robot, new JointState([.45, 0, -.2]), new JointState([.9, 2, -.2]), new()
            {
                GroupMap = JointIndexMap.Resolve(robot, group),
                MaxJointStepRadians = 3
            }));

        Assert.True(plan.Success, string.Join("; ", plan.Errors));
        var states = plan.Trajectory!.Points.Select(p => p.JointState.Positions).ToArray();
        Assert.Equal(expected, states.Select(q => q[1]));
        Assert.All(states, q => Assert.Equal(.45, q[0]));
        Assert.Equal(new double[] { 0, .5, 2, 1.5, .5, 1, 1.5 }, checker.CheckedTravel);
        Assert.Equal((0, 2), checker.Shortcuts[0]);
        if (blocked)
            Assert.Equal(new (double, double)[] { (0, 2), (0, 1.5), (0, .5), (.5, 2), (.5, 1.5), (1.5, 2) }, checker.Shortcuts);
        else
            Assert.Single(checker.Shortcuts);
    }

    [Fact]
    public void FixedBaseWithConstraints_ValidatesExistingEdgesWithoutReplacingTheBridge()
    {
        var robot = PresetLoader.LoadRobotModelByName("UR5e");
        var checker = new ClearShortcutRecorder();
        var planner = SamplingPlanner.Create(checker, new()
        {
            PreferManaged = true, StepRadians = .5, ConnectThresholdRadians = 1.1, GoalBias = 1, MaxIterations = 1
        });
        var plan = planner.Plan(new PlanningRequest(
            robot,
            new JointState([0, -1.5, 1.5, 0, 1.5, 0]),
            new JointState([2, -1.5, 1.5, 0, 1.5, 0]), new()
            {
                PathConstraints = new PathConstraints(),
                MaxJointStepRadians = 3
            }));

        Assert.True(plan.Success, string.Join("; ", plan.Errors));
        Assert.Equal(new double[] { 0, .5, 1.5, 2 }, plan.Trajectory!.Points.Select(p => p.JointState.Positions[0]));
        Assert.Equal(new (double, double)[] { (0, .5), (.5, 1.5), (1.5, 2) }, checker.CheckedEdges);
    }

    private sealed class ClearShortcutRecorder : ICollisionChecker
    {
        public List<(double, double)> CheckedEdges { get; } = [];
        public bool IsCollisionFree(JointState state, CollisionScene scene) => true;
        public bool SegmentCollisionFree(JointState from, JointState to, CollisionScene scene, double configurationStep)
        {
            CheckedEdges.Add((from.Positions[0], to.Positions[0]));
            return true;
        }
    }

    private sealed class LockedAxisRecorder(bool blocked) : ICollisionChecker
    {
        public List<double> CheckedTravel { get; } = [];
        public List<(double, double)> Shortcuts { get; } = [];

        public bool IsCollisionFree(JointState state, CollisionScene scene)
        {
            CheckedTravel.Add(CheckedPosition(state));
            return true;
        }

        public bool SegmentCollisionFree(JointState from, JointState to, CollisionScene scene, double configurationStep)
        {
            var a = CheckedPosition(from);
            var b = CheckedPosition(to);
            Shortcuts.Add((a, b));
            // Model a stricter whole-segment policy than the point-only query.
            return !blocked || (a, b) is (0, .5) or (.5, 1.5) or (1.5, 2);
        }

        private static double CheckedPosition(JointState state)
        {
            Assert.Equal(3, state.AxisCount);
            Assert.Equal(.45, state.Positions[0]);
            Assert.Equal(-.2, state.Positions[2]);
            return state.Positions[1];
        }
    }

    private static readonly JointState NoJoints = new([]);
    private static BaseFrame PoseAt(double x) => new(new Frame(x, 0, 1));
    private static PlanningResult Plan(PoseRecorder checker, CollisionScene scene, double threshold,
        int iterations = 1, double bias = 1, int seed = 42, Func<bool>? cancel = null)
    {
        var robot = new RobotModel(new RobotPreset { ModelName = "offline RRT join", Family = Units.AerialFamily, BaseFrame = PoseAt(0) });
        var planner = SamplingPlanner.Create(checker, new()
        {
            StepRadians = .5,
            ConnectThresholdRadians = threshold,
            GoalBias = bias,
            MaxIterations = iterations,
            RandomSeed = seed,
            PreferManaged = true,
            ShouldCancel = cancel
        });
        return planner.Plan(new PlanningRequest(robot, NoJoints, NoJoints, new()
        {
            CollisionScene = scene,
            Mobility = new MobilityModel.HolonomicSE3(2, 0, 1, 0, 0, 0)
        }));
    }

    private sealed class PoseRecorder(IBaseFrameCollisionChecker inner) : IBaseFrameCollisionChecker
    {
        public List<double> CheckedX { get; } = [];
        public int RejectQuery { get; init; } = -1;
        public bool IsCollisionFree(JointState state, CollisionScene scene) => inner.IsCollisionFree(state, scene);
        public bool IsCollisionFree(JointState state, CollisionScene scene, BaseFrame baseFrame)
        {
            CheckedX.Add(baseFrame.Frame.X);
            return CheckedX.Count != RejectQuery && inner.IsCollisionFree(state, scene, baseFrame);
        }
    }
}
