using Motus.Core;
using Motus.Geometry;
using Motus.OMPL.NET;
using Motus.Presets;

namespace Motus.Core.Tests;

public sealed class NativeGroupedPlanTests
{
    private static bool RunNativePlanSmoke =>
        string.Equals(Environment.GetEnvironmentVariable("MOTUS_NATIVE_PLAN_SMOKE"), "1", StringComparison.Ordinal);

    [Theory]
    [InlineData(true, "Start", -0.30)]
    [InlineData(false, "Goal", 0.30)]
    public void NativeOnlyGroupedPlan_ReportsTheActuallyBlockedMappedEndpoint(bool startBlocked, string label, double blockedX)
    {
        if (!RunNativePlanSmoke) return;
        var (robot, chain, group) = Fixture();
        var scene = new CollisionScene([CollisionObject.Sphere("endpoint blocker", new Frame(blockedX, Locked, 0), .03)]);
        var independent = new RobotMeshCollisionChecker(robot, chain);
        using var nativeGeometry = CreateNativeGeometry(robot, chain);

        // Independent managed geometry confirms the blocker is specific to one effective endpoint.
        Assert.Equal(!startBlocked, independent.IsCollisionFree(Start, scene));
        Assert.Equal(startBlocked, independent.IsCollisionFree(MappedGoal, scene));
        Assert.True(independent.IsCollisionFree(RequestedGoal, scene)); // Not in the locked-axis lane.
        Assert.Equal(!startBlocked, nativeGeometry.IsCollisionFree(Start, scene));
        Assert.Equal(startBlocked, nativeGeometry.IsCollisionFree(MappedGoal, scene));

        var checker = new RecordedGeometry(nativeGeometry);
        var plan = Plan(robot, group, scene, checker);

        Assert.False(plan.Success);
        Assert.Null(plan.Trajectory);
        var actual = Assert.Single(plan.Messages);
        Assert.True(actual.Code == PlanningMessageCodes.EndpointCollision &&
            actual.Message == $"{label} configuration is in collision with an obstacle.",
            $"Expected the blocked {label} diagnostic; got [{actual.Code}] {actual.Message}; probes: {checker.Trace}.");
        var expected = startBlocked ? new[] { -.3, -.3 } : new[] { -.3, .3, .3 };
        Assert.Equal(expected, checker.QueriedStates.Select(q => q[0]));
        Assert.All(checker.QueriedStates, q => Assert.Equal(Locked, q[1]));
    }

    [Fact]
    public void NativeOnlyGroupedPlan_OwnsItsTimedStartAndGoalInsteadOfSharingMapperScratch()
    {
        if (!RunNativePlanSmoke) return;
        var (robot, chain, group) = Fixture();
        using var nativeGeometry = CreateNativeGeometry(robot, chain);
        var checker = new RecordedGeometry(nativeGeometry);
        var empty = new CollisionScene();

        var plan = Plan(robot, group, empty, checker);

        Assert.True(plan.Success, string.Join("; ", plan.Errors));
        Assert.Contains(checker.QueriedStates, q => q[0] > -.25 && q[0] < .25); // Active native sampling.
        Assert.All(checker.QueriedStates, q => Assert.Equal(Locked, q[1]));
        var points = plan.Trajectory!.Points;
        Assert.True(points.Count >= 2);
        Assert.True(Math.Abs(points[0].JointState.Positions[0] - Start.Positions[0]) < 1e-12,
            $"Native timed output lost start: {string.Join(" | ", points.Select(p => $"{p.TimeSeconds:R}:{p.JointState.Positions[0]:R}"))}.");
        Assert.Equal(MappedGoal.Positions[0], points[^1].JointState.Positions[0], 12);
        Assert.Equal(0, points[0].TimeSeconds);
        Assert.True(points[^1].TimeSeconds > 0);
        Assert.All(points, p => Assert.Equal(Locked, p.JointState.Positions[1]));

        // Deliberately reuse the same embedded state's buffer after planning.
        _ = group.EmbedGroupState(Start, [0.02]);
        Assert.Equal(Start.Positions[0], points[0].JointState.Positions[0], 12);
        Assert.Equal(MappedGoal.Positions[0], points[^1].JointState.Positions[0], 12);
    }

    [Fact]
    public void NativeOnlyGroupedPlan_ValidatesSphereGeometryInFullJointOrder()
    {
        if (!RunNativePlanSmoke) return;
        var descriptor = SamplingPlannerRegistry.Resolve(SamplingPlannerId.Lbkpiece);
        Assert.NotNull(descriptor);
        Assert.True(descriptor.NativeSupported);
        Assert.False(descriptor.ManagedSupported);

        var preset = PresetLoader.LoadByModelName("UR5e");
        var robot = new RobotModel(preset);
        var checker = new SphereCollisionChecker(preset);
        var group = new JointIndexMap([0], [1, 2, 3, 4, 5]);
        var start = new JointState([0, .1, 0, 0, 0, 0]);
        var goal = new JointState([.5, .1, 0, 0, 0, 0]);
        var scene = new CollisionScene();
        Assert.True(checker.IsCollisionFree(start, scene));
        Assert.True(checker.IsCollisionFree(goal, scene));
        var planner = SamplingPlanner.Create(checker, new()
        {
            PlannerId = SamplingPlannerId.Lbkpiece,
            StepRadians = .09,
            MaxIterations = 3000
        });
        var result = planner.Plan(new PlanningRequest(robot, start, goal, new()
        {
            GroupMap = group,
            CollisionScene = scene
        }));

        Assert.True(result.Success, string.Join("; ", result.Errors));
        var points = result.Trajectory!.Points;
        Assert.Equal(start.Positions, points[0].JointState.Positions);
        Assert.Equal(goal.Positions, points[^1].JointState.Positions);
        Assert.All(points, point =>
        {
            Assert.Equal(.1, point.JointState.Positions[1]);
            Assert.True(checker.IsCollisionFree(point.JointState, scene));
        });
    }

    [Fact]
    public void NativeRrtStar_RejectsAPartialRouteWhenTheGoalCannotBeReached()
    {
        if (!RunNativePlanSmoke) return;
        var descriptor = SamplingPlannerRegistry.Resolve(SamplingPlannerId.RrtStar);
        Assert.NotNull(descriptor);
        Assert.True(descriptor.NativeSupported);
        Assert.False(descriptor.ManagedSupported);
        var robot = new RobotModel(new RobotPreset
        {
            ModelName = "offline linear stage",
            AxisCount = 1,
            JointLimits = [JointLimit.Meters(-.5, .5)]
        });
        var start = new JointState([-.4]);
        var goal = new JointState([.4]);
        var checker = new RailBarrier();
        var scene = new CollisionScene();
        Assert.True(checker.IsCollisionFree(start, scene));
        Assert.True(checker.IsCollisionFree(goal, scene));
        var planner = SamplingPlanner.Create(checker, new()
        {
            PlannerId = SamplingPlannerId.RrtStar,
            StepRadians = .06,
            MaxIterations = 300,
            MaxPathStates = 256
        });
        var result = planner.Plan(new PlanningRequest(robot, start, goal, new() { CollisionScene = scene }));

        Assert.True(checker.Queries > 2); // The active native planner queried interior states.
        Assert.False(result.Success);
        Assert.Null(result.Trajectory);
    }

    private sealed class RailBarrier : ICollisionChecker
    {
        public int Queries { get; private set; }

        public bool IsCollisionFree(JointState state, CollisionScene scene)
        {
            Queries++;
            return Math.Abs(state.Positions[0]) > .12;
        }

        public bool SegmentCollisionFree(JointState from, JointState to, CollisionScene scene, double step) =>
            IsCollisionFree(from, scene) && IsCollisionFree(to, scene) &&
            Math.Sign(from.Positions[0]) == Math.Sign(to.Positions[0]);
    }

    private const double Locked = .22;
    private static readonly JointState Start = new([-.3, Locked]);
    private static readonly JointState RequestedGoal = new([.3, -.31]);
    private static readonly JointState MappedGoal = new([.3, Locked]);

    private static (RobotModel, SerialJointChain, JointIndexMap) Fixture()
    {
        var chain = new SerialJointChain(
        [
            new JointDefinition(0, 0, 0, 0, 0, 0, 1, 0, 0, Motion: JointMotionType.Prismatic),
            new JointDefinition(0, 0, 0, 0, 0, 0, 0, 1, 0, Motion: JointMotionType.Prismatic)
        ]);
        var robot = new RobotModel(new RobotPreset
        {
            ModelName = "offline XY slider",
            AxisCount = 2,
            JointLimits = [JointLimit.Meters(-.5, .5), JointLimit.Meters(-.5, .5)]
        }, new RobotCollisionModel(
        [
            new LinkCollisionGeometry(1, "slider", CollisionObject.Sphere("slider", Frame.Identity, .04))
        ]), jointNames: ["slider_x", "slider_y"]);
        var group = JointIndexMap.Resolve(robot, new PlanningGroup("travel", "base", "tip", ["slider_x"]));
        return (robot, chain, group);
    }

    private static FclCollisionChecker CreateNativeGeometry(RobotModel robot, SerialJointChain chain)
    {
        Assert.True(FclCollisionChecker.IsAvailable);
        Assert.True(FclCollisionChecker.SupportsFcl(robot));
        return new FclCollisionChecker(robot, chain);
    }

    private static PlanningResult Plan(RobotModel robot, JointIndexMap group, CollisionScene scene, RecordedGeometry checker)
    {
        var descriptor = SamplingPlannerRegistry.Resolve(SamplingPlannerId.Lbkpiece);
        Assert.NotNull(descriptor);
        Assert.True(descriptor.NativeSupported);
        Assert.False(descriptor.ManagedSupported);
        var planner = SamplingPlanner.Create(checker, new()
        {
            PlannerId = SamplingPlannerId.Lbkpiece,
            StepRadians = .09,
            MaxIterations = 3000,
            MaxPathStates = 256
        });
        return planner.Plan(new PlanningRequest(robot, Start, RequestedGoal, new()
        {
            GroupMap = group,
            CollisionScene = scene,
            MaxJointStepRadians = .05
        }));
    }

    private sealed class RecordedGeometry(ICollisionChecker inner) : ICollisionChecker
    {
        public List<double[]> QueriedStates { get; } = [];
        public string Trace => string.Join(" | ", QueriedStates.Take(12).Select(q => string.Join(",", q)));

        public bool IsCollisionFree(JointState state, CollisionScene scene)
        {
            QueriedStates.Add((double[])state.Positions.Clone());
            return inner.IsCollisionFree(state, scene);
        }

        public bool SegmentCollisionFree(JointState from, JointState to, CollisionScene scene, double configurationStep) =>
            inner.SegmentCollisionFree(from, to, scene, configurationStep);
    }
}
