using Motus.Core;
using Motus.Geometry;
using Motus.OMPL.NET;

namespace Motus.Core.Tests;

public sealed class MappedEndpointCollisionTests
{
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void MappedRailReportsTheActualBlockedEndpoint(bool blockStart)
    {
        var chain = new SerialJointChain([
            new JointDefinition(0, 0, 0, 0, 0, 0, 1, 0, 0, Motion: JointMotionType.Prismatic),
            new JointDefinition(0, 0, 0, 0, 0, 0, 0, 1, 0, Motion: JointMotionType.Prismatic),
        ]);
        var preset = new RobotPreset
        {
            ModelName = "mapped prismatic fixture",
            AxisCount = 2,
            JointLimits = [JointLimit.Meters(-1, 1), JointLimit.Meters(-1, 1)]
        };
        var robot = new RobotModel(preset,
            new RobotCollisionModel([new LinkCollisionGeometry(1, "slider",
                CollisionObject.Sphere("slider", Frame.Identity, .04))]), ["x", "locked_y"]);
        var start = new JointState([-.5, .4]);
        var goal = new JointState([.5, .8]);
        var mappedGoal = new JointState([.5, .4]);
        var checker = new RobotMeshCollisionChecker(robot, chain);
        var obstacle = CollisionObject.Sphere("obstacle", new Frame(blockStart ? -.5 : .5, .4, 0), .04);
        var scene = new CollisionScene([obstacle]);
        Assert.Equal(!blockStart, checker.IsCollisionFree(start, scene));
        Assert.Equal(blockStart, checker.IsCollisionFree(mappedGoal, scene));
        Assert.True(checker.IsCollisionFree(goal, scene));

        var map = JointIndexMap.Resolve(robot, new PlanningGroup("rail", "base", "tip", ["x"]));
        var planner = new SamplingPlanner(preset, chain, new SamplingPlannerOptions
        {
            PreferManaged = true, RandomSeed = 42, MaxIterations = 12, GoalBias = 1, StepRadians = .2
        });
        var result = planner.Plan(new PlanningRequest(robot, start, goal,
            new PlanningOptions { GroupMap = map, CollisionChecker = checker, CollisionScene = scene }));

        Assert.False(result.Success);
        var message = Assert.Single(result.Messages);
        Assert.Equal(PlanningMessageCodes.EndpointCollision, message.Code);
        Assert.StartsWith(blockStart ? "Start" : "Goal", message.Message);
    }
}
