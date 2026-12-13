using Motus.Core;
using Motus.Geometry;
using Motus.OMPL.NET;
using Motus.Presets;

namespace Motus.OMPL.Tests;

public sealed class ManagedRrtNearestTests
{
    [Fact]
    public async Task ImportedUr10eObstaclePlanIsRepeatableAcrossIndependentWorkers()
    {
        var path = Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "..",
            "fixtures", "ur10e_collision.urdf"));
        var model = UrdfRobotLoader.Load(path, new UrdfLoadOptions
        {
            BaseLink = "base_link",
            TipLink = "tool0",
            ModelName = "UR10e"
        });
        var scene = new CollisionScene([CollisionObject.Sphere("arm-midpoint-blocker",
            new Frame(-0.20135872621376527, 0, 0.5492846759939566), 0.07)]);
        var opts = new SamplingPlannerOptions
        {
            PreferManaged = true, PlannerId = SamplingPlannerId.RrtConnect, RandomSeed = 42,
            MaxIterations = 3500, MaxPathStates = 800, GoalBias = 0.05,
            ConnectThresholdRadians = 0.00001, StepRadians = 0.016
        };

        long[] Run()
        {
            var robot = model.ToModel();
            Assert.Equal(2, robot.CollisionModel!.Links.Count);
            var checker = new RobotMeshCollisionChecker(robot, model.Chain);
            var start = new JointState([-1.0, -0.5, 0.6, -0.6, 0.0, 0.0]);
            var goal = new JointState([1.0, -0.5, 0.6, -0.6, 0.0, 0.0]);
            Assert.True(checker.IsCollisionFree(start, scene));
            Assert.True(checker.IsCollisionFree(goal, scene));
            Assert.False(checker.SegmentCollisionFree(start, goal, scene, 0.05));
            var request = new PlanningRequest(robot, start, goal, new PlanningOptions
            {
                CollisionScene = scene, CollisionChecker = checker, MaxJointStepRadians = 0.05
            });
            var result = SamplingPlanner.Create(checker, opts).Plan(request);
            Assert.True(result.Success, string.Join("; ", result.Errors));
            var points = result.Trajectory!.Points;
            Assert.True(points.Count > 2);
            Assert.Equal(start.Positions.ToArray(), points[0].JointState.Positions.ToArray());
            Assert.Equal(goal.Positions.ToArray(), points[^1].JointState.Positions.ToArray());

            var replay = new RobotMeshCollisionChecker(robot, model.Chain);
            for (var i = 1; i < points.Count; i++)
                Assert.True(replay.SegmentCollisionFree(points[i - 1].JointState, points[i].JointState, scene, 0.025));
            return points.SelectMany(p => p.JointState.Positions.Prepend(p.TimeSeconds))
                .Select(BitConverter.DoubleToInt64Bits).ToArray();
        }

        var expected = Run();
        var results = await Task.WhenAll(Task.Run(Run), Task.Run(Run));
        Assert.All(results, pathBits => Assert.Equal(expected, pathBits));
    }
}
