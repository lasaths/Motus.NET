using Motus.Core;
using Motus.Geometry;
using Motus.OMPL.NET;

namespace Motus.Core.Tests;

public sealed class ConstrainedRrtResultTests
{
    [Theory]
    [InlineData(7)]
    [InlineData(8)]
    [InlineData(9)]
    public void ManagedRrtConnect_PreservesTheConstrainedDetour(int seed)
    {
        var chain = new SerialJointChain(
        [
            new(0, 0, 0, 0, 0, 0, 1, 0, 0, Motion: JointMotionType.Prismatic),
            new(0, 0, 0, 0, 0, 0, 0, 1, 0, Motion: JointMotionType.Prismatic)
        ]);
        var preset = new RobotPreset
        {
            ModelName = "offline XY stage",
            AxisCount = 2,
            JointLimits = [JointLimit.Meters(-.5, .5), JointLimit.Meters(-.5, .5)]
        };
        var start = new JointState([-.4, 0]);
        var goal = new JointState([.4, 0]);
        var planner = new SamplingPlanner(preset, chain, new()
        {
            PlannerId = SamplingPlannerId.RrtConnect,
            PreferManaged = true,
            StepRadians = .06,
            MaxIterations = 4000,
            RandomSeed = seed
        });

        var result = planner.Plan(new PlanningRequest(new RobotModel(preset), start, goal, new()
        {
            ConstraintChecker = new ForbiddenStrip(),
            CollisionChecker = new OpenScene(),
            MaxJointStepRadians = .02
        }));

        Assert.True(result.Success, string.Join("; ", result.Errors));
        var points = result.Trajectory!.Points;
        Assert.Equal(start.Positions, points[0].JointState.Positions);
        Assert.Equal(goal.Positions, points[^1].JointState.Positions);
        Assert.Contains(points, p => p.JointState.Positions[1] >= .2);
        Assert.All(points, point =>
        {
            var q = point.JointState.Positions;
            Assert.True(Math.Abs(q[0]) >= .12 || q[1] >= .2,
                $"The returned path enters the forbidden strip at ({q[0]:R}, {q[1]:R}).");
        });
    }

    private sealed class OpenScene : ICollisionChecker
    {
        public bool IsCollisionFree(JointState state, CollisionScene scene) => true;
    }

    private sealed class ForbiddenStrip : IConstraintChecker
    {
        public bool TryValidate(Frame tcp, out string reason)
        {
            reason = "TCP entered the forbidden strip.";
            return Math.Abs(tcp.X) >= .12 || tcp.Y >= .2;
        }
    }
}
