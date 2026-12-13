using Motus.Geometry;
using Motus.OMPL.NET;

namespace Motus.Core.Tests;

public sealed class ManagedPosedSegmentGuardTests
{
    [Theory]
    [InlineData(true, 1e-10, false)]
    [InlineData(false, 1e-10, false)]
    [InlineData(true, 0.05, false)]
    [InlineData(false, 0.05, true)]
    public void ManagedPrmDirectEdgeDoesNotAcceptUnrepresentableOrCollidingPosedSegments(
        bool hasObstacle, double step, bool expectSuccess)
    {
        var query = new JointState([]);
        var goal = new MobilityModel.HolonomicSE3(2, 0, 0, 0, 0, 0);
        var robot = new RobotModel(new RobotPreset
        {
            ModelName = "free_flyer_box",
            Family = Units.AerialFamily,
            AxisCount = 0,
            JointLimits = [],
            BaseFrame = BaseFrame.Identity
        });
        var checker = FreeFlyerHullCollisionChecker.ForFreeFlyerBox();
        var scene = hasObstacle
            ? new CollisionScene([CollisionObject.Box("interior blocker", new Frame(1, 0, 0), 0.1, 0.1, 0.1)])
            : new CollisionScene();
        Assert.True(checker.IsCollisionFree(query, scene, BaseFrame.Identity));
        Assert.True(checker.IsCollisionFree(query, scene, new BaseFrame(goal.BaseFrame)));
        Assert.Equal(!hasObstacle, checker.IsCollisionFree(query, scene, new BaseFrame(new Frame(1, 0, 0))));

        // With no roadmap expansion, this runs only the public planner's direct-edge attempts.
        var result = SamplingPlanner.Create(checker, new SamplingPlannerOptions
        {
            PlannerId = SamplingPlannerId.PrmStar,
            PreferManaged = true,
            MaxIterations = 0,
            StepRadians = step,
            RandomSeed = 17
        }).Plan(new PlanningRequest(robot, query, query, new PlanningOptions
        {
            Mobility = goal, CollisionChecker = checker, CollisionScene = scene, MaxJointStepRadians = 0.05
        }));

        if (expectSuccess)
        {
            Assert.True(result.Success, string.Join("; ", result.Errors));
            Assert.Equal(0.0, result.Trajectory!.Points[0].BaseFrameOverride!.Frame.X);
            Assert.Equal(2.0, result.Trajectory.Points[^1].BaseFrameOverride!.Frame.X);
        }
        else
        {
            Assert.False(result.Success, "Unvalidated direct pose edge was accepted.");
            Assert.Null(result.Trajectory);
            Assert.Contains(result.Errors, e => e.Contains("PRM* failed after building 2", StringComparison.Ordinal));
        }
    }
}
