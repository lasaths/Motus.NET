using System.Xml.Linq;
using Motus.Core;
using Motus.Geometry;
using Motus.Presets;

namespace Motus.Core.Tests;

public sealed class TrajectorySamplingConsistencyTests
{
    [Theory]
    [InlineData(JointCoordinateUnit.Meters, 0.0, 5.0, -1.0, 6.0)]
    [InlineData(JointCoordinateUnit.Meters, 5.0, 0.0, -1.0, 6.0)]
    [InlineData(JointCoordinateUnit.Radians, 3.1, -3.1, -3.2, 3.2)]
    [InlineData(JointCoordinateUnit.Radians, 0.0, 7.0, -1.0, 8.0)]
    [InlineData(JointCoordinateUnit.Radians, 0.1, 0.2, -1.0, 1.0)]
    public void PreviewMatchesEveryConfigurationFromTheDefaultSegmentChecker(
        JointCoordinateUnit unit, double start, double end, double min, double max)
    {
        var trajectory = MakeTrajectory(new JointLimit(min, max, unit), start, end);
        var checker = new RecordingChecker();
        var checkedResult = new TrajectoryValidator().Validate(trajectory, new TrajectoryValidationOptions
        {
            CollisionChecker = checker,
            CollisionScene = new CollisionScene([CollisionObject.Sphere("scene", Frame.Identity, .1)])
        });
        Assert.True(checkedResult.IsValid);

        // The validator checks the two waypoints, then the default checker samples the edge.
        Assert.Equal(start, checker.Positions[0]);
        Assert.Equal(end, checker.Positions[1]);
        var samples = checker.Positions.Skip(2).ToArray();
        Assert.True(samples.Length > 2);
        for (var i = 0; i < samples.Length; i++)
        {
            var sample = TrajectorySampler.AtTime(trajectory, 4.0 * i / (samples.Length - 1), out var segmentIndex);
            Assert.Equal(0, segmentIndex);
            Assert.Equal(samples[i], sample.Positions[0], precision: 12);
        }
    }

    [Fact]
    public void PreviewAndTreeCheckerSeeTheSameMidRailObstacle()
    {
        var doc = XDocument.Parse("""
            <robot name="linear_fixture">
              <link name="base"/>
              <link name="carriage"><collision><geometry><sphere radius="0.1"/></geometry></collision></link>
              <joint name="rail" type="prismatic">
                <parent link="base"/><child link="carriage"/><axis xyz="1 0 0"/>
                <limit lower="0" upper="5" velocity="2" effort="50"/>
              </joint>
            </robot>
            """);
        var tree = UrdfRobotLoader.LoadTree(doc);
        var links = UrdfCollisionLoader.LoadTree(doc.Root!, tree, ".");
        Assert.NotNull(links);
        var robot = new RobotModel(new RobotPreset
        {
            ModelName = "linear_fixture",
            AxisCount = 1,
            JointLimits = [JointLimit.Meters(0, 5, maxVelocity: 2)]
        }, links, ["rail"]);
        var trajectory = new Trajectory(robot, [new(0, new([0.0])), new(4, new([5.0]))]);
        var checker = new TreeFkCollisionChecker(robot, tree);
        var scene = new CollisionScene([CollisionObject.Sphere("fixture", new Frame(2.5, 0, 0), .1)]);
        Assert.All(trajectory.Points, p => Assert.True(checker.IsCollisionFree(p.JointState, scene)));

        var checkedResult = new TrajectoryValidator().Validate(trajectory, new TrajectoryValidationOptions
        {
            CollisionChecker = checker,
            CollisionScene = scene
        });
        Assert.Contains(checkedResult.Errors, s => s.StartsWith("Collision between"));
        var displayedMidpoint = TrajectorySampler.AtTime(trajectory, 2, out _);
        Assert.False(checker.IsCollisionFree(displayedMidpoint, scene));
        Assert.Equal(2.5, displayedMidpoint.Positions[0]);
    }

    [Fact]
    public void AShortPositiveIntervalStillTraversesTheStoredSegment()
    {
        var trajectory = MakeTrajectory(JointLimit.Radians(-1, 1), 0.0, 0.5, endTime: 8e-13);
        Assert.Equal(.25, TrajectorySampler.AtTime(trajectory, 4e-13, out _).Positions[0]);
    }

    [Theory]
    [InlineData(0.0, double.PositiveInfinity)]
    [InlineData(0.0, double.NaN)]
    [InlineData(-double.MaxValue, double.MaxValue)]
    public void InteriorSampleRejectsNonFiniteInterpolation(double start, double end)
    {
        var trajectory = MakeTrajectory(JointLimit.Radians(-double.MaxValue, double.MaxValue), start, end);
        Assert.Throws<InvalidOperationException>(() => TrajectorySampler.AtTime(trajectory, 2, out _));
    }

    [Fact]
    public void InteriorSampleRejectsMismatchedJointCounts()
    {
        var robot = new RobotModel(new RobotPreset { AxisCount = 1, JointLimits = [JointLimit.Radians(-1, 1)] });
        var trajectory = new Trajectory(robot, [new(0, new([0.0])), new(4, new([0.5, 0.0]))]);
        Assert.Throws<InvalidOperationException>(() => TrajectorySampler.AtTime(trajectory, 2, out _));
    }

    private static Trajectory MakeTrajectory(JointLimit limit, double start, double end, double endTime = 4) =>
        new(new RobotModel(new RobotPreset { AxisCount = 1, JointLimits = [limit] }),
            [new(0, new([start])), new(endTime, new([end]))]);

    private sealed class RecordingChecker : ICollisionChecker
    {
        public readonly List<double> Positions = new();
        public bool IsCollisionFree(JointState state, CollisionScene scene)
        {
            Positions.Add(state.Positions[0]);
            return true;
        }
    }
}
