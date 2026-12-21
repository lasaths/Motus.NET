using Motus.Construction.Structures;
using Motus.Geometry;
using Xunit.Abstractions;

namespace Motus.Core.Tests;

public class ClearanceReferenceTests(ITestOutputHelper output)
{
    const double Half = 1.0 / 64, Gap = 0.015, Limit = 0.005, Travel = 0.125;

    // Equal endpoint loads and springs translate a guide along Y without bending.
    static double Shift(double forceN, double? amplification = null)
    {
        FrameSupport Spring(string id) => new(id, FrameDofs.All & ~FrameDofs.Uy,
            new double[] { 0, 10000, 0, 0, 0, 0 });
        var frame = PreparedFrame.Prepare(new FrameModel(
            new[] { new FrameNode("A", -1, 0, 0), new FrameNode("B", 1, 0, 0) },
            new[] { new FrameMember("guide", "A", "B", new FrameSection(1e8, 20000, 20000, 15000, 0)) },
            new[] { Spring("A"), Spring("B") }, (0, 0, 0), 2));
        var s = frame.Solve(new[] { new MemberWrench("guide", 0, 0, forceN, 0),
            new MemberWrench("guide", 1, 0, forceN, 0) });
        if (amplification.HasValue) Assert.NotEmpty(FrameSvg.Render(s, amplification.Value));
        var peak = frame.EvaluateMemberPeaks(s, "guide");
        Assert.InRange(peak.RotationRad.UpperBound, 0, 1e-11);
        Assert.InRange(peak.ChordDeviationM.UpperBound, 0, 1e-11);
        var shift = frame.EvaluateMember(s, "guide", 0.5).Displacement.Y;
        Assert.Equal(forceN / 10000, shift, 11);
        return shift;
    }

    // Aligned boxes overlap in Z. Expand the obstacle by the moving box's half extents.
    // Euclidean point-to-expanded-box distance is exact for these parallel axes.
    static double Distance(double x, double lowerY, double upperY)
    {
        var centre = new Frame(x, lowerY - upperY, 0);
        return Math.Sqrt(ExactNarrowPhase.SegmentAabbDistanceSq(centre, centre, 2 * Half, 2 * Half, 2 * Half));
    }

    static CollisionObject Box(string name, double x, double y) =>
        CollisionObject.Box(name, new Frame(x, y, 0), Half, Half, Half);

    [Theory]
    [InlineData(0, 0, 0.015, true)]
    [InlineData(120, 0, 0.003, false)]
    [InlineData(-120, 0, 0.027, true)]
    [InlineData(120, 120, 0.015, true)]
    public void RelativeFaceMotion(double lowerN, double upperN, double expected, bool passes)
    {
        var lower = Shift(lowerN);
        var upper = 2 * Half + Gap + Shift(upperN);
        var gap = Distance(0, lower, upper);
        Assert.Equal(expected, gap, 11);
        Assert.Equal(passes, gap >= Limit);
        var obstacle = Box("stop", 0, upper);
        var cache = new Dictionary<int, BvhNode>();
        Assert.False(CollisionGeometry.Intersects(Box("slide", 0, lower + gap - 1e-6), obstacle, cache));
        Assert.True(CollisionGeometry.Intersects(Box("slide", 0, lower + gap + 1e-6), obstacle, cache));
    }

    sealed class SampleChecker(double shift) : ICollisionChecker
    {
        public double? FirstFailureM { get; private set; }

        public bool IsCollisionFree(JointState state, CollisionScene scene)
        {
            var stop = Assert.Single(scene.Objects);
            Assert.Equal(CollisionShape.Box, stop.Shape);
            Assert.Equal(Half, stop.ExtentX);
            Assert.Equal(Half, stop.ExtentY);
            var gap = Distance(state.Positions[0] - stop.Pose.X, shift + state.Positions[1], stop.Pose.Y);
            if (gap >= Limit) return true;
            FirstFailureM ??= gap;
            return false;
        }
    }

    // Two ideal prismatic coordinates in metres. Only two candidate routes are in scope.
    static (string Route, double? Gap, string? FirstError) Search(double loadN, double retract, int budget, double? amplification = null)
    {
        var robot = new RobotModel(new RobotPreset { ModelName = "XY slide", AxisCount = 2,
            JointLimits = new[] { new JointLimit(-Travel, Travel), new JointLimit(-Half, 0) } });
        var checker = new SampleChecker(Shift(loadN, amplification));
        var scene = new CollisionScene(new[] { Box("stop", 0, 2 * Half + Gap) });
        var options = new PlanningOptions { CollisionScene = scene, CollisionChecker = checker,
            MaxJointStepRadians = Half, TimeStepSeconds = 0.1, MaxJointVelocityRadiansPerSecond = 1 };
        var planner = new JointLinearPlanner();
        PlanningResult Leg(double x, double y, double u, double v) => planner.Plan(new PlanningRequest(robot,
            new JointState(new[] { x, y }), new JointState(new[] { u, v }), options));
        var direct = Leg(-Travel, 0, Travel, 0);
        if (direct.Success) return ("direct", null, null);
        var first = direct.Errors.First();
        if (budget < 2) return ("budget exhausted", checker.FirstFailureM, first);
        var ok = Leg(-Travel, 0, -Travel, -retract).Success &&
            Leg(-Travel, -retract, Travel, -retract).Success && Leg(Travel, -retract, Travel, 0).Success;
        return (ok ? "retracted" : "candidates exhausted", checker.FirstFailureM, first);
    }

    [Fact]
    public void LoadedSlideRequiresDetourAndReplaysFromFreshState()
    {
        Assert.Equal("direct", Search(0, Half, 2).Route);
        var result = Search(120, Half, 2);
        Assert.Equal("retracted", result.Route);
        Assert.Equal(0.003, result.Gap!.Value, 11);
        Assert.Contains(0.6.ToString("F4"), result.FirstError!);
        output.WriteLine($"Transfer, slide/stop: {result.FirstError} gap {result.Gap:G6} m, limit {Limit:G6} m");
        Assert.Equal(result, Search(120, Half, 2));
        Assert.Equal(result, Search(120, Half, 2, 1));
        Assert.Equal(result, Search(120, Half, 2, 100));
        Assert.Equal("budget exhausted", Search(120, Half, 1).Route);
        Assert.Equal("candidates exhausted", Search(120, 0.001, 2).Route);
    }
}
