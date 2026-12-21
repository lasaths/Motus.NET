using Motus.Construction.Structures;
using Motus.Geometry;
using Xunit.Abstractions;

namespace Motus.Core.Tests;

public class PayloadTransferReferenceTests(ITestOutputHelper output)
{
    const double Gravity = 9.81, RobotKg = 8, PayloadKg = 5;
    const double Tolerance = 1e-6;

    // Fixed cantilevers, no self-weight. Root coordinates are in the common world frame.
    static PreparedFrame Support(double length, double y) => PreparedFrame.Prepare(new FrameModel(
        new[] { new FrameNode("root", 0, y, 0), new FrameNode("tip", length, y, 0) },
        new[] { new FrameMember("bar", "root", "tip", new FrameSection(1e10, 3e7, 3e7, 3e7, 0)) },
        new[] { new FrameSupport("root") }, (0, 0, -Gravity), 2));

    static void Check(double actual, double expected) =>
        Assert.InRange(Math.Abs(actual - expected), 0, Tolerance);

    [Theory]
    [InlineData(0)]
    [InlineData(0.25)]
    [InlineData(0.5)]
    [InlineData(0.75)]
    [InlineData(1)]
    public void TransferPreservesExternalWrench(double carriedFraction)
    {
        var fk = new TreeForwardKinematics(new KinematicTree("body", new[] { new KinematicLink("body") },
            Array.Empty<KinematicJoint>(), 0, Array.Empty<int>()));
        var masses = new[] { new LinkMass("body", RobotKg), new LinkMass("body", PayloadKg * carriedFraction, 0.25, 0.1, 0) };
        var robot = StructureMountedRobot.EvaluateGrips(Support(1, 0), fk, masses, Array.Empty<double>(),
            new[] { new RobotGrip("bar", 1, "body", Transforms.Identity()) });
        Assert.Equal(FrameStatus.Success, robot.Status);
        Assert.True(robot.WithinLimits, string.Join(", ", robot.Diagnostics));
        Assert.InRange(robot.ForceResidualN, 0, Tolerance);
        Assert.InRange(robot.MomentResidualNm, 0, Tolerance);
        var grip = Assert.Single(robot.GripLoads);
        var payloadWeight = PayloadKg * Gravity;
        var carried = carriedFraction * payloadWeight;
        Check(grip.Force.X, 0);
        Check(grip.Force.Y, 0);
        Check(grip.Force.Z, -RobotKg * Gravity - carried);
        Check(grip.Moment.X, -0.1 * carried);
        Check(grip.Moment.Y, 0.25 * carried);
        Check(grip.Moment.Z, 0);

        var shelf = Support(1.25, 0.1).Solve(new[] {
            new MemberWrench("bar", 1, 0, 0, -(1 - carriedFraction) * payloadWeight) });
        var a = robot.Solution!.Reactions["root"];
        var b = shelf.Reactions["root"];
        Check(a[2], RobotKg * Gravity + carried);
        Check(b[2], payloadWeight - carried);
        // Translate shelf reaction to O using (0, 0.1, 0) cross F.
        // Gravity at (1, 0, 0) and (1.25, 0.1, 0) is independent of the split.
        var fz = -(RobotKg + PayloadKg) * Gravity;
        var mx = -0.1 * payloadWeight;
        var my = RobotKg * Gravity + 1.25 * payloadWeight;
        var residual = new[] {
            a[0] + b[0], a[1] + b[1], a[2] + b[2] + fz,
            a[3] + b[3] + 0.1 * b[2] + mx, a[4] + b[4] + my, a[5] + b[5] - 0.1 * b[0] };
        output.WriteLine($"External Fz {fz:G9} N, Mx {mx:G9}, My {my:G9} Nm. Grip {grip.Force}, {grip.Moment}.");
        output.WriteLine($"Root reactions (N, Nm): {string.Join(", ", a)} / {string.Join(", ", b)}");
        output.WriteLine($"Residual at O (N, Nm): {string.Join(", ", residual)}");
        Assert.All(residual, value => Check(value, 0));
    }
}
