using System.Diagnostics;
using Motus.Construction.Structures;
using Motus.Geometry;
using Xunit.Abstractions;

namespace Motus.Core.Tests;

/// <summary>Robot gravity wrench on a flexible frame (ADR 0003): centre of mass, wrench, attachment frame, diagnostics, benchmark.</summary>
public class StructureMountedRobotTests
{
    readonly ITestOutputHelper output;
    public StructureMountedRobotTests(ITestOutputHelper output) => this.output = output;

    const double E = 12e9;
    static readonly FrameSection Tube = FrameSection.Tube(E, E / 2.6, 700, 0.03, 0.005);
    static readonly FrameSection Rigid = new(1e15, 1e15, 1e15, 1e15, 0);

    /// <summary>Two-link planar arm: base → j1 (about Y, at z = 0.1) → upper (0.3 m along x) → j2 (about Y) → fore.</summary>
    static TreeForwardKinematics Arm()
    {
        var links = new[] { new KinematicLink("base"), new KinematicLink("upper"), new KinematicLink("fore") };
        var joints = new[]
        {
            new KinematicJoint("j1", KinematicJointType.Revolute, 0, 1, 0, 0, 0.1, 0, 0, 0, 0, 1, 0, -3, 3, null, 0, null),
            new KinematicJoint("j2", KinematicJointType.Revolute, 1, 2, 0.3, 0, 0, 0, 0, 0, 0, 1, 0, -3, 3, null, 1, null),
        };
        return new TreeForwardKinematics(new KinematicTree("arm", links, joints, 0, new[] { 0, 1 }));
    }

    static readonly LinkMass[] Masses =
    {
        new("base", 2.0, 0, 0, 0.05),
        new("upper", 1.5, 0.15, 0, 0),
        new("fore", 1.0, 0.15, 0, 0),
    };

    static readonly RobotAttachment AtMid = new("AB", 0.6, Transforms.Identity());

    [Fact]
    public void CentreOfMass_AndWrench_MatchHandCalculation_OnAStiffMember()
    {
        var f = PreparedFrame.Prepare(LinearFrameTests.Cantilever(2.0, Rigid));
        double q1 = -0.7, q2 = 1.1;
        var r = StructureMountedRobot.Evaluate(f, Arm(), Masses, new[] { q1, q2 }, AtMid);
        Assert.Equal(FrameStatus.Success, r.Status);
        // Rotation about +Y by q maps local +x to (cos q, 0, −sin q).
        double px = 1.2;
        double ux = Math.Cos(q1), uz = -Math.Sin(q1), fx = Math.Cos(q1 + q2), fz = -Math.Sin(q1 + q2);
        var cx = (2.0 * px + 1.5 * (px + 0.15 * ux) + 1.0 * (px + 0.3 * ux + 0.15 * fx)) / 4.5;
        var cz = (2.0 * 0.05 + 1.5 * (0.1 + 0.15 * uz) + 1.0 * (0.1 + 0.3 * uz + 0.15 * fz)) / 4.5;
        Assert.Equal(4.5, r.TotalMassKg, 12);
        Assert.Equal(cx, r.CentreOfMass.X, 9);
        Assert.Equal(cz, r.CentreOfMass.Z, 9);
        Assert.Equal(-4.5 * 9.81, r.Force.Z, 9);
        // M = (c − p) × F with F along −Z: My = (cx − px) · m g.
        Assert.Equal((cx - px) * 4.5 * 9.81, r.Moment.Y, 6);
        Assert.Equal(0, r.Moment.X, 9);
        Assert.Empty(r.Diagnostics);
    }

    [Fact]
    public void PostureChangesTheMoment_AndTheDeflection_MatchesTheClosedForm()
    {
        const double L = 2.0, a = 0.6 * L;
        var f = PreparedFrame.Prepare(LinearFrameTests.Cantilever(L, Tube, ne: 10));
        double ei = Tube.EIy, w = Tube.MassPerMetre * 9.81;
        output.WriteLine("q1 q2 | Fz (N) | My (N·m) | tip uz (mm) | attach uz (mm) | attach ry (mrad) | iterations");
        var tips = new List<double>();
        foreach (var q in new[] { new[] { -1.5, 0.0 }, new[] { -0.8, 1.2 }, new[] { 0.0, 0.0 }, new[] { 0.3, -0.6 }, new[] { 1.5, 0.0 } })
        {
            var r = StructureMountedRobot.Evaluate(f, Arm(), Masses, q, AtMid);
            Assert.Equal(FrameStatus.Success, r.Status);
            Assert.Equal(-4.5 * 9.81, r.Force.Z, 9);
            var P = -r.Force.Z; var M = r.Moment.Y;
            var tip = r.Solution!.Node("B");
            var expected = P * a * a * (3 * L - a) / (6 * ei) + M * a * (2 * L - a) / (2 * ei) + w * Math.Pow(L, 4) / (8 * ei);
            Assert.Equal(-expected, tip.Z, 1e-9 * expected);
            tips.Add(tip.Z);
            output.WriteLine($"{q[0],5:F2} {q[1],5:F2} | {r.Force.Z,7:F2} | {M,7:F3} | {tip.Z * 1000,8:F3} | {r.Attachment!.Displacement.Z * 1000,8:F3} | {r.Attachment.Rotation.Y * 1000,7:F3} | {r.Iterations}");
        }
        // Same mass and attachment point, different posture: the deflection changes by more than 10 %.
        Assert.True(tips.Max() - tips.Min() > 0.1 * Math.Abs(tips.Average()), string.Join(", ", tips));
    }

    [Fact]
    public void RobotBase_FollowsTheDeformedAttachment_AndTheReferenceDoesNotMove()
    {
        var f = PreparedFrame.Prepare(LinearFrameTests.Cantilever(2.0, Tube));
        var mount = Transforms.FromRpy(0, 0, 0.04, 0, 0, 0);   // root 40 mm above the centreline
        var at = new RobotAttachment("AB", 0.6, mount);
        var q = new[] { 0.4, -0.9 };
        var r = StructureMountedRobot.Evaluate(f, Arm(), Masses, q, at);
        var p = r.Attachment!;
        Assert.Equal(Transforms.Multiply(p.DeformedFrame, mount), r.RobotBase);
        // Base origin = deformed centreline point + rotated 40 mm offset; it is not the reference point.
        Assert.True(Math.Abs(r.RobotBase![11] - 0.04) > 1e-4);
        Assert.Equal(p.ReferenceFrame[11] + p.Displacement.Z + 0.04 * p.DeformedFrame[10], r.RobotBase[11], 12);
        // Link frames are base · FK, and the reference frame is the undeformed one.
        var mats = new double[3][]; for (var i = 0; i < 3; i++) mats[i] = new double[16];
        Arm().ComputeLinkTransformsInto(q, mats);
        Assert.Equal(Transforms.Multiply(r.RobotBase, mats[2]), r.LinkFrames![2]);
        Assert.Equal(f.EvaluateMember(f.SelfWeight!, "AB", 0.6).ReferenceFrame, p.ReferenceFrame);
        // No accumulation: the same query gives the same answer.
        var again = StructureMountedRobot.Evaluate(f, Arm(), Masses, q, at);
        Assert.Equal(p.Displacement, again.Attachment!.Displacement);
        Assert.Equal(r.Iterations, again.Iterations);
    }

    [Fact]
    public void MissingMass_NonConvergence_AndLimits_AreExplicit()
    {
        var f = PreparedFrame.Prepare(LinearFrameTests.Cantilever(2.0, Tube));
        var partial = StructureMountedRobot.Evaluate(f, Arm(), Masses.Take(2).ToArray(), new[] { 0.0, 0.0 }, AtMid);
        Assert.Contains(partial.Diagnostics, d => d.Contains("incomplete physical data") && d.Contains("fore"));

        Assert.Throws<InvalidOperationException>(() => StructureMountedRobot.Evaluate(f, Arm(), new[] { new LinkMass("nope", 1) }, new[] { 0.0, 0.0 }, AtMid));
        Assert.Throws<ArgumentOutOfRangeException>(() => StructureMountedRobot.Evaluate(f, Arm(), new[] { new LinkMass("base", -1) }, new[] { 0.0, 0.0 }, AtMid));

        var once = StructureMountedRobot.Evaluate(f, Arm(), Masses, new[] { 0.0, 0.0 }, AtMid, new CouplingOptions { MaxIterations = 1 });
        Assert.Equal(FrameStatus.NonConvergence, once.Status);
        Assert.False(once.WithinLimits);
        Assert.Contains(once.Diagnostics, d => d.Contains("did not converge"));

        var tight = StructureMountedRobot.Evaluate(f, Arm(), Masses, new[] { 0.0, 0.0 }, AtMid, new CouplingOptions { MaxTranslationM = 1e-6 });
        Assert.Equal(FrameStatus.Success, tight.Status);
        Assert.False(tight.WithinLimits);
        Assert.Contains(tight.Diagnostics, d => d.Contains("over the limit"));

        var mech = PreparedFrame.Prepare(LinearFrameTests.Cantilever(2.0, Tube) with { Supports = Array.Empty<FrameSupport>() });
        var none = StructureMountedRobot.Evaluate(mech, Arm(), Masses, new[] { 0.0, 0.0 }, AtMid);
        Assert.Equal(FrameStatus.Mechanism, none.Status);
        Assert.Null(none.Solution);
    }

    [Fact]
    public void Benchmark_PreparedModel_ReusedAcrossRobotStates()
    {
        // Measurements only (hardware varies); asserts only that a solve is cheaper than a preparation.
        output.WriteLine("elements | DOFs | prepare (ms) | solve (µs) | robot state (µs, 25 iter cap)");
        foreach (var ne in new[] { 16, 64, 256 })
        {
            var model = LinearFrameTests.Cantilever(2.0, Tube, ne);
            PreparedFrame.Prepare(model);   // warm-up (JIT)
            var sw = Stopwatch.StartNew();
            var f = PreparedFrame.Prepare(model);
            var prep = sw.Elapsed.TotalMilliseconds;
            const int n = 200;
            sw.Restart();
            for (var i = 0; i < n; i++) f.Solve(new[] { new MemberWrench("AB", i / (double)n, 0, 0, -40, 0, 3, 0) });
            var solve = sw.Elapsed.TotalMilliseconds * 1000 / n;
            var arm = Arm();
            const int m = 50;
            var iters = 0;
            sw.Restart();
            for (var i = 0; i < m; i++) iters += StructureMountedRobot.Evaluate(f, arm, Masses, new[] { -1.5 + 3.0 * i / m, 0.5 }, AtMid).Iterations;
            var state = sw.Elapsed.TotalMilliseconds * 1000 / m;
            output.WriteLine($"{ne,8} | {6 * (ne + 1) - 6,4} | {prep,12:F2} | {solve,10:F1} | {state,10:F1} (mean {iters / (double)m:F1} iterations)");
            Assert.True(solve / 1000 < prep, $"solve {solve} µs vs prepare {prep} ms");
        }
    }
}
