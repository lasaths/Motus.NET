using Motus.Construction.Structures;

namespace Motus.Core.Tests;

/// <summary>Member end connections, support springs, exact in-element response and stress against closed forms.</summary>
public class FrameConnectionTests
{
    const double L = 2.0;
    static readonly FrameSection Sec = FrameSection.Tube(12e9, 12e9 / 2.6, 700, 0.03, 0.005);
    static double EI => Sec.EIy;

    static PreparedFrame Beam(FrameSupport[] supports, FrameEndConnection? endA = null, FrameEndConnection? endB = null,
        FrameSection? section = null, int ne = 4, double gz = 0)
    {
        var model = new FrameModel(new[] { new FrameNode("A", 0, 0, 0), new FrameNode("B", L, 0, 0) },
            new[] { new FrameMember("AB", "A", "B", section ?? Sec, endA, endB) }, supports, (0, 0, gz), ne);
        var f = PreparedFrame.Prepare(model);
        Assert.Equal(FrameStatus.Success, f.Status);
        return f;
    }

    static void Near(double expected, double actual, double rel = 1e-9) =>
        Assert.True(Math.Abs(expected - actual) <= rel * Math.Abs(expected) + 1e-15, $"expected {expected:E9}, actual {actual:E9}");

    [Theory]
    [InlineData(1)]
    [InlineData(3)]
    [InlineData(8)]
    public void ClampedBeam_InteriorPeakAndSingleCapsuleBound(int elements)
    {
        var frame = Beam([new FrameSupport("A"), new FrameSupport("B")], ne: elements, gz: -9.81);
        var solution = frame.SelfWeight!;
        double sag = Sec.MassPerMetre * 9.81 * Math.Pow(L, 4) / (384 * EI);
        if (elements == 1) Assert.Equal(0, solution.MaxNodeTranslationM);
        Assert.True(solution.MaxTranslationM > 0.00001);
        Assert.InRange(solution.MaxTranslationM, sag - 1e-14, sag + 1e-12);
        var scene = StructureTrajectoryValidator.DeformedScene(frame, solution,
            new TrajectoryCheckOptions { CapsulesPerMember = 1, MemberRadiusM = .03 });
        Assert.True(Assert.Single(scene.Objects).ExtentX >= .03 + sag - 1e-14);
    }

    [Fact]
    public void PinnedEnds_GiveTheSimplySupportedBeam()
    {
        var f = Beam(new[] { new FrameSupport("A"), new FrameSupport("B") }, FrameEndConnection.Pinned, FrameEndConnection.Pinned, gz: -9.81);
        var q = Sec.MassPerMetre * 9.81;
        var s = f.SelfWeight!;
        Near(-5 * q * Math.Pow(L, 4) / (384 * EI), f.EvaluateMember(s, "AB", 0.5).Displacement.Z);
        var x = 0.3 * L; // inside an element: exact through the clamped in-element term
        Near(-q * x * (L * L * L - 2 * L * x * x + x * x * x) / (24 * EI), f.EvaluateMember(s, "AB", 0.3).Displacement.Z);
        var ends = s.EndForces("AB");
        Assert.True(Math.Abs(ends.EndA[4]) < 1e-9 && Math.Abs(ends.EndB[4]) < 1e-9, "end moments must be zero");
        Assert.True(Math.Abs(s.Reactions["A"][4]) < 1e-9, "the support takes no moment through a pinned end");
        Near(q * L / 2, s.Reactions["A"][2]);
    }

    [Fact]
    public void RootRotationalSpring_AddsPL2OverK()
    {
        const double k = 2000, p = 50;
        var f = Beam(new[] { new FrameSupport("A") }, FrameEndConnection.BendingSprings(k, k));
        var tip = f.Solve(new[] { new MemberWrench("AB", 1, 0, 0, -p) }, includeSelfWeight: false).Node("B");
        Near(-(p * L * L * L / (3 * EI) + p * L * L / k), tip.Z);
    }

    [Fact]
    public void AxialEndSpring_ActsInSeries()
    {
        const double k = 5e6, p = 1000;
        var f = Beam(new[] { new FrameSupport("A") }, new FrameEndConnection(Ux: k));
        Near(p * (L / Sec.EA + 1 / k), f.Solve(new[] { new MemberWrench("AB", 1, p, 0, 0) }, false).Node("B").X);
    }

    [Fact]
    public void SupportSpring_ProposTheTip_AndReportsItsForce()
    {
        const double ks = 800, p = 40;
        var f = Beam(new[] { new FrameSupport("A"), new FrameSupport("B", FrameDofs.None, new double[] { 0, 0, ks, 0, 0, 0 }) });
        var s = f.Solve(new[] { new MemberWrench("AB", 1, 0, 0, -p) }, false);
        var d = -p / (3 * EI / (L * L * L) + ks);
        Near(d, s.Node("B").Z);
        Near(-ks * d, s.Reactions["B"][2]);
        Near(p, s.Reactions["A"][2] + s.Reactions["B"][2]);
        Assert.True(s.RelativeResidual < 1e-10);
    }

    [Fact]
    public void TorsionReleasedAtBothEnds_IsUnstable()
    {
        FrameModel Model(int ne) => new(new[] { new FrameNode("A", 0, 0, 0), new FrameNode("B", L, 0, 0) },
            new[] { new FrameMember("AB", "A", "B", Sec, new FrameEndConnection(Rx: 0), new FrameEndConnection(Rx: 0)) },
            new[] { new FrameSupport("A"), new FrameSupport("B") }, (0, 0, 0), ne);
        // One element: the element itself cannot carry torsion. More elements: the interior nodes can spin freely.
        Assert.Throws<ArgumentException>(() => PreparedFrame.Prepare(Model(1)));
        Assert.Equal(FrameStatus.Mechanism, PreparedFrame.Prepare(Model(4)).Status);
    }

    [Fact]
    public void LoadInsideOneElement_IsExact()
    {
        const double p = 30, a = 0.4 * L;
        var f = Beam(new[] { new FrameSupport("A") }, ne: 1);
        var s = f.Solve(new[] { new MemberWrench("AB", 0.4, 0, 0, -p) }, false);
        Near(-p * a * a * a / (3 * EI), f.EvaluateMember(s, "AB", 0.4).Displacement.Z);
        Near(-p * a * a * (3 * L - a) / (6 * EI), s.Node("B").Z);
        Near(-p * a * a * (3 * L - a) / (6 * EI), f.EvaluateMember(s, "AB", 1).Displacement.Z);
        var w = f.SelfWeight!;
        Assert.Equal(0, w.MaxNodeTranslationM);
        var g = Beam(new[] { new FrameSupport("A") }, ne: 1, gz: -9.81);
        var q = Sec.MassPerMetre * 9.81;
        Near(-q * Math.Pow(L, 4) / (8 * EI), g.SelfWeight!.Node("B").Z);
        var x = 0.7 * L;
        Near(-q * x * x * (6 * L * L - 4 * L * x + x * x) / (24 * EI), g.EvaluateMember(g.SelfWeight!, "AB", 0.7).Displacement.Z);
    }

    [Fact]
    public void Stress_IsTheRootMomentOverW()
    {
        const double p = 25;
        var f = Beam(new[] { new FrameSupport("A") }, ne: 2);
        var s = f.Solve(new[] { new MemberWrench("AB", 1, 0, 0, -p) }, false);
        Near(p * L / Sec.Wy, s.MaxStressPa);
        Assert.Equal("AB", s.MaxStressMember);
        var noData = Beam(new[] { new FrameSupport("A") }, section: Sec with { AreaM2 = 0, Wy = 0, Wz = 0 });
        Assert.True(double.IsNaN(noData.Solve(new[] { new MemberWrench("AB", 1, 0, 0, -p) }, false).MaxStressPa));
    }

    [Fact]
    public void StressLimit_IsChecked_ForTheRobotLoad()
    {
        var f = Beam(new[] { new FrameSupport("A") }, ne: 2, gz: -9.81);
        var tree = new Motus.Geometry.KinematicTree("body", new[] { new Motus.Geometry.KinematicLink("body") },
            Array.Empty<Motus.Geometry.KinematicJoint>(), 0, Array.Empty<int>());
        var masses = new[] { new LinkMass("body", 2, 0, 0, 0) };
        var fk = new Motus.Geometry.TreeForwardKinematics(tree);
        var at = new RobotAttachment("AB", 1, Motus.Geometry.Transforms.Identity());
        var root = (2 * 9.81 * L + Sec.MassPerMetre * 9.81 * L * L / 2) / Sec.Wy; // robot at the tip plus self-weight
        Assert.True(Math.Abs(StructureMountedRobot.Evaluate(f, fk, masses, Array.Empty<double>(), at).Solution!.MaxStressPa - root) < 1e-6 * root);
        var pass = StructureMountedRobot.Evaluate(f, fk, masses, Array.Empty<double>(), at, new CouplingOptions { MaxStressPa = 2 * root });
        var fail = StructureMountedRobot.Evaluate(f, fk, masses, Array.Empty<double>(), at, new CouplingOptions { MaxStressPa = 0.5 * root });
        Assert.True(pass.WithinLimits);
        Assert.False(fail.WithinLimits);
        Assert.Contains(fail.Diagnostics, m => m.Contains("stress"));
    }

    [Fact]
    public void MixedLoadingFindsPeakBetweenLoadStations()
    {
        var f = Beam(new[] { new FrameSupport("A"), new FrameSupport("B") },
            FrameEndConnection.Pinned, FrameEndConnection.Pinned, Sec with { MassPerMetre = 1 }, 1, -1);
        var s = f.Solve(new[] { new MemberWrench("AB", 0.25, 0, 0, -1) });
        Near(0.1953125 * L * L / Sec.Wy, s.MaxStressPa);
    }

    [Fact]
    public void CircularBendingIsInvariantAndPartialSectionsAreUnknown()
    {
        var load = new[] { new MemberWrench("AB", 1, 0, 3, 4) };
        var supports = new[] { new FrameSupport("A") };
        Near(5 * L / Sec.Wy, Beam(supports).Solve(load).MaxStressPa);
        Assert.True(double.IsNaN(Beam(supports, section: Sec with { Wy = 0 }).Solve(load).MaxStressPa));
    }

    [Fact]
    public void PureTorsionHasShearEvenWithoutBending()
    {
        var f = Beam(new[] { new FrameSupport("A") });
        var result = f.Solve(new[] { new MemberWrench("AB", 1, 0, 0, 0, 10) });
        Near(10 / (2 * Sec.Wy), result.MaxShearPa);
    }

    [Fact]
    public void NominalPostCannotFitBelowSaggedTip()
    {
        var model = new FrameModel(new[] { new FrameNode("A", 0, 0, 1), new FrameNode("B", 2, 0, 1), new FrameNode("C", 2, 0, 0) },
            new[] { new FrameMember("AB", "A", "B", Sec), new FrameMember("BC", "B", "C", Sec) },
            new[] { new FrameSupport("A"), new FrameSupport("C") }, (0, 0, -9.81));
        var beam = PreparedFrame.Prepare(model with { Members = model.Members.Take(1).ToArray() });
        var loaded = beam.Solve(new[] { new MemberWrench("AB", 1, 0, 0, -10) });
        var post = model.Members[1];
        Assert.True(StagedFrame.InstallationMismatch(model, post, loaded)
            < StagedFrame.InstallationMismatch(model, post, beam.SelfWeight!));
        var staged = StagedFrame.Prepare(model, new[] { new AssemblyStage("beam", new[] { "AB" }),
            new AssemblyStage("post", new[] { "BC" }) { FitToleranceM = 1e-6 } });
        Assert.Equal(FrameStatus.IncompatibleAttachment, staged.Status);
        Assert.Contains("length mismatch", staged.Note);
    }
}
