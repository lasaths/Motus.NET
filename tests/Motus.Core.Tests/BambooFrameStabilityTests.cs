using Motus.Construction.Structures;
using Motus.Construction;

namespace Motus.Core.Tests;

/// <summary>Frame check used by physics-aware build sequencing (<see cref="BambooBuildSearch.Options.Stability"/>).</summary>
public class BambooFrameStabilityTests
{
    static BambooStructureGraph Cantilever(double length) => new(
        new[] { new BambooStructureGraph.Node("A", 0, 0, 0, true, "anchor-A"), new BambooStructureGraph.Node("B", length, 0, 0, false, null) },
        new[] { new BambooStructureGraph.Edge("AB", "A", "B") });

    [Fact]
    public void Cantilever_MatchesBeamTheory_ForSelfWeightAndTipLoad()
    {
        const double L = 0.24;
        var s = new BambooFrameStability.Settings { ElementsPerMember = 16 };
        double ro = s.OuterRadiusM, ri = ro - s.WallM;
        var I = Math.PI / 4 * (Math.Pow(ro, 4) - Math.Pow(ri, 4));
        var ei = s.YoungModulusPa * I;
        var w = s.MassPerMetre * 9.81;

        var self = BambooFrameStability.Check(Cantilever(L), new[] { "AB" }, s);
        Assert.True(self.Ok, self.Note);
        Assert.Equal(w * Math.Pow(L, 4) / (8 * ei), self.MaxDeflectionM, 0.03 * self.MaxDeflectionM);

        // Robot load: the tip governs.
        var robot = BambooFrameStability.Check(Cantilever(L), new[] { "AB" }, s, "AB");
        var a = L;
        var p = s.RobotMassKg * 9.81;
        var expected = p * a * a * (3 * L - a) / (6 * ei) + w * Math.Pow(L, 4) / (8 * ei);
        Assert.Equal(expected, robot.MaxDeflectionM, 0.03 * expected);
        Assert.Equal(p * a * ro / I + w * L * L / 2 * ro / I, robot.MaxStressPa, 0.05 * robot.MaxStressPa);
    }

    [Fact]
    public void Limits_AndMissingSupport_Reject()
    {
        var tight = BambooFrameStability.Check(Cantilever(0.24), new[] { "AB" }, new BambooFrameStability.Settings { MaxDeflectionM = 1e-4 }, "AB");
        Assert.False(tight.Ok);
        Assert.Contains("sag over", tight.Note);

        var floating = new BambooStructureGraph(
            new[] { new BambooStructureGraph.Node("A", 0, 0, 0, true, "anchor-A"), new BambooStructureGraph.Node("B", 1, 0, 0, false, null),
                    new BambooStructureGraph.Node("C", 2, 0, 0, false, null) },
            new[] { new BambooStructureGraph.Edge("BC", "B", "C") });
        var r = BambooFrameStability.Check(floating, new[] { "BC" });
        Assert.False(r.Ok);
        Assert.Contains("not connected to an anchor", r.Note);
        Assert.True(BambooFrameStability.Check(floating, Array.Empty<string>()).Ok);
        Assert.Throws<ArgumentOutOfRangeException>(() => BambooFrameStability.Check(floating, new[] { "BC" }, new BambooFrameStability.Settings { WallM = 0 }));
    }

    [Fact]
    public void ClosedTriangle_IsStifferThanTheOpenChain()
    {
        var g = new BambooStructureGraph(
            new[] { new BambooStructureGraph.Node("A", 0, 0, 0, true, "anchor-A"), new BambooStructureGraph.Node("M", 0.27, 0, 0, true, "anchor-M"),
                    new BambooStructureGraph.Node("T", 0.135, 0.234, 0, false, null) },
            new[] { new BambooStructureGraph.Edge("AT", "A", "T"), new BambooStructureGraph.Edge("TM", "T", "M"), new BambooStructureGraph.Edge("AM", "A", "M") });
        var open = BambooFrameStability.Check(g, new[] { "AT" }, null, "AT");
        var closed = BambooFrameStability.Check(g, new[] { "AT", "TM" }, null, "AT");
        Assert.True(closed.MaxDeflectionM < open.MaxDeflectionM / 10, $"{closed.Note} vs {open.Note}");
    }

    [Fact]
    public void OneElementPerMember_StillAppliesTheRobotLoad()
    {
        // Regression: with one element a member has no interior node, and the robot load case was dropped.
        var g = new BambooStructureGraph(
            new[] { new BambooStructureGraph.Node("A", 0, 0, 0, true, "anchor-A"), new BambooStructureGraph.Node("B", 0.24, 0, 0, false, null) },
            new[] { new BambooStructureGraph.Edge("AB", "A", "B") });
        var s = new BambooFrameStability.Settings { ElementsPerMember = 1 };
        var self = BambooFrameStability.Check(g, new[] { "AB" }, s);
        var robot = BambooFrameStability.Check(g, new[] { "AB" }, s, "AB");
        Assert.True(robot.MaxDeflectionM > 2 * self.MaxDeflectionM, $"{robot.Note} vs {self.Note}");
    }

    [Fact]
    public void FixedEndsStillHaveInteriorSagWithOneElement()
    {
        var graph = new BambooStructureGraph(
            new[] { new BambooStructureGraph.Node("A", 0, 0, 0, true, "a"),
                    new BambooStructureGraph.Node("B", 1, 0, 0, true, "b") },
            new[] { new BambooStructureGraph.Edge("AB", "A", "B") });
        var report = BambooFrameStability.Check(graph, new[] { "AB" }, new BambooFrameStability.Settings { ElementsPerMember = 1 });
        Assert.True(report.MaxDeflectionM > 0 && double.IsFinite(report.MaxDeflectionM));
        Assert.True(report.MaxStressPa > 0 && double.IsFinite(report.MaxStressPa));
    }

    [Fact]
    public void UniformMassCentreTransformsAcrossBaseSwap()
    {
        var q = new[] { -75.0, 30, -60, 35, 20 };
        var l = BambooGripKinematics.UniformCom(BambooGripKinematics.Gripper.L, q);
        var r = BambooGripKinematics.UniformCom(BambooGripKinematics.Gripper.R, q);
        var point = BambooGripKinematics.Pos(BambooGripKinematics.Mul(BambooGripKinematics.Tlr(q),
            BambooGripKinematics.Trans(r.X, r.Y, r.Z)));
        Assert.Equal(l.X, point.X, 10);
        Assert.Equal(l.Y, point.Y, 10);
        Assert.Equal(l.Z, point.Z, 10);
    }

    [Fact]
    public void ParkedCaneLoadsTheConnectorOverItsPhysicalLength()
    {
        var settings = new BambooFrameStability.Settings();
        var relay = new BambooTrussLayout.MemberDef("AB>B/z+", "park", "", default!, default!,
            (.24,0,0), (.24,0,.30), "B", "", .24);
        var frame = BambooBuildSearch.ParkedFrame(Cantilever(.24), new() { "AB" }, relay, settings);
        var solution = frame.SelfWeight!;
        var w = settings.MassPerMetre * 9.81 * .24;
        Assert.Equal(2 * w, solution.Reactions["A"][1], 7);
        Assert.Equal(w * .15, Math.Abs(solution.Reactions["A"][3]), 7);
        Assert.Equal(.03, frame.EvaluateMember(solution, relay.Id, 0).ReferenceFrame[11], 8);
        Assert.Equal(.27, frame.EvaluateMember(solution, relay.Id, 1).ReferenceFrame[11], 8);
    }

    [Fact]
    public void ClampLimitsIncludeExternalSupportsAndRejectNonfiniteInputs()
    {
        var cap = new GripCapacity(1, 100);
        var load = BambooBuildSearch.ClampWrench("stake", BambooGripKinematics.Identity(),
            new[] { new LinkMass("body", 1, .2, 0, 0) });
        var failures = new List<string>();
        cap.Check(0, load, failures);
        Assert.Single(failures);
        Assert.Equal(-1.962, load.Moment.Z, 8);
        var settings = new BambooFrameStability.Settings { ClampCapacity = cap, RobotMassKg = 1 };
        Assert.False(BambooFrameStability.Check(Cantilever(.24), new[] { "AB" }, settings, "AB").Ok);
        Assert.Throws<ArgumentOutOfRangeException>(() => BambooFrameStability.Check(Cantilever(.24),
            Array.Empty<string>(), settings with { MaxStressPa = double.PositiveInfinity }));
        Assert.Throws<ArgumentOutOfRangeException>(() => BambooFrameStability.Check(Cantilever(.24),
            Array.Empty<string>(), settings with { MaxDeflectionM = double.PositiveInfinity }));
    }

    [Fact]
    public void JawOnlyMotionSamplesBothHoldStatesAndBoundsPlateContact()
    {
        var c = MotionConstraints.Current;
        var q = new double[6];
        var samples = BambooTrussPlanner.SegmentSamples(q, q, 14, 40, 14, 14, 1, 2, c.VerifyStepDeg, c);
        Assert.Contains(samples, s => s.U < 1 && s.Hold == 1);
        Assert.Contains(samples, s => s.U < 1 && s.Hold == 2);
        Assert.True(BambooBuildSearch.PlateOverlap(.025, 0, .020, .01, .012));
        Assert.False(BambooBuildSearch.PlateOverlap(.033, 0, .020, .01, .012));
    }
}
