using Motus.Construction.Structures;

namespace Motus.Core.Tests;

/// <summary>Linear buckling estimate against Euler loads.</summary>
public class FrameBucklingTests
{
    const double L = 3.0, P = 100;
    static readonly FrameSection Sec = FrameSection.Tube(12e9, 12e9 / 2.6, 0, 0.03, 0.005);

    static (PreparedFrame Frame, FrameSolution Solution) Column(FrameEndConnection? ends, double fz)
    {
        var model = new FrameModel(new[] { new FrameNode("A", 0, 0, 0), new FrameNode("B", 0, 0, L) },
            new[] { new FrameMember("AB", "A", "B", Sec, ends, ends) },
            ends is null ? new[] { new FrameSupport("A") } : new[] { new FrameSupport("A"), new FrameSupport("B", FrameDofs.All & ~FrameDofs.Uz) },
            (0, 0, -9.81), 8);
        var f = PreparedFrame.Prepare(model);
        Assert.Equal(FrameStatus.Success, f.Status);
        return (f, f.Solve(new[] { new MemberWrench("AB", 1, 0, 0, fz) }));
    }

    [Fact]
    public void Cantilever_Column_GivesTheEulerLoad()
    {
        var (f, s) = Column(null, -P);
        var b = f.LinearBuckling(s);
        Assert.True(b.Converged);
        var euler = Math.PI * Math.PI * Sec.EIy / (4 * L * L);
        Assert.True(Math.Abs(b.LoadFactor * P - euler) < 1e-5 * euler, $"{b.LoadFactor * P} vs {euler}");
        Assert.Equal(1.0, b.Mode!.Max(Math.Abs), 12);
    }

    [Fact]
    public void PinnedEnds_GiveTheEulerLoad_ThroughTheCondensedElements()
    {
        var (f, s) = Column(FrameEndConnection.Pinned, -P);
        var b = f.LinearBuckling(s);
        Assert.True(b.Converged);
        var euler = Math.PI * Math.PI * Sec.EIy / (L * L);
        // 8 elements; the released ends condense K_G with the elastic map, so the tolerance is wider.
        Assert.True(Math.Abs(b.LoadFactor * P - euler) < 1e-4 * euler, $"{b.LoadFactor * P} vs {euler}");
    }

    [Fact]
    public void Tension_HasNoBucklingLoad()
    {
        var (f, s) = Column(null, P);
        Assert.True(double.IsPositiveInfinity(f.LinearBuckling(s).LoadFactor));
    }

    [Fact]
    public void CompressionBeforeMidpointIsIntegrated()
    {
        var (original, _) = Column(null, -P);
        var f = PreparedFrame.Prepare(original.Model with { ElementsPerMember = 1 });
        var result = f.LinearBuckling(f.Solve(new[] { new MemberWrench("AB", 0.25, 0, 0, -P) }));
        Assert.True(result.Converged && double.IsFinite(result.LoadFactor) && result.LoadFactor > 0);
    }

    [Fact]
    public void CompressedColumnWithNoLateralModeIsUnresolved()
    {
        var (original, _) = Column(FrameEndConnection.Pinned, -P);
        var f = PreparedFrame.Prepare(original.Model with { ElementsPerMember = 1 });
        var result = f.LinearBuckling(f.Solve(new[] { new MemberWrench("AB", 1, 0, 0, -P) }));
        Assert.False(result.Converged);
    }

    [Fact]
    public void CompressionAmplifiesDriftAndAnUnstableTangentFails()
    {
        var (f, _) = Column(null, -P);
        var critical = Math.PI * Math.PI * Sec.EIy / (4 * L * L);
        FrameSolution Case(double ratio) => f.Solve(new[] { new MemberWrench("AB", 1, 1, 0, -ratio * critical) });
        var stable = Case(0.5);
        var drift = f.SecondOrderDrift(stable);
        Assert.True(drift.HasValue && drift.Value.TranslationM > stable.MaxTranslationM);
        var limits = new CouplingOptions { CheckSecondOrderDrift = true, MaxTranslationM = 0.003 };
        Assert.Equal(drift!.Value.TranslationM / 0.003, StructureTrajectoryValidator.Utilisation(stable, limits), 8);
        Assert.Null(f.SecondOrderDrift(Case(1.1)));
    }

    [Fact]
    public void LargerTensileModeDoesNotHideForwardBuckling()
    {
        var f = PreparedFrame.Prepare(new FrameModel(
            new[] { new FrameNode("A", 0, 0, 0), new FrameNode("B", 0, 0, L),
                    new FrameNode("C", 1, 0, 0), new FrameNode("D", 1, 0, L) },
            new[] { new FrameMember("AB", "A", "B", Sec), new FrameMember("CD", "C", "D", Sec) },
            new[] { new FrameSupport("A"), new FrameSupport("C") }, (0, 0, 0)));
        var solution = f.Solve(new[] { new MemberWrench("AB", 1, 0, 0, -P), new MemberWrench("CD", 1, 0, 0, 10 * P) });
        var result = f.LinearBuckling(solution);
        var critical = Math.PI * Math.PI * Sec.EIy / (4 * L * L);
        Assert.True(result.Converged && Math.Abs(result.LoadFactor * P / critical - 1) < 1e-5);
    }

    [Fact]
    public void ResolvedCantileverCannotMaskUnresolvedPinnedColumn()
    {
        var pin = FrameEndConnection.Pinned;
        var model = new FrameModel(new[] { new FrameNode("A",0,0,0), new FrameNode("B",0,0,L),
            new FrameNode("C",1,0,0), new FrameNode("D",1,0,L) },
            new[] { new FrameMember("AB","A","B",Sec,pin,pin), new FrameMember("CD","C","D",Sec) },
            new[] { new FrameSupport("A"), new FrameSupport("B", FrameDofs.All & ~FrameDofs.Uz), new FrameSupport("C") },
            (0,0,-9.81), 1);
        var loads = new[] { new MemberWrench("AB",1,0,0,-6000), new MemberWrench("CD",1,0,0,-100) };
        var coarse = PreparedFrame.Prepare(model);
        Assert.False(coarse.LinearBuckling(coarse.Solve(loads)).Converged);
        var fine = PreparedFrame.Prepare(model with { ElementsPerMember = 8 });
        Assert.InRange(fine.LinearBuckling(fine.Solve(loads)).LoadFactor, 0.71, 0.74);
    }
}
