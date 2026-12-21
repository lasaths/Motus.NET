using Motus.Construction.Structures;

namespace Motus.Core.Tests;

public class LinearFrameReferenceTestsTemporarySupports
{
    const double P = 15 * 9.81;
    const double K = 30000; // 3 EI / L^3
    static readonly FrameModel Beam = new(
        new[] { new FrameNode("a",0,0,0), new FrameNode("b",1,0,0) },
        new[] { new FrameMember("beam","a","b",new FrameSection(1e7,10000,10000,800,0)) },
        new[] { new FrameSupport("a") }, (0,-9.81,0), 4);

    static FrameSolution Solve(double force, params TemporarySpring[] active)
    {
        var state = PreparedFrame.SolveWithTemporarySupports(Beam,
            new[] { new MemberWrench("beam",1,0,-force,0) }, active);
        Assert.InRange(state.RelativeResidual, 0, 1e-8);
        var reaction = active.Sum(s => s.Reaction(state));
        Assert.Equal(force, state.Reactions["a"][1] + reaction, 7);
        Assert.Equal(force, state.Reactions["a"][5] + reaction, 7);
        if (active.Length > 0) Assert.Equal(reaction, state.Reactions["b"][1], 7);
        return state;
    }

    [Fact]
    public void StressFreeInstallationRetainsRestPositionThroughTighteningAndRelease()
    {
        var initial = Solve(P);
        var spring = TemporarySpring.Install(initial,"b",FrameDofs.Uy,K/2);
        var installed = Solve(P,spring);
        Assert.Equal(-P/K, installed.Node("b").Y, 10);
        Assert.Equal(0, spring.Reaction(installed), 7);
        var partial = Solve(2*P,spring);
        Assert.Equal(P/3, spring.Reaction(partial), 7);
        var full = spring with { Stiffness = K };
        var tightened = Solve(2*P,full);
        Assert.Equal(P/2, full.Reaction(tightened), 7);
        var second = TemporarySpring.Install(tightened,"b",FrameDofs.Uy,K);
        var paired = Solve(2*P,full,second);
        Assert.Equal(0, second.Reaction(paired), 7);
        Assert.Equal(P/2, full.Reaction(paired), 7);
        Assert.Equal(P/4, second.Reaction(Solve(2*P,second)), 7);
        Assert.Equal(-2*P/K, Solve(2*P).Node("b").Y, 10);
        Assert.Equal(0, Solve(0).Node("b").Y, 10);
    }

    [Fact]
    public void ForcedFitAtOriginalDatumSharesLoadAndRemovalRestoresFreeTip()
    {
        var prop = new TemporarySpring("b",FrameDofs.Uy,K,0);
        var forced = Solve(P,prop);
        Assert.Equal(-P/(2*K), forced.Node("b").Y, 10);
        Assert.Equal(P/2, prop.Reaction(forced), 7);
        Assert.Equal(-P/K, Solve(P).Node("b").Y, 10);
        Assert.Throws<ArgumentException>(() => Solve(P,prop with { NodeId = "a" }));
        Assert.Throws<ArgumentOutOfRangeException>(() => Solve(P,prop with { Stiffness = -1 }));
    }
}
