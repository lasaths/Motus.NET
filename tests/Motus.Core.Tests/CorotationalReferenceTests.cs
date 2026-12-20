using Motus.Construction.Structures;

namespace Motus.Core.Tests;

public class CorotationalReferenceTests
{
    static PreparedFrame Beam(int n, bool rotated = false) => PreparedFrame.Prepare(new FrameModel(
        new[] { new FrameNode("A",0,0,0), new FrameNode("B",rotated ? 0 : 1,0,rotated ? 1 : 0) },
        new[] { new FrameMember("AB","A","B",new FrameSection(1e5,1,1,1,0)) },
        new[] { new FrameSupport("A") }, (0,0,0), n));

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void TipLoadMatchesIndependentElastica(bool rotated)
    {
        var frame = Beam(16,rotated);
        var solution = frame.Solve(new[] { new MemberWrench("AB",1,0,1,0) });
        var result = frame.CorotationalIncrement(solution);
        Assert.InRange(Math.Abs(result.U[7] - .3017227426664387),0,1e-4);
        Assert.InRange(result.Residual,0,2e-6);
        Assert.Throws<ArithmeticException>(() => frame.CorotationalIncrement(solution,1,1));
    }

    [Fact]
    public void TwistAndZeroIncrement()
    {
        var frame = Beam(4);
        var solution = frame.Solve(new[] { new MemberWrench("AB",1,0,0,0,.25) });
        Assert.Equal(.25,frame.CorotationalIncrement(solution).U[9],5);
        Assert.Equal(0.0,frame.CorotationalIncrement(frame.SelfWeight!).PeakM);
    }
}
