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
    public void CentredGravityMatchesSinglePointForce()
    {
        var model = Beam(8).Model with { Gravity = (0,1,0) };
        var frame = PreparedFrame.Prepare(model);
        var mass = new PreparedFrame.MountedMass("AB",1,1,new(1,0,0),new(1,0,0));
        var direct = frame.CorotationalIncrement(frame.Solve(new[] { new MemberWrench("AB",1,0,1,0) }));
        var result = frame.MountedGravityIncrement(mass);
        Assert.InRange(Math.Abs(result.PeakM-direct.PeakM),0,1e-6);
        Assert.Equal(0.0,frame.MountedGravityIncrement(mass with { Kg=0 }).PeakM);
        Assert.Throws<ArgumentException>(()=>frame.MountedGravityIncrement(mass with { Kg=double.NaN }));
    }

    [Fact]
    public void EccentricGravityRotatesWithSection()
    {
        var frame = PreparedFrame.Prepare(Beam(4).Model with { Gravity = (0,-1,0) });
        var mass = new PreparedFrame.MountedMass("AB",1,2,new(1,0,0),new(1,0,1));
        var q = new double[30];
        q[9] = Math.PI/3;
        var state = frame.MountedState(mass,q);
        Assert.Equal(1.0,state.Moment.X,9);
        Assert.Equal(-Math.Sqrt(3)/2,state.Centre.Y,9);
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
