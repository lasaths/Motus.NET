using Motus.Construction.Structures;

namespace Motus.Core.Tests;

public class LinearFrameReferenceTestsConnectors
{
    static PreparedFrame ConnectorBeam(FrameEndConnection end, bool fixedTip)
    {
        var section = new FrameSection(1e7, 1000, 1000, 800, 0);
        return PreparedFrame.Prepare(new FrameModel(
            new[] { new FrameNode("a",0,0,0), new FrameNode("b",1,0,0) },
            new[] { new FrameMember("beam","a","b",section,end,fixedTip ? end : null) },
            fixedTip ? new[] { new FrameSupport("a"), new FrameSupport("b") }
                     : new[] { new FrameSupport("a") },
            (0,0,0), 4));
    }

    [Fact]
    public void ConnectorCantileverSeparatesSlipAndRotation()
    {
        const double force = 15 * 9.81;
        const double moment = force * 0.2;
        foreach (var k in new[] { 10000d, double.PositiveInfinity })
        foreach (var s in new[] { 1e6, double.PositiveInfinity })
        {
            var frame = ConnectorBeam(new FrameEndConnection(Uy:s, Uz:s, Ry:k, Rz:k), false);
            var solution = frame.Solve(new[] { new MemberWrench("beam",1,0,-force,0,0,0,-moment) });
            var tip = solution.Node("b");
            var rotation = (force+moment)/k;
            Assert.Equal(force/3000 + moment/2000 + rotation + force/s, -tip.Y, 9);
            Assert.Equal(force/2000 + moment/1000 + rotation, -tip.Rz, 9);
            Assert.Equal(force, solution.Reactions["a"][1], 7);
            Assert.Equal(force+moment, solution.Reactions["a"][5], 7);
        }
    }

    [Fact]
    public void ConnectorSymmetricBeamTransfersEndMomentFromPinToFixity()
    {
        const double force = 120;
        foreach (var k in new[] { 0d, 2000d, double.PositiveInfinity })
        {
            var frame = ConnectorBeam(FrameEndConnection.BendingSprings(k,k), true);
            var solution = frame.Solve(new[] { new MemberWrench("beam",0.5,0,-force,0) });
            var moment = double.IsInfinity(k) ? force/8 : force/8 * k/(k+2000);
            Assert.Equal(moment, solution.Reactions["a"][5], 7);
            Assert.Equal(-moment, solution.Reactions["b"][5], 7);
            Assert.Equal(force/2, solution.Reactions["a"][1], 7);
            Assert.Equal(force/2, solution.Reactions["b"][1], 7);
        }
    }
}
