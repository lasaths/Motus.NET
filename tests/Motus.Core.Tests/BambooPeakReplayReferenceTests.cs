using Motus.Construction;
using Key = Motus.Construction.BambooIcdMotion.MotionKey;

namespace Motus.Core.Tests;

public class BambooPeakReplayReferenceTests
{
    private static BambooTrussMotion.TrussBuild Motion() => new()
    {
        Keys =
        [
            new Key { T = 0, Q = new double[5], GL = 24, GR = 40, Hold = 1, BaseOn = "anchor" },
            new Key { T = 1, Q = [20, 10, 0, -10, -20], GL = 20, GR = 10, Hold = 0,
                BaseOn = "anchor", Label = "Release" }
        ],
        Built = ["AT1"]
    };

    private static BambooBuildSearch.StagePeak Peak(BambooTrussMotion.TrussBuild build, double u, bool held = false) =>
        new("AT1", 1, "Release", u, BambooPeakReplay.PlaybackFraction(build.Keys[0], build.Keys[1], u),
            "anchor", held, false, .001);

    [Theory]
    [InlineData(.1)]
    [InlineData(.25)]
    [InlineData(.449243)]
    [InlineData(.8)]
    public void InverseSmoothstepReplaysLinearStructuralPose(double u)
    {
        var build = Motion();
        var peak = Peak(build, u);
        var sample = BambooTrussMotion.SampleState(build.Keys, peak.PlaybackFraction);
        Assert.Equal(20 * u, sample.Q[0], 10);
        Assert.Equal(40 - 30 * u, sample.GR, 10);
        Assert.Null(BambooPeakReplay.ReplayError(build.Keys, peak));
        Assert.NotEqual(u, peak.PlaybackFraction);
    }

    [Fact]
    public void SourceSideOfReleaseMustNotBeShownAsUnloaded()
    {
        var build = Motion();
        var peak = Peak(build, 1, held: true);
        Assert.Contains("not representable", BambooPeakReplay.ReplayError(build.Keys, peak)!);
        Assert.Null(BambooPeakReplay.ReplayError(build.Keys, Peak(build, 1)));
    }

    [Fact]
    public void ReleasedStateIsNotTheSameAsEmpty()
    {
        var build = Motion();
        build.Keys[1].Hold = 2;
        var peak = Peak(build, .25) with { LoadState = 2 };
        Assert.Null(BambooPeakReplay.ReplayError(build.Keys, peak));
        Assert.Throws<InvalidDataException>(() => BambooPeakReplay.Write(build, [peak with { LoadState = 0 }]));
        Assert.Throws<InvalidDataException>(() => BambooPeakReplay.Write(build, [peak with { HoldingPayload = true }]));
    }

    [Fact]
    public void SameTimeAndLabelDoNotIdentifyTheSameMotion()
    {
        var build = Motion();
        var json = BambooPeakReplay.Write(build, [Peak(build, .25)]);
        Assert.Single(BambooPeakReplay.Read(json, build).Peaks);
        build.Keys[1].Q[0] += .01;
        Assert.Throws<InvalidDataException>(() => BambooPeakReplay.Read(json, build));
    }

    [Fact]
    public void RejectsWrongClampAndLinearPlaybackFraction()
    {
        var build = Motion();
        var peak = Peak(build, .25);
        Assert.Throws<InvalidDataException>(() => BambooPeakReplay.Write(build, [peak with { Clamp = "different" }]));
        Assert.Throws<InvalidDataException>(() => BambooPeakReplay.Write(build, [peak with { PlaybackFraction = .25 }]));
    }
}
