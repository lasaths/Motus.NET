using Motus.Construction;
using Motus.Construction.Structures;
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

    [Fact]
    public void CapturesTemporarySupportsAndRoundTripsBackwardCompatibly()
    {
        var build = Motion();
        var section = new FrameSection(1e6, 2e3, 2e3, 1e3, 1.0);
        var permanent = new FrameModel(
            [
                new FrameNode("A", 0, 0, 0),
                new FrameNode("M", 0.3, 0.2, 0),
                new FrameNode("D", 0.6, 0, 0)
            ],
            [
                new FrameMember("AM", "A", "M", section),
                new FrameMember("MD", "M", "D", section)
            ],
            [
                new FrameSupport("A", FrameDofs.All),
                new FrameSupport("D", FrameDofs.Ux | FrameDofs.Uy | FrameDofs.Uz)
            ],
            (0, -9.81, 0));

        // Upward point load near M produces negative Y reaction (uplift/tension) on a vertical spring at M
        var solution = PreparedFrame.SolveWithTemporarySupports(
            permanent,
            [new MemberWrench("AM", 1.0, 0, 25.0, 0, 0, 0, 0)],
            new TemporarySpring("M", FrameDofs.Uy, 5e4, 0));

        var peak = Peak(build, .25) with
        {
            TranslationM = solution.MaxTranslationM,
            Solution = solution
        };

        var json = BambooPeakReplay.Write(build, [peak], releaseFraction: 0.72);
        var read = BambooPeakReplay.Read(json, build);
        Assert.Equal(2, read.Version);
        Assert.Equal(0.72, read.ReleaseFraction);
        var field = Assert.Single(read.Fields!);
        Assert.Equal(0.72, field.ReleaseFraction);
        Assert.NotNull(field.ReleasedCurves);
        var support = Assert.Single(field.Supports!);
        Assert.Equal("M", support.NodeId);
        Assert.Equal([0.3, 0.2, 0.0], support.Position);
        Assert.Equal(5e4, support.StiffnessNPerM);
        Assert.True(support.Active);
        Assert.True(support.Uplift);
        Assert.True(support.ReactionN[1] < 0);
        Assert.NotNull(support.ReleaseDeviationM);

        // Invalid releaseFraction is rejected
        Assert.Throws<InvalidDataException>(() => BambooPeakReplay.Write(build, [peak], releaseFraction: 1.2));

        // Legacy payload without Supports / ReleaseFraction / ReleasedCurves still reads cleanly
        var legacy = read with
        {
            ReleaseFraction = null,
            Fields = [new BambooPeakReplay.Field(field.Sample, field.Curves)]
        };
        var legacyRead = BambooPeakReplay.Read(System.Text.Json.JsonSerializer.Serialize(legacy), build);
        Assert.Null(legacyRead.ReleaseFraction);
        Assert.Null(legacyRead.Fields![0].Supports);
        Assert.Null(legacyRead.Fields![0].ReleasedCurves);
    }
}
