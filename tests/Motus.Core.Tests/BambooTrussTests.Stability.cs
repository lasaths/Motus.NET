using Motus.Construction;
using Motus.Construction.Structures;

namespace Motus.Core.Tests;

public partial class BambooTrussTests
{
    /// <summary>
    /// Physics-aware sequencing on the Warren example: with the historical 1 kg frame check on every partial
    /// structure stands, the search still completes 7/7 and derives the same planner-confirmed sequence.
    /// </summary>
    [Fact]
    public void BuildSearch_WithStabilityCheck_StillDerivesTheShippedSequence()
    {
        BambooTrussMotion.UseCell(Cell);
        var r = BambooBuildSearch.Run(Cell, new BambooBuildSearch.Options { Stability = new BambooFrameStability.Settings { RobotMassKg = 1, RetainPeakFields = true } }, _out.WriteLine);
        Assert.True(r.Complete, string.Join("\n", r.Log));
        Assert.DoesNotContain(r.Log, l => l.Contains("stability check", StringComparison.Ordinal));
        Assert.Equal(System.Text.Json.JsonSerializer.Serialize(BambooTrussMotion.ShippedTasks()), System.Text.Json.JsonSerializer.Serialize(r.Tasks));
        var build = Assert.IsType<BambooTrussMotion.TrussBuild>(r.VerifiedBuild);
        Assert.NotEmpty(build.Keys);
        Assert.Contains(build.Keys, k => k.Base == "L");
        Assert.Contains(build.Keys, k => k.Base == "R");
        Assert.Equal(build.Built, r.StructuralPeaks.Select(x => x.Placement));
        foreach (var peak in r.StructuralPeaks)
        {
            Assert.InRange(peak.KeyIndex, 1, build.Keys.Count - 1);
            var key = build.Keys[peak.KeyIndex];
            var previous = build.Keys[peak.KeyIndex - 1];
            Assert.Equal(key.Label, peak.Label);
            Assert.InRange(peak.SegmentFraction, 0, 1);
            Assert.InRange(peak.PlaybackFraction, previous.T - 1e-12, key.T + 1e-12);
            Assert.Equal(BambooPeakReplay.PlaybackFraction(previous, key, peak.SegmentFraction), peak.PlaybackFraction, 12);
            Assert.InRange(peak.TranslationM, 0, 0.005);
            Assert.Equal(peak.LoadState == 1, peak.HoldingPayload);
            Assert.Contains(peak.LoadState, new[] { previous.Hold, key.Hold });
            Assert.NotNull(peak.Solution);
            Assert.Equal(peak.TranslationM, peak.Solution.MaxTranslationM);
            Assert.InRange(peak.SelfWeightTranslationM, 0, 0.005);
            _out.WriteLine($"Self-weight {peak.Placement}: {peak.SelfWeightTranslationM:G9} m");
            _out.WriteLine($"Stage peak {peak.Placement}: key {peak.KeyIndex}, {peak.Label}, u={peak.SegmentFraction:G8}, playback={peak.PlaybackFraction:G9}, clamp={peak.Clamp}, payload={peak.HoldingPayload}, mounted={peak.RobotOnFrame}, translation={peak.TranslationM:G9} m");
        }
        Assert.True(r.StructuralPeaks.Max(x => x.TranslationM) > 0);
        var replay = BambooPeakReplay.Write(build, r.StructuralPeaks);
        var imported = BambooPeakReplay.Read(replay, build);
        Assert.Equal(2, imported.Version);
        var fields = imported.Fields!;
        Assert.Equal(r.StructuralPeaks.Count(), fields.Length);
        foreach (var field in fields)
        {
            var solution = r.StructuralPeaks.Single(p => p.Placement == field.Sample.Placement).Solution!;
            Assert.Equal(solution.Frame.Model.Members.Select(m => m.Id), field.Curves.Select(c => c.Member));
            foreach (var curve in field.Curves)
            for (var i = 0; i <= 32; i++)
            {
                var point = solution.Frame.EvaluateMember(solution, curve.Member, i / 32.0);
                var a = point.ReferenceFrame;
                var (x, y, z) = point.Displacement;
                Assert.Equal(new[] { a[3], a[7], a[11], x, y, z }, curve.Points[i]);
            }
        }
        var swapped = imported with { Fields = Enumerable.Reverse(fields).ToArray() };
        Assert.Throws<InvalidDataException>(() => BambooPeakReplay.Read(System.Text.Json.JsonSerializer.Serialize(swapped), build));
        var governing = imported.Peaks.MaxBy(p => p.TranslationM)!;
        Assert.Null(BambooPeakReplay.ReplayError(build.Keys, governing));
        var shipped = Assert.IsType<BambooTrussMotion.TrussBuild>(BambooTrussMotion.LoadCachedDefaultPlan());
        // The default viewer must either match the verified motion or refuse it.
        BambooPeakReplay.Read(replay, shipped);
        _out.WriteLine($"Governing structural replay: {governing.PlaybackFraction:G12}, key {governing.KeyIndex}, load state {governing.LoadState}");
        var html = BambooPeakReport.Render(r.StructuralPeaks, amplification: 100);
        var document = System.Xml.Linq.XDocument.Parse(html);
        Assert.Equal(build.Built.Count, document.Descendants("details").Count());
        Assert.Single(document.Descendants("details"), d => d.Attribute("open") is not null);
        Assert.Equal(build.Built.Count, document.Descendants(System.Xml.Linq.XName.Get("svg", "http://www.w3.org/2000/svg")).Count());
        var directory = Environment.GetEnvironmentVariable("MOTUS_EVIDENCE_DIRECTORY");
        if (!string.IsNullOrEmpty(directory))
        {
            Directory.CreateDirectory(directory);
            File.WriteAllText(Path.Combine(directory, "warren-peaks.html"), html);
            File.WriteAllText(Path.Combine(directory, "warren-replay.json"), replay);
            File.WriteAllText(Path.Combine(directory, "warren-peaks.json"),
                System.Text.Json.JsonSerializer.Serialize(r.StructuralPeaks));
        }
        foreach (var member in build.Built)
            Assert.EndsWith(":Open", Assert.Single(build.Keys, k => k.ReleasedMember == member).Label);
        var graph = BambooStructureGraph.FromLayout();
        for (var n = 1; n <= r.Order.Count; n++)
        {
            var report = BambooFrameStability.Check(graph, r.Order.Take(n).Select(c => c.MemberId));
            _out.WriteLine($"{n}/7 {report.Note}");
            Assert.True(report.Ok, report.Note);
        }
    }

    [Fact]
    public void BuildSearch_WithStabilityCheck_Assumed15KgExceedsShippedMotionLimit()
    {
        BambooTrussMotion.UseCell(Cell);
        var limits = new BambooFrameStability.Settings();
        Assert.Equal(15.0, limits.RobotMassKg);
        Assert.Equal(0.005, limits.MaxDeflectionM);
        // Diagnostic only. Collect the whole reference path even after a limit is exceeded.
        var demand = limits with { MaxDeflectionM = 1.0, MaxStressPa = 1e12, RetainPeakFields = true };
        var result = BambooBuildSearch.Run(Cell, new BambooBuildSearch.Options { Stability = demand }, _out.WriteLine);
        Assert.True(result.Complete, string.Join("\n", result.Log));
        var build = Assert.IsType<BambooTrussMotion.TrussBuild>(result.VerifiedBuild);
        var replay = BambooPeakReplay.Write(build, result.StructuralPeaks);
        var shipped = Assert.IsType<BambooTrussMotion.TrussBuild>(BambooTrussMotion.LoadCachedDefaultPlan());
        var peaks = BambooPeakReplay.Read(replay, shipped).Peaks;
        foreach (var peak in peaks)
        {
            Assert.Equal(15.0, peak.RobotMassKg.GetValueOrDefault());
            _out.WriteLine($"15 kg demand {peak.Placement}: {peak.TranslationM * 1000:F5} mm, key {peak.KeyIndex}, clamp {peak.Clamp}, hold {peak.LoadState}");
        }
        var worst = peaks.MaxBy(p => p.TranslationM)!;
        Assert.True(worst.TranslationM > limits.MaxDeflectionM);
        Assert.Equal(85, worst.KeyIndex);
        Assert.Equal(0, worst.LoadState);
        var original = result.StructuralPeaks.Single(p => p.Placement == worst.Placement).Solution!;
        var staged = original.Frame;
        var point = Assert.Single(staged.RecoverPointLoads(original));
        _out.WriteLine($"MD applied wrench {point}");
        var bare = PreparedFrame.Prepare(staged.Model);
        var direct = bare.Solve(new[] { point });
        _out.WriteLine($"MD unstaged nodal {PreparedFrame.NodalPeak(direct.U)*1000:G10} mm, bound {direct.MaxTranslationM*1000:G10} mm");
        Assert.Equal(staged.SelfWeight!.U, staged.CorotationalIncrement(staged.SelfWeight!).U);
        foreach (var kg in new[] { 1,5,10,15 })
        {
            var scale = kg/15.0;
            var load = new MemberWrench(point.MemberId,point.T,point.Fx*scale,point.Fy*scale,
                point.Fz*scale,point.Mx*scale,point.My*scale,point.Mz*scale);
            var linear = staged.Solve(new[] { load });
            if (kg==15) Assert.Equal(original.MaxTranslationM,linear.MaxTranslationM,8);
            var nonlinear = staged.CorotationalIncrement(linear);
            _out.WriteLine($"MD {kg} kg: staged nodal {PreparedFrame.NodalPeak(linear.U)*1000:G10} mm, bound {linear.MaxTranslationM*1000:G10} mm, nonlinear nodal {nonlinear.PeakM*1000:G10} mm, residual {nonlinear.Residual:G5}, iterations {nonlinear.Iterations}");
            Assert.InRange(nonlinear.Residual,0,2e-6);
            if (kg==15)
            {
                Assert.True(nonlinear.PeakM > limits.MaxDeflectionM);
                var fine = staged.CorotationalIncrement(linear,24);
                Assert.InRange(Math.Abs(fine.PeakM-nonlinear.PeakM),0,1e-6);
            }
        }
        var directory = Environment.GetEnvironmentVariable("MOTUS_EVIDENCE_DIRECTORY");
        if (!string.IsNullOrEmpty(directory))
        {
            Directory.CreateDirectory(directory);
            File.WriteAllText(Path.Combine(directory, "warren-15kg-over-limit.json"), replay);
            var comparison = new
            {
                point,
                unstagedLinearM = PreparedFrame.NodalPeak(direct.U),
                unstagedNonlinearM = bare.CorotationalIncrement(direct).PeakM,
                stagedLinearM = PreparedFrame.NodalPeak(original.U),
                stagedNonlinearM = staged.CorotationalIncrement(original).PeakM
            };
            File.WriteAllText(Path.Combine(directory, "md-wrench.json"),
                System.Text.Json.JsonSerializer.Serialize(comparison));
        }
    }

    /// <summary>An over-tight sag limit makes the search report the stability check instead of planning anyway.</summary>
    [Fact]
    public void BuildSearch_StabilityCheck_DropsStatesOverTheLimit()
    {
        BambooTrussMotion.UseCell(Cell);
        var r = BambooBuildSearch.Run(Cell, new BambooBuildSearch.Options
        { Stability = new BambooFrameStability.Settings { MaxDeflectionM = 1e-9 }, MaxRejected = 2, MaxConfirmations = 4 }, _out.WriteLine);
        Assert.False(r.Complete);
        Assert.Empty(r.StructuralPeaks);
        Assert.Equal(0, r.Confirmed);
        Assert.Contains(r.Log, l => l.Contains("dropped by the stability check", StringComparison.Ordinal));
    }
}
