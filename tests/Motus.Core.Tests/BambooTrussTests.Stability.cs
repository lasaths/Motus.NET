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
        // The default viewer must match the verified motion on the reference platform (Linux x64);
        // on other platforms libm differences yield a distinct valid live plan (see IsPlanReferencePlatform),
        // which BambooPeakReplay.Read must refuse unless it happens to be byte-identical.
        if (IsPlanReferencePlatform)
            BambooPeakReplay.Read(replay, shipped);
        else if (System.Text.Json.JsonSerializer.Serialize(new { build.Tasks, build.Keys, build.Cycles, build.Built }) ==
                 System.Text.Json.JsonSerializer.Serialize(new { shipped.Tasks, shipped.Keys, shipped.Cycles, shipped.Built }))
            BambooPeakReplay.Read(replay, shipped);
        else
            Assert.Throws<InvalidDataException>(() => BambooPeakReplay.Read(replay, shipped));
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
        var braced = demand with { JointBraceNPerM = 1e6 };
        var supported = BambooBuildSearch.Run(Cell, new BambooBuildSearch.Options { Stability = braced }, _out.WriteLine);
        Assert.True(supported.Complete, string.Join("\n", supported.Log));
        Assert.Equal(build.Built.ToArray(), supported.StructuralPeaks.Select(p => p.Placement).ToArray());
        foreach (var sample in supported.StructuralPeaks)
        {
            Assert.True(double.IsFinite(sample.TranslationM));
            _out.WriteLine($"Braced {sample.Placement} key {sample.KeyIndex} peak {sample.TranslationM*1000:F6} mm");
        }
        var graph = BambooStructureGraph.FromLayout();
        var bracedModel = BambooFrameStability.Model(graph, build.Built.Select(id => graph.EdgeOf(id)).ToArray(), braced);
        var stages = build.Built.Select(id => new AssemblyStage(id, new[] { id })).ToArray();
        var history = StagedFrame.Prepare(bracedModel, stages);
        var final = history.StateAfter(stages.Length-1);
        var props = bracedModel.Supports.Where(s => s.Springs != null).Select(s => s.NodeId).ToHashSet();
        Assert.NotEmpty(props);
        var released = PreparedFrame.ReleaseProps(final, props);
        _out.WriteLine($"Braced {props.Count} joints, final self weight {final.MaxTranslationM*1000:F6} mm, released {released.MaxTranslationM*1000:F6} mm");
        Assert.True(double.IsFinite(released.MaxTranslationM));
        Assert.InRange(released.RelativeResidual,0,1e-6);
        Assert.True(supported.StructuralPeaks.Max(p => p.TranslationM) < result.StructuralPeaks.Max(p => p.TranslationM));
        var replay = BambooPeakReplay.Write(build, result.StructuralPeaks);
        var peaks = BambooPeakReplay.Read(replay, build).Peaks;
        if (IsPlanReferencePlatform)
        {
            var shipped = Assert.IsType<BambooTrussMotion.TrussBuild>(BambooTrussMotion.LoadCachedDefaultPlan());
            BambooPeakReplay.Read(replay, shipped);
        }
        foreach (var peak in peaks)
        {
            Assert.Equal(15.0, peak.RobotMassKg.GetValueOrDefault());
            _out.WriteLine($"15 kg demand {peak.Placement}: {peak.TranslationM * 1000:F5} mm, key {peak.KeyIndex}, clamp {peak.Clamp}, hold {peak.LoadState}");
        }
        var worst = peaks.MaxBy(p => p.TranslationM)!;
        Assert.True(worst.TranslationM > limits.MaxDeflectionM);
        Assert.Equal("MD:PTP via", worst.Label);
        if (IsPlanReferencePlatform) Assert.Equal(85, worst.KeyIndex);
        Assert.Equal(0, worst.LoadState);
        var original = result.StructuralPeaks.Single(p => p.Placement == worst.Placement).Solution!;
        var staged = original.Frame;
        var point = Assert.Single(staged.RecoverPointLoads(original));
        _out.WriteLine($"MD applied wrench {point}");
        var bare = PreparedFrame.Prepare(staged.Model);
        var direct = bare.Solve(new[] { point });
        _out.WriteLine($"MD unstaged nodal {PreparedFrame.NodalPeak(direct.U)*1000:G10} mm, bound {direct.MaxTranslationM*1000:G10} mm");
        // Hold the recovered wrench and installation assumptions fixed across variants.
        foreach (var (label, bending, shear) in new[]
        {
            ("rigid", double.PositiveInfinity, double.PositiveInfinity),
            ("rotation", 10000d, double.PositiveInfinity),
            ("slip", double.PositiveInfinity, 1e6),
            ("combined", 10000d, 1e6)
        })
        {
            var end = new FrameEndConnection(Uy: shear, Uz: shear, Ry: bending, Rz: bending);
            var model = staged.Model with
            {
                Members = staged.Model.Members.Select(m => m with { EndA = end, EndB = end }).ToArray()
            };
            var frame = PreparedFrame.Prepare(model);
            Assert.Equal(FrameStatus.Success, frame.Status);
            var response = frame.Solve(new[] { point });
            var peakM = PreparedFrame.NodalPeak(response.U);
            Assert.True(double.IsFinite(peakM) && peakM > 0);
            if (label == "rigid") Assert.Equal(PreparedFrame.NodalPeak(direct.U), peakM, 8);
            _out.WriteLine($"MD connector {label} nodal {peakM*1000:F6} mm");
        }
        Assert.Equal(staged.SelfWeight!.U, staged.CorotationalIncrement(staged.SelfWeight!).U);
        var key = build.Keys[worst.KeyIndex];
        var previous = build.Keys[worst.KeyIndex-1];
        Assert.Equal("L",key.Base);
        var joints = previous.Q.Select((v,i)=>v+(key.Q[i]-v)*worst.SegmentFraction).ToArray();
        var com = BambooGripKinematics.UniformCom(BambooGripKinematics.Gripper.L,joints);
        var b = key.BaseWorld!;
        double World(int i) => b[i]*com.X+b[i+1]*com.Y+b[i+2]*com.Z+b[i+3];
        var mounted = new PreparedFrame.MountedMass(point.MemberId,point.T,15,
            new(b[3],b[7],b[11]),new(World(0),World(4),World(8)));
        var nominal = staged.MountedState(mounted,new double[original.U.Length]);
        if (IsPlanReferencePlatform)
        {
            Assert.Equal(27.622425,nominal.Moment.X,5);
            Assert.Equal(-5.315699,nominal.Moment.Z,5);
        }
        else
        {
            Assert.InRange(Math.Abs(nominal.Moment.X - 27.622425), 0, 1e-3);
            Assert.InRange(Math.Abs(nominal.Moment.Z - (-5.315699)), 0, 1e-3);
        }
        var gravityResults = new List<object>();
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
            var mass = mounted with { Kg = kg };
            var coupled = staged.MountedGravityIncrement(mass);
            var state = staged.MountedState(mass,coupled.U);
            Assert.InRange(coupled.Residual,0,2e-6);
            Assert.Equal((mass.Centre-mass.Base).Length,(state.Centre-state.Mount).Length,10);
            Assert.Equal(kg*9.81*(state.Centre.Z-state.Point.Z),state.Moment.X,8);
            Assert.Equal(-kg*9.81*(state.Centre.X-state.Point.X),state.Moment.Z,8);
            gravityResults.Add(new { kg, coupled.PeakM, coupled.Residual, coupled.Iterations, state });
            _out.WriteLine($"Gravity {kg} kg peak {coupled.PeakM*1000:F6} mm, Mx {state.Moment.X:F6}, Mz {state.Moment.Z:F6} Nm, residual {coupled.Residual:G5}");
            if (kg==15)
            {
                Assert.True(coupled.PeakM > limits.MaxDeflectionM);
                Assert.True((state.Moment-nominal.Moment).Length > .01);
                Assert.InRange(Math.Abs(staged.MountedGravityIncrement(mass,24).PeakM-coupled.PeakM),0,1e-6);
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
            File.WriteAllText(Path.Combine(directory,"md-mounted-gravity.json"),
                System.Text.Json.JsonSerializer.Serialize(new { worst.KeyIndex, worst.SegmentFraction, nominal, gravityResults }));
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
