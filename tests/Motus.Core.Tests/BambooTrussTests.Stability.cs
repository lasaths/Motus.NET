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

    [Fact]
    public void BuildSearch_WithTampAndStability_RejectsThe15KgUnbracedWarrenMotion()
    {
        BambooTrussMotion.UseCell(Cell);
        var r = BambooBuildSearch.Run(Cell, new BambooBuildSearch.Options
        {
            Tamp = new BambooBuildSearch.TampSettings(),
            Stability = new BambooFrameStability.Settings(),
            MaxRejected = 8,
            MaxConfirmations = 16
        }, _out.WriteLine);
        Assert.False(r.Complete, string.Join("\n", r.Log));
        Assert.Contains(r.Log, l => l.Contains("stability check", StringComparison.Ordinal));
        Assert.DoesNotContain(r.StructuralPeaks, p => p.TranslationM > 0.005);
        _out.WriteLine($"15 kg TAMP+stability: complete={r.Complete}, confirmed={r.Confirmed}, rejected={r.Rejected}, stop={r.StopReason}");
    }

    [Fact]
    public void Probe_Braced15Kg_At1ClampSweepDuringT1T2()
    {
        if (Environment.GetEnvironmentVariable("MOTUS_BAMBOO_PROBE") != "1") return;
        BambooTrussMotion.UseCell(Cell);
        var supports = new[] { "M", "T1", "T2" }.Select(n => new BambooFrameStability.TemporaryJointSupport(n, 1e6)).ToArray();
        var demand = new BambooFrameStability.Settings
        {
            TemporarySupports = supports, MaxDeflectionM = 1.0, MaxStressPa = 1e12, RetainPeakFields = true
        };
        var r = BambooBuildSearch.Run(Cell, new BambooBuildSearch.Options { Stability = demand }, _out.WriteLine);
        Assert.True(r.Complete, string.Join("\n", r.Log));
        var build = Assert.IsType<BambooTrussMotion.TrussBuild>(r.VerifiedBuild);
        var cycle = build.Cycles.Single(c => c.MemberId == "T1T2");
        var graph = BambooStructureGraph.FromLayout();
        var placed = new List<string> { "AT1", "T1M", "AM" };
        var model = BambooFrameStability.Model(graph, placed.Select(graph.EdgeOf).ToArray(), demand);
        var (stages, before, _) = BambooFrameStability.BuildStages(placed, null, demand);
        var frame = StagedFrame.Prepare(model, stages).Stage(before);
        var body = new Motus.Geometry.TreeForwardKinematics(new Motus.Geometry.KinematicTree("body",
            new[] { new Motus.Geometry.KinematicLink("body") }, Array.Empty<Motus.Geometry.KinematicJoint>(), 0, Array.Empty<int>()));
        var payload = demand.MassPerMetre * BambooTrussLayout.LengthOf("T1T2");
        double worst = 0; int worstKey = -1; double worstT = 0; string worstLabel = "";
        for (var i = cycle.FirstKey; i <= cycle.LastKey; i++)
        {
            var key = build.Keys[i];
            var on = key.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true ? key.BaseOn[7..] : key.BaseOn;
            if (on != "AT1" || key.BaseWorld is null) continue;
            var a = frame.EvaluateMember(frame.SelfWeight!, "AT1", 0).ReferenceFrame;
            var b = frame.EvaluateMember(frame.SelfWeight!, "AT1", 1).ReferenceFrame;
            double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
            var t = Math.Clamp(((key.BaseWorld[3] - a[3]) * dx + (key.BaseWorld[7] - a[7]) * dy + (key.BaseWorld[11] - a[11]) * dz)
                / (dx * dx + dy * dy + dz * dz), 0, 1);
            var root = key.Base == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
            var com = Motus.Construction.BambooGripKinematics.UniformCom(root, key.Q);
            var masses = new List<LinkMass> { new("body", demand.RobotMassKg, com.X, com.Y, com.Z) };
            if (key.Hold == 1 && key.PayloadInRight is { } held)
            {
                var jaw = Motus.Construction.BambooGripKinematics.Grippers(root, Motus.Construction.BambooGripKinematics.Identity(), key.Q).R;
                var center = Motus.Construction.BambooGripKinematics.Pos(Motus.Construction.BambooGripKinematics.Mul(jaw, Motus.Geometry.Transforms.FromFrame(held)));
                masses.Add(new LinkMass("body", payload, center.X, center.Y, center.Z));
            }
            var reference = frame.EvaluateMember(frame.SelfWeight!, "AT1", t).ReferenceFrame;
            var mount = new RobotAttachment("AT1", t, Motus.Construction.BambooGripKinematics.Mul(
                Motus.Construction.BambooGripKinematics.Inv(reference), key.BaseWorld));
            var eval = StructureMountedRobot.Evaluate(frame, body, masses, Array.Empty<double>(), mount);
            var stress = eval.Solution!.MaxStressPa;
            if (stress > worst) { worst = stress; worstKey = i; worstT = t; worstLabel = key.Label; }
            _out.WriteLine($"T1T2 k{i} {key.Label} t={t:F3} hold={key.Hold} stress={stress/1e6:F3} MPa u={eval.Solution.MaxTranslationM*1000:F3} mm");
        }
        _out.WriteLine($"governing k{worstKey} {worstLabel} t={worstT:F3} stress={worst/1e6:F3} MPa");
        var afterInstalled = placed.Append("T1T2").ToList();
        var afterModel = BambooFrameStability.Model(graph, afterInstalled.Select(graph.EdgeOf).ToArray(), demand);
        var (afterStages, _, afterIndex) = BambooFrameStability.BuildStages(placed, "T1T2", demand);
        var afterFrame = StagedFrame.Prepare(afterModel, afterStages).Stage(afterIndex);
        double afterWorst = 0; string afterLabel = "";
        for (var i = cycle.FirstKey; i <= cycle.LastKey; i++)
        {
            var key = build.Keys[i];
            var on = key.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true ? key.BaseOn[7..] : key.BaseOn;
            if (on != "AT1" || key.BaseWorld is null || key.Hold != 2) continue;
            var a = afterFrame.EvaluateMember(afterFrame.SelfWeight!, "AT1", 0).ReferenceFrame;
            var b = afterFrame.EvaluateMember(afterFrame.SelfWeight!, "AT1", 1).ReferenceFrame;
            double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
            var t = Math.Clamp(((key.BaseWorld[3] - a[3]) * dx + (key.BaseWorld[7] - a[7]) * dy + (key.BaseWorld[11] - a[11]) * dz)
                / (dx * dx + dy * dy + dz * dz), 0, 1);
            var root = key.Base == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
            var com = Motus.Construction.BambooGripKinematics.UniformCom(root, key.Q);
            var masses = new List<LinkMass> { new("body", demand.RobotMassKg, com.X, com.Y, com.Z) };
            var reference = afterFrame.EvaluateMember(afterFrame.SelfWeight!, "AT1", t).ReferenceFrame;
            var mount = new RobotAttachment("AT1", t, Motus.Construction.BambooGripKinematics.Mul(
                Motus.Construction.BambooGripKinematics.Inv(reference), key.BaseWorld));
            var eval = StructureMountedRobot.Evaluate(afterFrame, body, masses, Array.Empty<double>(), mount);
            _out.WriteLine($"after T1T2 k{i} {key.Label} t={t:F3} stress={eval.Solution!.MaxStressPa/1e6:F3} MPa");
            if (eval.Solution.MaxStressPa > afterWorst) { afterWorst = eval.Solution.MaxStressPa; afterLabel = key.Label; }
        }
        _out.WriteLine($"after-release governing {afterLabel} stress={afterWorst/1e6:F3} MPa");
        foreach (var t in new[] { 0.50, 0.65, 0.75, 0.85 })
        {
            var key = build.Keys[worstKey];
            var root = key.Base == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
            var com = Motus.Construction.BambooGripKinematics.UniformCom(root, key.Q);
            var masses = new List<LinkMass> { new("body", demand.RobotMassKg, com.X, com.Y, com.Z) };
            var reference = afterFrame.EvaluateMember(afterFrame.SelfWeight!, "AT1", t).ReferenceFrame;
            var mount = new RobotAttachment("AT1", t, Motus.Construction.BambooGripKinematics.Mul(
                Motus.Construction.BambooGripKinematics.Inv(reference), key.BaseWorld!));
            var eval = StructureMountedRobot.Evaluate(afterFrame, body, masses, Array.Empty<double>(), mount);
            _out.WriteLine($"after-release sweep t={t:F2} stress={eval.Solution!.MaxStressPa/1e6:F3} MPa");
        }
        var gkey = build.Keys[worstKey];
        var groot = gkey.Base == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
        var gcom = Motus.Construction.BambooGripKinematics.UniformCom(groot, gkey.Q);
        var gmasses = new List<LinkMass> { new("body", demand.RobotMassKg, gcom.X, gcom.Y, gcom.Z) };
        if (gkey.Hold == 1 && gkey.PayloadInRight is { } gheld)
        {
            var jaw = Motus.Construction.BambooGripKinematics.Grippers(groot, Motus.Construction.BambooGripKinematics.Identity(), gkey.Q).R;
            var center = Motus.Construction.BambooGripKinematics.Pos(Motus.Construction.BambooGripKinematics.Mul(jaw, Motus.Geometry.Transforms.FromFrame(gheld)));
            gmasses.Add(new LinkMass("body", payload, center.X, center.Y, center.Z));
        }
        foreach (var t in new[] { 0.05, 0.15, 0.25, 0.35, 0.50, 0.65, 0.75, 0.85, 0.95 })
        {
            var reference = frame.EvaluateMember(frame.SelfWeight!, "AT1", t).ReferenceFrame;
            var pose = gkey.BaseWorld!;
            var mount = new RobotAttachment("AT1", t, Motus.Construction.BambooGripKinematics.Mul(
                Motus.Construction.BambooGripKinematics.Inv(reference), pose));
            var eval = StructureMountedRobot.Evaluate(frame, body, gmasses, Array.Empty<double>(), mount);
            _out.WriteLine($"sweep t={t:F2} stress={eval.Solution!.MaxStressPa/1e6:F3} MPa member={eval.Solution.MaxStressMember} u={eval.Solution.MaxTranslationM*1000:F3} mm");
        }
        Assert.True(worst > 0);
    }

    [Fact]
    public void Probe_T1MCompactPickAndLand()
    {
        if (Environment.GetEnvironmentVariable("MOTUS_BAMBOO_PROBE") != "1") return;
        BambooTrussMotion.UseCell(Cell);
        var p = new BambooTrussPlanner(Cell);
        Assert.True(p.Start(), p.Error);
        var runner = new BambooMoveRunner(p);
        foreach (var task in BambooTaskModel.ToCore(BambooTrussMotion.ShippedTasks()))
        {
            if (CoreTasks.ObjectOf(task) == "T1T2") break;
            Assert.True(runner.Run(task).Ok, p.Error);
        }
        var prefix = p.SaveDeep();
        var graph = BambooStructureGraph.FromLayout();
        var placed = new List<string> { "AT1", "T1M", "AM" };
        var limits = new BambooFrameStability.Settings
        {
            TemporarySupports = new[] { "M", "T1", "T2" }.Select(n => new BambooFrameStability.TemporaryJointSupport(n, 1e6)).ToArray()
        };
        var model = BambooFrameStability.Model(graph, placed.Select(graph.EdgeOf).ToArray(), limits);
        var (stages, before, _) = BambooFrameStability.BuildStages(placed, null, limits);
        var frame = StagedFrame.Prepare(model, stages).Stage(Math.Max(0, before));
        var body = new Motus.Geometry.TreeForwardKinematics(new Motus.Geometry.KinematicTree("body",
            new[] { new Motus.Geometry.KinematicLink("body") }, Array.Empty<Motus.Geometry.KinematicJoint>(), 0, Array.Empty<int>()));
        var mdLand = BambooTrussMotion.LandStep(p, "MD", null);
        Assert.True(mdLand.Ok, mdLand.Note);
        Assert.Equal("placed-T1M", p.ClampOn);
        var on = "T1M";
        var a = frame.EvaluateMember(frame.SelfWeight!, on, 0).ReferenceFrame;
        var b = frame.EvaluateMember(frame.SelfWeight!, on, 1).ReferenceFrame;
        double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
        var t = Math.Clamp(((p.ClampWorld[3] - a[3]) * dx + (p.ClampWorld[7] - a[7]) * dy + (p.ClampWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
        var root = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
        var reference = frame.EvaluateMember(frame.SelfWeight!, on, t).ReferenceFrame;
        var mount = new RobotAttachment(on, t, Motus.Construction.BambooGripKinematics.Mul(
            Motus.Construction.BambooGripKinematics.Inv(reference), p.ClampWorld));
        double Stress(double[] q, BambooTrussLayout.MemberDef? held)
        {
            var com = Motus.Construction.BambooGripKinematics.UniformCom(root, q);
            var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z) };
            if (held is not null)
            {
                var jaw = Motus.Construction.BambooGripKinematics.Free(root, p.ClampWorld, q);
                masses.Add(new("body", limits.MassPerMetre * held.Length, jaw[3], jaw[7], jaw[11]));
            }
            return StructureMountedRobot.Evaluate(frame, body, masses, Array.Empty<double>(), mount).Solution!.MaxStressPa / 1e6;
        }
        var q0 = p.JointsNow.ToArray();
        _out.WriteLine($"T1M land end empty={Stress(q0, null):F3} MPa q={string.Join(",", q0.Select(x => x.ToString("F1")))} clamp={p.ClampOn} t={t:F3}");
        var parks = new[]
        {
            new double[] { 0, -30, 60, -30, 0 }, new double[] { 0, 30, -60, 30, 0 }, new double[] { 0, 0, 0, 0, 0 },
            new double[] { 90, -30, 60, -30, 0 }, new double[] { -90, -30, 60, -30, 0 }, new double[] { 0, -60, 120, -60, 0 }
        };
        foreach (var park in parks)
        {
            var clear = p.ContactsNow(park, p.GRNow, p.GLNow, 0, p.LOn, p.ROn).Count == 0;
            _out.WriteLine($"named park q={string.Join(",", park.Select(x => x.ToString("F0")))} clear={clear} empty={Stress(park, null):F3} MPa");
        }
        var compactQ = q0.ToArray(); var compactS = Stress(q0, null); var compactTried = 0; var compactUnder = 0;
        foreach (var step in new[] { 2.0, 4.0, 8.0, 12.0, 16.0, 24.0, 32.0 })
        for (var j = 0; j < q0.Length; j++)
        foreach (var sign in new[] { -1.0, 1.0 })
        {
            var q = q0.ToArray(); q[j] += sign * step;
            if (!Motus.Construction.BambooGripKinematics.WithinLimits(q)) continue;
            compactTried++;
            var sMPa = Stress(q, null);
            if (sMPa < compactS && p.ContactsNow(q, p.GRNow, p.GLNow, 0, p.LOn, p.ROn).Count == 0) { compactS = sMPa; compactQ = q; }
            if (sMPa <= 50) compactUnder++;
        }
        for (var pass = 0; pass < 8; pass++)
        {
            var improved = false;
            for (var j = 0; j < compactQ.Length; j++)
            foreach (var step in new[] { 1.0, 2.0, 4.0, 8.0 })
            foreach (var sign in new[] { -1.0, 1.0 })
            {
                var q = compactQ.ToArray(); q[j] += sign * step;
                if (!Motus.Construction.BambooGripKinematics.WithinLimits(q)) continue;
                compactTried++;
                var sMPa = Stress(q, null);
                if (sMPa + 1e-6 < compactS && p.ContactsNow(q, p.GRNow, p.GLNow, 0, p.LOn, p.ROn).Count == 0)
                { compactS = sMPa; compactQ = q; improved = true; }
                if (sMPa <= 50) compactUnder++;
            }
            if (!improved) break;
        }
        _out.WriteLine($"compact from land: best={compactS:F3} under50={compactUnder} tried={compactTried} q={string.Join(",", compactQ.Select(x => x.ToString("F1")))}");
        var md = BambooTrussLayout.Def("MD")!;
        var t1 = BambooTrussLayout.Def("T1T2")!;
        void SweepFrom(string tag, double[] seed)
        {
            foreach (var (id, member) in new[] { ("MD", md), ("T1T2", t1) })
            {
                var nStock = 0; var nStockUnder = 0; var bestStock = double.PositiveInfinity;
                var nPlace = 0; var nPlaceUnder = 0; var bestPlace = double.PositiveInfinity;
                foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(member.Length))
                {
                    foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(root, p.ClampWorld,
                        Motus.Construction.BambooGripKinematics.OnStrut(member.Store, o, "s"), new[] { seed }, 16))
                    {
                        nStock++;
                        var sMPa = Stress(q, member);
                        if (sMPa < bestStock) bestStock = sMPa;
                        if (sMPa <= 50) nStockUnder++;
                    }
                    var target = new Motus.Construction.BambooGripKinematics.GripTarget(
                        member.Place.X + o * member.Place.Axis.X, member.Place.Y + o * member.Place.Axis.Y, member.Place.Z + o * member.Place.Axis.Z,
                        member.Place.Axis.X, member.Place.Axis.Y, member.Place.Axis.Z, "p");
                    foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(root, p.ClampWorld, target, new[] { seed }, 16))
                    {
                        nPlace++;
                        var sMPa = Stress(q, member);
                        if (sMPa < bestPlace) bestPlace = sMPa;
                        if (sMPa <= 50) nPlaceUnder++;
                    }
                }
                _out.WriteLine($"{id} from {tag}: stockSol={nStock} stockUnder50={nStockUnder} stockBest={(double.IsFinite(bestStock) ? bestStock.ToString("F3") : "n/a")} placeSol={nPlace} placeUnder50={nPlaceUnder} placeBest={(double.IsFinite(bestPlace) ? bestPlace.ToString("F3") : "n/a")}");
            }
        }
        SweepFrom("land", q0);
        SweepFrom("compact", compactQ);
        var compactFree = Motus.Construction.BambooGripKinematics.Free(root, p.ClampWorld, compactQ);
        var moved = p.ProbeMove(compactQ, p.GRNow, p.GLNow);
        _out.WriteLine($"probe move to compact: {moved} {p.Error} empty={Stress(p.JointsNow, null):F3}");
        if (moved)
        {
            var beforeBuild = p.Keys.Count;
            var built = p.BuildMember(md);
            _out.WriteLine($"MD build from compact: {built} {p.Error} clamp={p.ClampOn}");
            if (built)
            {
                var keys = p.Keys.ToList();
                double peakS = 0; string peakNote = ""; var over = 0;
                for (var i = Math.Max(1, beforeBuild); i < keys.Count; i++)
                {
                    var key = keys[i];
                    var onK = key.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true ? key.BaseOn[7..] : key.BaseOn;
                    if (onK is null || key.BaseWorld is null || !frame.Model.Members.Any(m => m.Id == onK)) continue;
                    var aa = frame.EvaluateMember(frame.SelfWeight!, onK, 0).ReferenceFrame;
                    var bb = frame.EvaluateMember(frame.SelfWeight!, onK, 1).ReferenceFrame;
                    double ddx = bb[3] - aa[3], ddy = bb[7] - aa[7], ddz = bb[11] - aa[11];
                    var tk = Math.Clamp(((key.BaseWorld[3] - aa[3]) * ddx + (key.BaseWorld[7] - aa[7]) * ddy + (key.BaseWorld[11] - aa[11]) * ddz) / (ddx * ddx + ddy * ddy + ddz * ddz), 0, 1);
                    var rk = key.Base == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                    var com = Motus.Construction.BambooGripKinematics.UniformCom(rk, key.Q);
                    var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z) };
                    if (key.Hold == 1 && key.PayloadInRight is { } held)
                    {
                        var jaw = Motus.Construction.BambooGripKinematics.Grippers(rk, Motus.Construction.BambooGripKinematics.Identity(), key.Q).R;
                        var center = Motus.Construction.BambooGripKinematics.Pos(Motus.Construction.BambooGripKinematics.Mul(jaw, Motus.Geometry.Transforms.FromFrame(held)));
                        masses.Add(new("body", limits.MassPerMetre * md.Length, center.X, center.Y, center.Z));
                    }
                    var referenceK = frame.EvaluateMember(frame.SelfWeight!, onK, tk).ReferenceFrame;
                    var mountK = new RobotAttachment(onK, tk, Motus.Construction.BambooGripKinematics.Mul(
                        Motus.Construction.BambooGripKinematics.Inv(referenceK), key.BaseWorld));
                    var eval = StructureMountedRobot.Evaluate(frame, body, masses, Array.Empty<double>(), mountK);
                    var sMPa = eval.Solution!.MaxStressPa / 1e6;
                    if (sMPa > 50) over++;
                    if (sMPa > peakS) { peakS = sMPa; peakNote = $"k{i} {key.Label} on {onK} t={tk:F3} hold={key.Hold} member={eval.Solution.MaxStressMember}"; }
                    if (sMPa > 50) _out.WriteLine($"  compact-MD k{i} {key.Label} on {onK} hold={key.Hold} stress={sMPa:F3} MPa u={eval.Solution.MaxTranslationM * 1000:F3} mm");
                }
                _out.WriteLine($"compact-MD peak {peakNote} stress={peakS:F3} MPa over50={over}");
            }
        }
        p.RollbackDeep(prefix);
        void SweepStand(string tag)
        {
            var onS = p.ClampOn.StartsWith("placed-", StringComparison.Ordinal) ? p.ClampOn[7..] : p.ClampOn;
            if (!frame.Model.Members.Any(m => m.Id == onS) && onS != "anchor-A")
            { _out.WriteLine($"{tag}: skip clamp={p.ClampOn}"); return; }
            var rootS = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
            double StressS(double[] q, BambooTrussLayout.MemberDef? held)
            {
                if (onS == "anchor-A") return 0;
                var aS = frame.EvaluateMember(frame.SelfWeight!, onS, 0).ReferenceFrame;
                var bS = frame.EvaluateMember(frame.SelfWeight!, onS, 1).ReferenceFrame;
                double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                var comS = Motus.Construction.BambooGripKinematics.UniformCom(rootS, q);
                var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z) };
                if (held is not null)
                {
                    var jawS = Motus.Construction.BambooGripKinematics.Free(rootS, p.ClampWorld, q);
                    massesS.Add(new("body", limits.MassPerMetre * held.Length, jawS[3], jawS[7], jawS[11]));
                }
                var referenceS = frame.EvaluateMember(frame.SelfWeight!, onS, tS).ReferenceFrame;
                var mountS = new RobotAttachment(onS, tS, Motus.Construction.BambooGripKinematics.Mul(
                    Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                return StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
            }
            var nStock = 0; var nStockUnder = 0; var bestStock = double.PositiveInfinity;
            var nPlace = 0; var nPlaceUnder = 0; var bestPlace = double.PositiveInfinity;
            foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(md.Length))
            {
                foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(rootS, p.ClampWorld,
                    Motus.Construction.BambooGripKinematics.OnStrut(md.Store, o, "s"), new[] { p.JointsNow }, 16))
                {
                    nStock++;
                    var sMPa = StressS(q, md);
                    if (sMPa < bestStock) bestStock = sMPa;
                    if (sMPa <= 50) nStockUnder++;
                }
                var target = new Motus.Construction.BambooGripKinematics.GripTarget(
                    md.Place.X + o * md.Place.Axis.X, md.Place.Y + o * md.Place.Axis.Y, md.Place.Z + o * md.Place.Axis.Z,
                    md.Place.Axis.X, md.Place.Axis.Y, md.Place.Axis.Z, "p");
                foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(rootS, p.ClampWorld, target, new[] { p.JointsNow }, 16))
                {
                    nPlace++;
                    var sMPa = StressS(q, md);
                    if (sMPa < bestPlace) bestPlace = sMPa;
                    if (sMPa <= 50) nPlaceUnder++;
                }
            }
            if (onS == "anchor-A")
                _out.WriteLine($"MD from {tag} clamp={p.ClampOn}: stockSol={nStock} placeSol={nPlace} (anchor stress not scored here)");
            else
                _out.WriteLine($"MD from {tag} clamp={p.ClampOn}: stockSol={nStock} stockUnder50={nStockUnder} stockBest={(double.IsFinite(bestStock) ? bestStock.ToString("F3") : "n/a")} placeSol={nPlace} placeUnder50={nPlaceUnder} placeBest={(double.IsFinite(bestPlace) ? bestPlace.ToString("F3") : "n/a")}");
        }
        SweepStand("prefix");
        if (p.WalkStep("AT1", -0.06, null, "AM", -0.059, null, "probe-am-pick"))
        {
            SweepStand("AM");
            var amBuild = p.BuildMember(md);
            _out.WriteLine($"MD build from AM: {amBuild} {p.Error} clamp={p.ClampOn}");
        }
        else _out.WriteLine($"AM walk fail {p.Error}");
        p.RollbackDeep(prefix);
        if (p.WalkStep("AT1", -0.08, null, "AT1", 0.0, null, "probe-at1-pick"))
        {
            SweepStand("AT1");
            var at1Root = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
            double[]? bestGrasp = null; var bestGraspS = double.PositiveInfinity;
            foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(md.Length))
            foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(at1Root, p.ClampWorld,
                Motus.Construction.BambooGripKinematics.OnStrut(md.Store, o, "s"), new[] { p.JointsNow }, 16))
            {
                var onS = "AT1";
                var aS = frame.EvaluateMember(frame.SelfWeight!, onS, 0).ReferenceFrame;
                var bS = frame.EvaluateMember(frame.SelfWeight!, onS, 1).ReferenceFrame;
                double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                var comS = Motus.Construction.BambooGripKinematics.UniformCom(at1Root, q);
                var jawS = Motus.Construction.BambooGripKinematics.Free(at1Root, p.ClampWorld, q);
                var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z), new("body", limits.MassPerMetre * md.Length, jawS[3], jawS[7], jawS[11]) };
                var referenceS = frame.EvaluateMember(frame.SelfWeight!, onS, tS).ReferenceFrame;
                var mountS = new RobotAttachment(onS, tS, Motus.Construction.BambooGripKinematics.Mul(
                    Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                var sMPa = StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                if (sMPa < bestGraspS) { bestGraspS = sMPa; bestGrasp = q; }
            }
            _out.WriteLine($"AT1 best MD stock grasp: {(bestGrasp is null ? "none" : bestGraspS.ToString("F3"))} MPa");
            _out.WriteLine($"AT1 state after walk: base={p.BaseGripper} LOn={p.LOn} ROn={p.ROn} LStake={p.LStake} GR={p.GRNow:F1} GL={p.GLNow:F1}");
            var nIk = 0; var nClear = 0; var nReach = 0;
            foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(md.Length))
            foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(at1Root, p.ClampWorld,
                Motus.Construction.BambooGripKinematics.OnStrut(md.Store, o, Motus.Construction.BambooIcdCell.Strut), new[] { p.JointsNow }, 32))
            {
                nIk++;
                var clear = p.ContactsNow(q, BambooTrussLayout.JawOpenMm, p.GLNow, 0, p.LOn, p.ROn).Count == 0;
                if (clear) nClear++;
                var snapReach = p.SaveDeep();
                if (p.ProbeMove(q, BambooTrussLayout.JawOpenMm, p.GLNow)) nReach++;
                p.RollbackDeep(snapReach);
            }
            _out.WriteLine($"AT1 MD stock RGrasp-like: ik={nIk} clear={nClear} probeReach={nReach} offsets={string.Join(",", BambooTrussLayout.StockGraspOffsetsFor(md.Length))}");
            if (bestGrasp is not null)
            {
                var reached = p.ProbeMove(bestGrasp, BambooTrussLayout.JawOpenMm, p.GLNow);
                _out.WriteLine($"AT1 probe to MD stock: {reached} {p.Error}");
            }
            p.RollbackDeep(prefix);
            Assert.True(p.WalkStep("AT1", -0.08, null, "AT1", 0.0, null, "probe-at1-park"));
            _out.WriteLine($"AT1 rest: base={p.BaseGripper} LOn={p.LOn} ROn={p.ROn} GR={p.GRNow:F1} q={string.Join(",", p.JointsNow.Select(x => x.ToString("F1")))}");
            void ScanKeys(string tag, int from, BambooTrussLayout.MemberDef heldDef, PreparedFrame scanFrame)
            {
                var keys = p.Keys.ToList();
                double peakS = 0, peakU = 0; string peakNote = ""; var over = 0; var scored = 0;
                for (var i = Math.Max(1, from); i < keys.Count; i++)
                {
                    var key = keys[i];
                    var onK = key.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true ? key.BaseOn[7..] : key.BaseOn;
                    if (onK is null || key.BaseWorld is null || !scanFrame.Model.Members.Any(m => m.Id == onK)) continue;
                    var aa = scanFrame.EvaluateMember(scanFrame.SelfWeight!, onK, 0).ReferenceFrame;
                    var bb = scanFrame.EvaluateMember(scanFrame.SelfWeight!, onK, 1).ReferenceFrame;
                    double ddx = bb[3] - aa[3], ddy = bb[7] - aa[7], ddz = bb[11] - aa[11];
                    var tk = Math.Clamp(((key.BaseWorld[3] - aa[3]) * ddx + (key.BaseWorld[7] - aa[7]) * ddy + (key.BaseWorld[11] - aa[11]) * ddz) / (ddx * ddx + ddy * ddy + ddz * ddz), 0, 1);
                    var rk = key.Base == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                    var com = Motus.Construction.BambooGripKinematics.UniformCom(rk, key.Q);
                    var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z) };
                    if (key.Hold == 1 && key.PayloadInRight is { } held)
                    {
                        var jaw = Motus.Construction.BambooGripKinematics.Grippers(rk, Motus.Construction.BambooGripKinematics.Identity(), key.Q).R;
                        var center = Motus.Construction.BambooGripKinematics.Pos(Motus.Construction.BambooGripKinematics.Mul(jaw, Motus.Geometry.Transforms.FromFrame(held)));
                        masses.Add(new("body", limits.MassPerMetre * heldDef.Length, center.X, center.Y, center.Z));
                    }
                    var referenceK = scanFrame.EvaluateMember(scanFrame.SelfWeight!, onK, tk).ReferenceFrame;
                    var mountK = new RobotAttachment(onK, tk, Motus.Construction.BambooGripKinematics.Mul(
                        Motus.Construction.BambooGripKinematics.Inv(referenceK), key.BaseWorld));
                    var eval = StructureMountedRobot.Evaluate(scanFrame, body, masses, Array.Empty<double>(), mountK);
                    var sMPa = eval.Solution!.MaxStressPa / 1e6;
                    var uMm = eval.Solution.MaxTranslationM * 1000;
                    scored++;
                    if (sMPa > 50 || uMm > 5) over++;
                    if (sMPa > peakS) { peakS = sMPa; peakU = uMm; peakNote = $"k{i} {key.Label} on {onK} t={tk:F3} hold={key.Hold} member={eval.Solution.MaxStressMember}"; }
                    _out.WriteLine($"  {tag} k{i} {key.Label} on {onK} hold={key.Hold} stress={sMPa:F3} MPa u={uMm:F3} mm");
                }
                _out.WriteLine($"{tag} peak {peakNote} stress={peakS:F3} MPa u={peakU:F3} mm over={over} scored={scored}");
            }
            foreach (var id in new[] { "MD", "T1T2" })
            {
                var snapBuild = p.SaveDeep();
                var def = BambooTrussLayout.Def(id)!;
                var beforeBuild = p.Keys.Count;
                var built = p.BuildMember(def);
                _out.WriteLine($"AT1 build {id}: {built} {p.Error} stand={p.LStake}");
                foreach (var line in p.Diag.TakeLast(12)) _out.WriteLine($"  diag {line}");
                if (built) ScanKeys($"AT1-{id}", beforeBuild, def, frame);
                p.RollbackDeep(snapBuild);
            }
            void SweepMember(string tag, BambooTrussLayout.MemberDef member)
            {
                var onS = p.ClampOn.StartsWith("placed-", StringComparison.Ordinal) ? p.ClampOn[7..] : p.ClampOn;
                if (!frame.Model.Members.Any(m => m.Id == onS)) { _out.WriteLine($"{tag}: skip clamp={p.ClampOn}"); return; }
                var rootS = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                double StressS(double[] q, bool held)
                {
                    var aS = frame.EvaluateMember(frame.SelfWeight!, onS, 0).ReferenceFrame;
                    var bS = frame.EvaluateMember(frame.SelfWeight!, onS, 1).ReferenceFrame;
                    double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                    var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                    var comS = Motus.Construction.BambooGripKinematics.UniformCom(rootS, q);
                    var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z) };
                    if (held)
                    {
                        var jawS = Motus.Construction.BambooGripKinematics.Free(rootS, p.ClampWorld, q);
                        massesS.Add(new("body", limits.MassPerMetre * member.Length, jawS[3], jawS[7], jawS[11]));
                    }
                    var referenceS = frame.EvaluateMember(frame.SelfWeight!, onS, tS).ReferenceFrame;
                    var mountS = new RobotAttachment(onS, tS, Motus.Construction.BambooGripKinematics.Mul(
                        Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                    return StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                }
                var nStock = 0; var nStockUnder = 0; var bestStock = double.PositiveInfinity;
                var nPlace = 0; var nPlaceUnder = 0; var bestPlace = double.PositiveInfinity;
                foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(member.Length))
                {
                    foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(rootS, p.ClampWorld,
                        Motus.Construction.BambooGripKinematics.OnStrut(member.Store, o, "s"), new[] { p.JointsNow }, 16))
                    {
                        nStock++;
                        var sMPa = StressS(q, true);
                        if (sMPa < bestStock) bestStock = sMPa;
                        if (sMPa <= 50) nStockUnder++;
                    }
                    var target = new Motus.Construction.BambooGripKinematics.GripTarget(
                        member.Place.X + o * member.Place.Axis.X, member.Place.Y + o * member.Place.Axis.Y, member.Place.Z + o * member.Place.Axis.Z,
                        member.Place.Axis.X, member.Place.Axis.Y, member.Place.Axis.Z, "p");
                    foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(rootS, p.ClampWorld, target, new[] { p.JointsNow }, 16))
                    {
                        nPlace++;
                        var sMPa = StressS(q, true);
                        if (sMPa < bestPlace) bestPlace = sMPa;
                        if (sMPa <= 50) nPlaceUnder++;
                    }
                }
                _out.WriteLine($"{member.Id} from {tag} clamp={p.ClampOn} empty={StressS(p.JointsNow, false):F3}: stockSol={nStock} stockUnder50={nStockUnder} stockBest={(double.IsFinite(bestStock) ? bestStock.ToString("F3") : "n/a")} placeSol={nPlace} placeUnder50={nPlaceUnder} placeBest={(double.IsFinite(bestPlace) ? bestPlace.ToString("F3") : "n/a")}");
            }
            var t1Relay = BambooTrussLayout.Def("T1T2>A/z+");
            _out.WriteLine($"stores T1T2=({t1.Store.X:F3},{t1.Store.Y:F3},{t1.Store.Z:F3}) feed={t1.FeedIndex} relay=({t1Relay?.Store.X:F3},{t1Relay?.Store.Y:F3},{t1Relay?.Store.Z:F3}) feed={t1Relay?.FeedIndex} MD=({md.Store.X:F3},{md.Store.Y:F3},{md.Store.Z:F3}) feed={md.FeedIndex}");
            SweepMember("AT1", t1);
            SweepMember("AT1", md);
            void SweepOtherBase(string stand, BambooTrussLayout.MemberDef member)
            {
                var place = BambooTrussLayout.Def(stand)!.Place;
                var nStock = 0; var nStockUnder = 0; var bestStock = double.PositiveInfinity;
                var nPlace = 0; var nPlaceUnder = 0; var bestPlace = double.PositiveInfinity;
                foreach (var rOff in new[] { -0.08, -0.04, 0.0, 0.04, 0.08 })
                {
                    var rTarget = Motus.Construction.BambooGripKinematics.OnStrut(place, rOff, "placed-" + stand);
                    foreach (var qR in Motus.Construction.BambooGripKinematics.SolveGrip(
                        Motus.Construction.BambooGripKinematics.Gripper.L, p.ClampWorld, rTarget, new[] { p.JointsNow }, 8))
                    {
                        var rWorld = Motus.Construction.BambooGripKinematics.Free(
                            Motus.Construction.BambooGripKinematics.Gripper.L, p.ClampWorld, qR);
                        var tS = Math.Clamp(0.5 + rOff / BambooTrussLayout.Def(stand)!.Length, 0, 1);
                        double StressR(double[] q, bool held)
                        {
                            var comS = Motus.Construction.BambooGripKinematics.UniformCom(
                                Motus.Construction.BambooGripKinematics.Gripper.R, q);
                            var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z) };
                            if (held)
                            {
                                var jawS = Motus.Construction.BambooGripKinematics.Free(
                                    Motus.Construction.BambooGripKinematics.Gripper.R, rWorld, q);
                                massesS.Add(new("body", limits.MassPerMetre * member.Length, jawS[3], jawS[7], jawS[11]));
                            }
                            var referenceS = frame.EvaluateMember(frame.SelfWeight!, stand, tS).ReferenceFrame;
                            var mountS = new RobotAttachment(stand, tS, Motus.Construction.BambooGripKinematics.Mul(
                                Motus.Construction.BambooGripKinematics.Inv(referenceS), rWorld));
                            return StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                        }
                        foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(member.Length))
                        {
                            foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(
                                Motus.Construction.BambooGripKinematics.Gripper.R, rWorld,
                                Motus.Construction.BambooGripKinematics.OnStrut(member.Store, o, "s"), new[] { qR }, 8))
                            {
                                nStock++;
                                var sMPa = StressR(q, true);
                                if (sMPa < bestStock) bestStock = sMPa;
                                if (sMPa <= 50) nStockUnder++;
                            }
                            var target = new Motus.Construction.BambooGripKinematics.GripTarget(
                                member.Place.X + o * member.Place.Axis.X, member.Place.Y + o * member.Place.Axis.Y, member.Place.Z + o * member.Place.Axis.Z,
                                member.Place.Axis.X, member.Place.Axis.Y, member.Place.Axis.Z, "p");
                            foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(
                                Motus.Construction.BambooGripKinematics.Gripper.R, rWorld, target, new[] { qR }, 8))
                            {
                                nPlace++;
                                var sMPa = StressR(q, true);
                                if (sMPa < bestPlace) bestPlace = sMPa;
                                if (sMPa <= 50) nPlaceUnder++;
                            }
                        }
                    }
                }
                _out.WriteLine($"{member.Id} R-base on {stand}: stockSol={nStock} stockUnder50={nStockUnder} stockBest={(double.IsFinite(bestStock) ? bestStock.ToString("F3") : "n/a")} placeSol={nPlace} placeUnder50={nPlaceUnder} placeBest={(double.IsFinite(bestPlace) ? bestPlace.ToString("F3") : "n/a")}");
            }
            SweepOtherBase("AT1", t1);
            SweepOtherBase("AT1", md);
            {
                var at1RootP = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                double[]? bestPlaceQ = null; var bestPlaceS = double.PositiveInfinity;
                foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(t1.Length))
                {
                    var target = new Motus.Construction.BambooGripKinematics.GripTarget(
                        t1.Place.X + o * t1.Place.Axis.X, t1.Place.Y + o * t1.Place.Axis.Y, t1.Place.Z + o * t1.Place.Axis.Z,
                        t1.Place.Axis.X, t1.Place.Axis.Y, t1.Place.Axis.Z, "p");
                    foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(at1RootP, p.ClampWorld, target, new[] { p.JointsNow }, 16))
                    {
                        var jaw = Motus.Construction.BambooGripKinematics.Free(at1RootP, p.ClampWorld, q);
                        var aS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 0).ReferenceFrame;
                        var bS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 1).ReferenceFrame;
                        double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                        var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                        var comS = Motus.Construction.BambooGripKinematics.UniformCom(at1RootP, q);
                        var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z), new("body", limits.MassPerMetre * t1.Length, jaw[3], jaw[7], jaw[11]) };
                        var referenceS = frame.EvaluateMember(frame.SelfWeight!, "AT1", tS).ReferenceFrame;
                        var mountS = new RobotAttachment("AT1", tS, Motus.Construction.BambooGripKinematics.Mul(
                            Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                        var sMPa = StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                        if (sMPa < bestPlaceS) { bestPlaceS = sMPa; bestPlaceQ = q; }
                    }
                }
                var repaired = bestPlaceQ?.ToArray(); var repairedS = bestPlaceS; var under = 0; var tried = 0;
                if (repaired is not null)
                {
                    for (var pass = 0; pass < 10; pass++)
                    {
                        var improved = false;
                        for (var j = 0; j < repaired.Length; j++)
                        foreach (var step in new[] { 1.0, 2.0, 4.0, 8.0 })
                        foreach (var sign in new[] { -1.0, 1.0 })
                        {
                            var q = repaired.ToArray(); q[j] += sign * step;
                            if (!Motus.Construction.BambooGripKinematics.WithinLimits(q)) continue;
                            tried++;
                            if (p.ContactsNow(q, BambooTrussLayout.JawClosedMm, p.GLNow, 1, p.LOn, p.ROn).Count != 0) continue;
                            var jaw = Motus.Construction.BambooGripKinematics.Free(at1RootP, p.ClampWorld, q);
                            var aS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 0).ReferenceFrame;
                            var bS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 1).ReferenceFrame;
                            double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                            var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                            var comS = Motus.Construction.BambooGripKinematics.UniformCom(at1RootP, q);
                            var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z), new("body", limits.MassPerMetre * t1.Length, jaw[3], jaw[7], jaw[11]) };
                            var referenceS = frame.EvaluateMember(frame.SelfWeight!, "AT1", tS).ReferenceFrame;
                            var mountS = new RobotAttachment("AT1", tS, Motus.Construction.BambooGripKinematics.Mul(
                                Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                            var sMPa = StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                            if (sMPa <= 50) under++;
                            if (sMPa + 1e-6 < repairedS && Motus.Construction.BambooGripKinematics.JointDist(q, bestPlaceQ!) < 25)
                            { repairedS = sMPa; repaired = q; improved = true; }
                        }
                        if (!improved) break;
                    }
                }
                _out.WriteLine($"AT1 T1T2 place repair: start={bestPlaceS:F3} best={repairedS:F3} under50={under} tried={tried} q={(repaired is null ? "none" : string.Join(",", repaired.Select(x => x.ToString("F1"))))}");
            if (bestPlaceQ is not null)
            {
                foreach (var mass in new[] { 8.0, 10.0, 12.0, 13.0, 14.0, 15.0 })
                {
                    var jaw = Motus.Construction.BambooGripKinematics.Free(at1RootP, p.ClampWorld, bestPlaceQ);
                    var aS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 0).ReferenceFrame;
                    var bS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 1).ReferenceFrame;
                    double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                    var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                    var comS = Motus.Construction.BambooGripKinematics.UniformCom(at1RootP, bestPlaceQ);
                    var referenceS = frame.EvaluateMember(frame.SelfWeight!, "AT1", tS).ReferenceFrame;
                    var mountS = new RobotAttachment("AT1", tS, Motus.Construction.BambooGripKinematics.Mul(
                        Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                    var held = StructureMountedRobot.Evaluate(frame, body, new List<LinkMass> { new("body", mass, comS.X, comS.Y, comS.Z), new("body", limits.MassPerMetre * t1.Length, jaw[3], jaw[7], jaw[11]) }, Array.Empty<double>(), mountS).Solution!;
                    var empty = StructureMountedRobot.Evaluate(frame, body, new List<LinkMass> { new("body", mass, comS.X, comS.Y, comS.Z) }, Array.Empty<double>(), mountS).Solution!;
                    _out.WriteLine($"AT1 T1T2 place mass {mass:F0} kg: held={held.MaxStressPa / 1e6:F3} MPa empty={empty.MaxStressPa / 1e6:F3} MPa u={held.MaxTranslationM * 1000:F3} mm");
                }
                foreach (var stiff in new[] { 1e5, 1e6, 1e7, 1e8 })
                {
                    var stiffLimits = new BambooFrameStability.Settings
                    {
                        TemporarySupports = new[] { "M", "T1", "T2" }.Select(n => new BambooFrameStability.TemporaryJointSupport(n, stiff)).ToArray()
                    };
                    var stiffModel = BambooFrameStability.Model(graph, placed.Select(graph.EdgeOf).ToArray(), stiffLimits);
                    var (stiffStages, stiffBefore, _) = BambooFrameStability.BuildStages(placed, null, stiffLimits);
                    var stiffFrame = StagedFrame.Prepare(stiffModel, stiffStages).Stage(Math.Max(0, stiffBefore));
                    var jaw = Motus.Construction.BambooGripKinematics.Free(at1RootP, p.ClampWorld, bestPlaceQ);
                    var aS = stiffFrame.EvaluateMember(stiffFrame.SelfWeight!, "AT1", 0).ReferenceFrame;
                    var bS = stiffFrame.EvaluateMember(stiffFrame.SelfWeight!, "AT1", 1).ReferenceFrame;
                    double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                    var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                    var comS = Motus.Construction.BambooGripKinematics.UniformCom(at1RootP, bestPlaceQ);
                    var referenceS = stiffFrame.EvaluateMember(stiffFrame.SelfWeight!, "AT1", tS).ReferenceFrame;
                    var mountS = new RobotAttachment("AT1", tS, Motus.Construction.BambooGripKinematics.Mul(
                        Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                    var held = StructureMountedRobot.Evaluate(stiffFrame, body, new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z), new("body", limits.MassPerMetre * t1.Length, jaw[3], jaw[7], jaw[11]) }, Array.Empty<double>(), mountS).Solution!;
                    _out.WriteLine($"AT1 T1T2 place brace {stiff:G3} N/m: held={held.MaxStressPa / 1e6:F3} MPa u={held.MaxTranslationM * 1000:F3} mm");
                }
            }
            var at1Stand = p.SaveDeep();
            foreach (var lOff in new[] { -0.09, -0.06, -0.03, 0.0, 0.03, 0.06, 0.09 })
            foreach (var rOff in new[] { -0.08, -0.04, 0.0, 0.04 })
            {
                p.RollbackDeep(at1Stand);
                if (!p.WalkStep("T1M", rOff, null, "T1M", lOff, null, $"probe-at1-t1m-{rOff}-{lOff}")
                    && !p.WalkStep("AT1", rOff, null, "T1M", lOff, null, $"probe-at1-t1m-at1-{rOff}-{lOff}"))
                { _out.WriteLine($"AT1→T1M r={rOff:F2} l={lOff:F2}: walk fail {p.Error}"); continue; }
                var rootT = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                foreach (var member in new[] { t1, md })
                {
                    var nStock = 0; var nStockClear = 0; var nUnder = 0; var best = double.PositiveInfinity;
                    var nPlace = 0; var nPlaceUnder = 0; var bestPlace = double.PositiveInfinity;
                    foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(member.Length))
                    {
                        foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(rootT, p.ClampWorld,
                            Motus.Construction.BambooGripKinematics.OnStrut(member.Store, o, "s"), new[] { p.JointsNow }, 16))
                        {
                            nStock++;
                            if (p.ContactsNow(q, BambooTrussLayout.JawOpenMm, p.GLNow, 0, p.LOn, p.ROn).Count != 0) continue;
                            nStockClear++;
                            var jaw = Motus.Construction.BambooGripKinematics.Free(rootT, p.ClampWorld, q);
                            var aS = frame.EvaluateMember(frame.SelfWeight!, "T1M", 0).ReferenceFrame;
                            var bS = frame.EvaluateMember(frame.SelfWeight!, "T1M", 1).ReferenceFrame;
                            double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                            var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                            var comS = Motus.Construction.BambooGripKinematics.UniformCom(rootT, q);
                            var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z), new("body", limits.MassPerMetre * member.Length, jaw[3], jaw[7], jaw[11]) };
                            var referenceS = frame.EvaluateMember(frame.SelfWeight!, "T1M", tS).ReferenceFrame;
                            var mountS = new RobotAttachment("T1M", tS, Motus.Construction.BambooGripKinematics.Mul(
                                Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                            var sMPa = StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                            if (sMPa < best) best = sMPa;
                            if (sMPa <= 50) nUnder++;
                        }
                        var target = new Motus.Construction.BambooGripKinematics.GripTarget(
                            member.Place.X + o * member.Place.Axis.X, member.Place.Y + o * member.Place.Axis.Y, member.Place.Z + o * member.Place.Axis.Z,
                            member.Place.Axis.X, member.Place.Axis.Y, member.Place.Axis.Z, "p");
                        foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(rootT, p.ClampWorld, target, new[] { p.JointsNow }, 16))
                        {
                            if (p.ContactsNow(q, BambooTrussLayout.JawClosedMm, p.GLNow, 1, p.LOn, p.ROn).Count != 0) continue;
                            nPlace++;
                            var jaw = Motus.Construction.BambooGripKinematics.Free(rootT, p.ClampWorld, q);
                            var aS = frame.EvaluateMember(frame.SelfWeight!, "T1M", 0).ReferenceFrame;
                            var bS = frame.EvaluateMember(frame.SelfWeight!, "T1M", 1).ReferenceFrame;
                            double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                            var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                            var comS = Motus.Construction.BambooGripKinematics.UniformCom(rootT, q);
                            var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z), new("body", limits.MassPerMetre * member.Length, jaw[3], jaw[7], jaw[11]) };
                            var referenceS = frame.EvaluateMember(frame.SelfWeight!, "T1M", tS).ReferenceFrame;
                            var mountS = new RobotAttachment("T1M", tS, Motus.Construction.BambooGripKinematics.Mul(
                                Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                            var sMPa = StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                            if (sMPa < bestPlace) bestPlace = sMPa;
                            if (sMPa <= 50) nPlaceUnder++;
                        }
                    }
                    _out.WriteLine($"{member.Id} AT1→T1M r={rOff:F2} l={lOff:F2}: stockClear={nStockClear}/{nStock} stockUnder50={nUnder} stockBest={(double.IsFinite(best) ? best.ToString("F3") : "n/a")} placeClear={nPlace} placeUnder50={nPlaceUnder} placeBest={(double.IsFinite(bestPlace) ? bestPlace.ToString("F3") : "n/a")}");
                }
            }
            p.RollbackDeep(at1Stand);
            }
            p.RollbackDeep(prefix);
            {
                var snapEmpty = p.SaveDeep();
                var beforeEmpty = p.Keys.Count;
                var emptyWalk = false;
                foreach (var rCane in new[] { "T1M", "AT1" })
                {
                    foreach (var rOff in new[] { -0.02, -0.08, -0.04, 0.0, 0.04 })
                    {
                        emptyWalk = p.WalkStep(rCane, rOff, null, "T1M", 0.09, null, $"probe-empty-t1m-009-{rCane}-{rOff}");
                        _out.WriteLine($"prefix empty T1M R={rCane} r={rOff:F2} l=0.09: {emptyWalk} {p.Error} clamp={p.ClampOn}");
                        if (emptyWalk) { ScanKeys("empty-t1m-009-walk", beforeEmpty, t1, frame); break; }
                        p.RollbackDeep(snapEmpty);
                    }
                    if (emptyWalk) break;
                }
                p.RollbackDeep(snapEmpty);
                Assert.True(p.WalkStep("AT1", -0.08, null, "AT1", 0.0, null, "probe-at1-then-009"), p.Error);
                beforeEmpty = p.Keys.Count;
                var at1Then = p.SaveDeep();
                foreach (var rCane in new[] { "T1M", "AT1" })
                {
                    foreach (var rOff in new[] { -0.08, -0.04, -0.02, 0.0, 0.04 })
                    {
                        emptyWalk = p.WalkStep(rCane, rOff, null, "T1M", 0.09, null, $"probe-at1-empty-t1m-009-{rCane}-{rOff}");
                        _out.WriteLine($"AT1 empty T1M R={rCane} r={rOff:F2} l=0.09: {emptyWalk} {p.Error} clamp={p.ClampOn}");
                        if (emptyWalk) break;
                        p.RollbackDeep(at1Then);
                    }
                    if (emptyWalk) break;
                }
                if (emptyWalk)
                {
                    ScanKeys("at1-empty-t1m-009-walk", beforeEmpty, t1, frame);
                    var beforeStock = p.Keys.Count;
                    var builtStock = p.BuildMember(t1);
                    _out.WriteLine($"T1M-009 stock T1T2: {builtStock} {p.Error}");
                    if (builtStock) ScanKeys("t1m-009-stock-t1t2", beforeStock, t1, frame);
                }
                p.RollbackDeep(snapEmpty);
            }
            foreach (var relay in new[] { "T1T2>A/z+", "MD>A/z+", "MD>M/z+" })
            {
                var snapRelay = p.SaveDeep();
                var park = BambooTrussLayout.Def(relay)!;
                var beforeRelay = p.Keys.Count;
                if (!p.BuildMember(park))
                { _out.WriteLine($"T1M-009 park {relay}: False {p.Error}"); p.RollbackDeep(snapRelay); continue; }
                var afterPark = p.SaveDeep();
                var walked009 = false;
                foreach (var rCane in new[] { "T1M", "AT1" })
                {
                    foreach (var rOff in new[] { -0.02, -0.08, -0.04, 0.0, 0.04 })
                    {
                        walked009 = p.WalkStep(rCane, rOff, null, "T1M", 0.09, null, $"probe-park-t1m-009-{relay}-{rCane}-{rOff}");
                        _out.WriteLine($"T1M-009 walk after {relay} R={rCane} r={rOff:F2}: {walked009} {p.Error} clamp={p.ClampOn}");
                        if (walked009) break;
                        p.RollbackDeep(afterPark);
                    }
                    if (walked009) break;
                }
                if (walked009)
                {
                    ScanKeys($"T1M-009-walk-{relay}", beforeRelay, park, frame);
                    var root009 = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                    var nRe = 0; var nReClear = 0; var nReUnder = 0; var bestRe = double.PositiveInfinity;
                    foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(park.Length))
                    {
                        var parkT = Motus.Construction.BambooGripKinematics.OnStrut(park.Place, o, "park");
                        foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(root009, p.ClampWorld, parkT, new[] { p.JointsNow }, 32))
                        {
                            nRe++;
                            if (p.ContactsNow(q, BambooTrussLayout.JawOpenMm, p.GLNow, 0, p.LOn, p.ROn).Count != 0) continue;
                            nReClear++;
                            var jaw = Motus.Construction.BambooGripKinematics.Free(root009, p.ClampWorld, q);
                            var aS = frame.EvaluateMember(frame.SelfWeight!, "T1M", 0).ReferenceFrame;
                            var bS = frame.EvaluateMember(frame.SelfWeight!, "T1M", 1).ReferenceFrame;
                            double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                            var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                            var comS = Motus.Construction.BambooGripKinematics.UniformCom(root009, q);
                            var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z), new("body", limits.MassPerMetre * park.Length, jaw[3], jaw[7], jaw[11]) };
                            var referenceS = frame.EvaluateMember(frame.SelfWeight!, "T1M", tS).ReferenceFrame;
                            var mountS = new RobotAttachment("T1M", tS, Motus.Construction.BambooGripKinematics.Mul(
                                Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                            var sMPa = StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                            if (sMPa < bestRe) bestRe = sMPa;
                            if (sMPa <= 50) nReUnder++;
                        }
                    }
                    _out.WriteLine($"T1M-009 regrasp {relay}: sol={nRe} clear={nReClear} under50={nReUnder} best={(double.IsFinite(bestRe) ? bestRe.ToString("F3") : "n/a")}");
                    var memberId = BambooTrussLayout.RelayMember(relay);
                    var placeDef = BambooTrussLayout.Def(memberId)!;
                    var beforePlace = p.Keys.Count;
                    var placed009 = p.BuildMember(placeDef);
                    _out.WriteLine($"T1M-009 place {memberId} after {relay}: {placed009} {p.Error}");
                    foreach (var line in p.Diag.TakeLast(8)) _out.WriteLine($"  diag {line}");
                    if (placed009) ScanKeys($"T1M-009-place-{memberId}", beforePlace, placeDef, frame);
                }
                p.RollbackDeep(afterPark);
                var toAt1 = p.WalkStep("AT1", -0.08, null, "AT1", 0.0, null, $"probe-park-at1-009-{relay}");
                _out.WriteLine($"T1M-009 AT1 after {relay}: {toAt1} {p.Error} clamp={p.ClampOn}");
                if (toAt1)
                {
                    var at1AfterPark = p.SaveDeep();
                    var walkedAt1 = false;
                    foreach (var rCane in new[] { "T1M", "AT1" })
                    {
                        foreach (var rOff in new[] { -0.08, -0.04, -0.02, 0.0, 0.04 })
                        {
                            walkedAt1 = p.WalkStep(rCane, rOff, null, "T1M", 0.09, null, $"probe-at1-t1m-009-{relay}-{rCane}-{rOff}");
                            _out.WriteLine($"T1M-009 AT1→T1M after {relay} R={rCane} r={rOff:F2}: {walkedAt1} {p.Error} clamp={p.ClampOn}");
                            if (walkedAt1) break;
                            p.RollbackDeep(at1AfterPark);
                        }
                        if (walkedAt1) break;
                    }
                    if (walkedAt1)
                    {
                        ScanKeys($"T1M-009-at1-walk-{relay}", beforeRelay, park, frame);
                        if (relay == "T1T2>A/z+")
                        {
                            var walkSnap = p.SaveDeep();
                            var keysW = p.Keys.ToList();
                            var cyclesW = BambooTrussMotion.CyclesOf(p);
                            var placedW = walkSnap.Placed;
                            var nRepair = 0; var nUnder = 0;
                            for (var i = Math.Max(1, beforeRelay); i < keysW.Count; i++)
                            {
                                var key = keysW[i];
                                if (key.Hold != 0 || key.BaseWorld is null) continue;
                                var onK = key.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true ? key.BaseOn[7..] : key.BaseOn;
                                if (onK is null || !frame.Model.Members.Any(m => m.Id == onK)) continue;
                                p.ResumeAt(keysW, cyclesW, i, placedW, "repair-walk");
                                var aa = frame.EvaluateMember(frame.SelfWeight!, onK, 0).ReferenceFrame;
                                var bb = frame.EvaluateMember(frame.SelfWeight!, onK, 1).ReferenceFrame;
                                double ddx = bb[3] - aa[3], ddy = bb[7] - aa[7], ddz = bb[11] - aa[11];
                                var tk = Math.Clamp(((key.BaseWorld[3] - aa[3]) * ddx + (key.BaseWorld[7] - aa[7]) * ddy + (key.BaseWorld[11] - aa[11]) * ddz) / (ddx * ddx + ddy * ddy + ddz * ddz), 0, 1);
                                var rk = key.Base == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                                double StressW(double[] q)
                                {
                                    var com = Motus.Construction.BambooGripKinematics.UniformCom(rk, q);
                                    var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z) };
                                    var referenceK = frame.EvaluateMember(frame.SelfWeight!, onK, tk).ReferenceFrame;
                                    var mountK = new RobotAttachment(onK, tk, Motus.Construction.BambooGripKinematics.Mul(
                                        Motus.Construction.BambooGripKinematics.Inv(referenceK), key.BaseWorld));
                                    return StructureMountedRobot.Evaluate(frame, body, masses, Array.Empty<double>(), mountK).Solution!.MaxStressPa / 1e6;
                                }
                                var startS = StressW(key.Q);
                                if (startS <= 50) continue;
                                nRepair++;
                                var bestQ = key.Q.ToArray(); var bestS = startS;
                                var needHold = key.Label.Contains("Grasp", StringComparison.Ordinal) || key.Label.Contains("Close", StringComparison.Ordinal)
                                    || key.Label.Contains("to placed-", StringComparison.Ordinal);
                                if (!needHold)
                                {
                                    for (var pass = 0; pass < 8; pass++)
                                    {
                                        var improved = false;
                                        for (var j = 0; j < bestQ.Length; j++)
                                        foreach (var step in new[] { 2.0, 4.0, 8.0, 16.0 })
                                        foreach (var sign in new[] { -1.0, 1.0 })
                                        {
                                            var q = bestQ.ToArray(); q[j] += sign * step;
                                            if (!Motus.Construction.BambooGripKinematics.WithinLimits(q)) continue;
                                            if (p.ContactsNow(q, key.GR, key.GL, key.Hold, key.LOn, key.ROn).Count != 0) continue;
                                            var sMPa = StressW(q);
                                            if (sMPa + 1e-6 < bestS) { bestS = sMPa; bestQ = q; improved = true; }
                                        }
                                        if (!improved) break;
                                    }
                                }
                                else
                                {
                                    var free0 = Motus.Construction.BambooGripKinematics.Free(rk, key.BaseWorld, key.Q);
                                    var holdTarget = new Motus.Construction.BambooGripKinematics.GripTarget(free0[3], free0[7], free0[11], free0[2], free0[6], free0[10], "p");
                                    var reIk = Motus.Construction.BambooGripKinematics.SolveGrip(rk, key.BaseWorld, holdTarget, new[] { key.Q }, 24)
                                        .Where(q => p.ContactsNow(q, key.GR, key.GL, key.Hold, key.LOn, key.ROn).Count == 0)
                                        .Select(q => (q, s: StressW(q))).OrderBy(x => x.s).FirstOrDefault();
                                    if (reIk.q is not null) { bestQ = reIk.q; bestS = reIk.s; }
                                }
                                if (bestS <= 50) nUnder++;
                                _out.WriteLine($"T1M-009 walk repair k{i} {key.Label} on {onK}: start={startS:F3} best={bestS:F3} hold={needHold}");
                            }
                            _out.WriteLine($"T1M-009 walk repair: tried={nRepair} under50={nUnder}");
                            p.RollbackDeep(walkSnap);
                            p.RollbackDeep(afterPark);
                            double PeakKeys(int from, BambooTrussLayout.MemberDef heldDef, bool clampOnly = false)
                            {
                                var keysP = p.Keys.ToList();
                                double peak = 0;
                                for (var i = Math.Max(1, from); i < keysP.Count; i++)
                                {
                                    var key = keysP[i];
                                    if (clampOnly && !(key.Label.Contains("Grasp", StringComparison.Ordinal) || key.Label.Contains("Close", StringComparison.Ordinal)
                                        || key.Label.Contains("to placed-", StringComparison.Ordinal) || key.Label.Contains("Place", StringComparison.Ordinal)
                                        || key.Label.Contains("pull out", StringComparison.Ordinal))) continue;
                                    var onK = key.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true ? key.BaseOn[7..] : key.BaseOn;
                                    if (onK is null || key.BaseWorld is null || !frame.Model.Members.Any(m => m.Id == onK)) continue;
                                    var aa = frame.EvaluateMember(frame.SelfWeight!, onK, 0).ReferenceFrame;
                                    var bb = frame.EvaluateMember(frame.SelfWeight!, onK, 1).ReferenceFrame;
                                    double ddx = bb[3] - aa[3], ddy = bb[7] - aa[7], ddz = bb[11] - aa[11];
                                    var tk = Math.Clamp(((key.BaseWorld[3] - aa[3]) * ddx + (key.BaseWorld[7] - aa[7]) * ddy + (key.BaseWorld[11] - aa[11]) * ddz) / (ddx * ddx + ddy * ddy + ddz * ddz), 0, 1);
                                    var rk = key.Base == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                                    var com = Motus.Construction.BambooGripKinematics.UniformCom(rk, key.Q);
                                    var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z) };
                                    if (key.Hold == 1 && key.PayloadInRight is { } held)
                                    {
                                        var jaw = Motus.Construction.BambooGripKinematics.Grippers(rk, Motus.Construction.BambooGripKinematics.Identity(), key.Q).R;
                                        var center = Motus.Construction.BambooGripKinematics.Pos(Motus.Construction.BambooGripKinematics.Mul(jaw, Motus.Geometry.Transforms.FromFrame(held)));
                                        masses.Add(new("body", limits.MassPerMetre * heldDef.Length, center.X, center.Y, center.Z));
                                    }
                                    var referenceK = frame.EvaluateMember(frame.SelfWeight!, onK, tk).ReferenceFrame;
                                    var mountK = new RobotAttachment(onK, tk, Motus.Construction.BambooGripKinematics.Mul(
                                        Motus.Construction.BambooGripKinematics.Inv(referenceK), key.BaseWorld));
                                    peak = Math.Max(peak, StructureMountedRobot.Evaluate(frame, body, masses, Array.Empty<double>(), mountK).Solution!.MaxStressPa / 1e6);
                                }
                                return peak;
                            }
                            foreach (var lA in new[] { -0.09, -0.06, -0.03, 0.0, 0.03, 0.06, 0.09 })
                            {
                                p.RollbackDeep(afterPark);
                                var beforeA = p.Keys.Count;
                                if (!p.WalkStep("AT1", -0.08, null, "AT1", lA, null, $"probe-land-at1-{lA}"))
                                { _out.WriteLine($"T1M-009 land AT1 l={lA:F2}: walk fail {p.Error}"); continue; }
                                var peakA = PeakKeys(beforeA, park);
                                var clampA = PeakKeys(beforeA, park, true);
                                var afterA = p.SaveDeep();
                                var bestT = ""; var bestPeak = double.PositiveInfinity; var nPlaceOk = 0;
                                foreach (var rT in new[] { -0.08, -0.06, -0.04, -0.02, 0.0 })
                                foreach (var lT in new[] { 0.09, 0.06, 0.0, -0.06, -0.09 })
                                {
                                    p.RollbackDeep(afterA);
                                    var beforeT = p.Keys.Count;
                                    if (!p.WalkStep("T1M", rT, null, "T1M", lT, null, $"probe-land-t1m-{lA}-{rT}-{lT}")) continue;
                                    var peakT = PeakKeys(beforeT, park);
                                    var clampT = PeakKeys(beforeT, park, true);
                                    var beforeP = p.Keys.Count;
                                    var placedT = p.BuildMember(t1);
                                    var peakP = placedT ? PeakKeys(beforeP, t1) : double.PositiveInfinity;
                                    var clampP = placedT ? PeakKeys(beforeP, t1, true) : double.PositiveInfinity;
                                    if (placedT) nPlaceOk++;
                                    var peakAll = Math.Max(clampA, Math.Max(clampT, clampP));
                                    if (peakAll < bestPeak) { bestPeak = peakAll; bestT = $"r={rT:F2} l={lT:F2} place={placedT} clampT={clampT:F3} clampP={(double.IsFinite(clampP) ? clampP.ToString("F3") : "n/a")} peakT={peakT:F3} peakP={(double.IsFinite(peakP) ? peakP.ToString("F3") : "n/a")}"; }
                                    if (clampA <= 50 && clampT <= 50 && placedT && clampP <= 50)
                                        _out.WriteLine($"T1M-009 land clamp-ok AT1 l={lA:F2} T1M r={rT:F2} l={lT:F2}: clampA={clampA:F3} clampT={clampT:F3} clampP={clampP:F3} peakA={peakA:F3} peakT={peakT:F3} peakP={peakP:F3}");
                                }
                                _out.WriteLine($"T1M-009 land AT1 l={lA:F2}: peakA={peakA:F3} clampA={clampA:F3} placeOk={nPlaceOk} best={bestT} clampAll={(double.IsFinite(bestPeak) ? bestPeak.ToString("F3") : "n/a")}");
                                p.RollbackDeep(afterPark);
                                var at1Place = BambooTrussLayout.Def("AT1")!.Place;
                                var nLandIk = 0; var nLandClear = 0; var nLandUnder = 0; var bestLand = double.PositiveInfinity;
                                double[]? bestRPref = null; double[]? bestLPref = null; var bestRA = -0.08;
                                var landQs = new List<(double[] Q, double S, double[] LWorld, double[] RWorld, double RA)>();
                                foreach (var rA in new[] { -0.09, -0.08, -0.06, -0.04, -0.02, 0.0, 0.02, 0.04, 0.06, 0.08, 0.09 })
                                foreach (var qR in Motus.Construction.BambooGripKinematics.SolveGrip(
                                    Motus.Construction.BambooGripKinematics.Gripper.L, p.ClampWorld,
                                    Motus.Construction.BambooGripKinematics.OnStrut(at1Place, rA, "placed-AT1"), new[] { p.JointsNow }, 32))
                                {
                                    var rWorld = Motus.Construction.BambooGripKinematics.Free(Motus.Construction.BambooGripKinematics.Gripper.L, p.ClampWorld, qR);
                                    foreach (var qL in Motus.Construction.BambooGripKinematics.SolveGrip(
                                        Motus.Construction.BambooGripKinematics.Gripper.R, rWorld,
                                        Motus.Construction.BambooGripKinematics.OnStrut(at1Place, lA, "placed-AT1"), new[] { qR }, 12))
                                    {
                                        nLandIk++;
                                        var lWorld = Motus.Construction.BambooGripKinematics.Free(Motus.Construction.BambooGripKinematics.Gripper.R, rWorld, qL);
                                        var aS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 0).ReferenceFrame;
                                        var bS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 1).ReferenceFrame;
                                        double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                                        var tS = Math.Clamp(((lWorld[3] - aS[3]) * dxS + (lWorld[7] - aS[7]) * dyS + (lWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                                        var comS = Motus.Construction.BambooGripKinematics.UniformCom(Motus.Construction.BambooGripKinematics.Gripper.L, qL);
                                        var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z) };
                                        var referenceS = frame.EvaluateMember(frame.SelfWeight!, "AT1", tS).ReferenceFrame;
                                        var mountS = new RobotAttachment("AT1", tS, Motus.Construction.BambooGripKinematics.Mul(
                                            Motus.Construction.BambooGripKinematics.Inv(referenceS), lWorld));
                                        var sL = StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                                        var tR = Math.Clamp(((rWorld[3] - aS[3]) * dxS + (rWorld[7] - aS[7]) * dyS + (rWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                                        var comR = Motus.Construction.BambooGripKinematics.UniformCom(Motus.Construction.BambooGripKinematics.Gripper.R, qL);
                                        var massesR = new List<LinkMass> { new("body", limits.RobotMassKg, comR.X, comR.Y, comR.Z) };
                                        var referenceR = frame.EvaluateMember(frame.SelfWeight!, "AT1", tR).ReferenceFrame;
                                        var mountR = new RobotAttachment("AT1", tR, Motus.Construction.BambooGripKinematics.Mul(
                                            Motus.Construction.BambooGripKinematics.Inv(referenceR), rWorld));
                                        var sR = StructureMountedRobot.Evaluate(frame, body, massesR, Array.Empty<double>(), mountR).Solution!.MaxStressPa / 1e6;
                                        var sMPa = Math.Max(sL, sR);
                                        nLandClear++;
                                        if (sMPa < bestLand) { bestLand = sMPa; bestRPref = rWorld; bestLPref = lWorld; bestRA = rA; }
                                        if (sMPa <= 50) { nLandUnder++; landQs.Add((qL, sMPa, lWorld, rWorld, rA)); }
                                        if (sMPa <= 50.5)
                                            _out.WriteLine($"T1M-009 AT1 dual land l={lA:F2} r={rA:F2}: sL={sL:F3} sR={sR:F3} max={sMPa:F3}");
                                    }
                                }
                                _out.WriteLine($"T1M-009 AT1 land IK l={lA:F2}: sol={nLandIk} scored={nLandClear} under50={nLandUnder} best={(double.IsFinite(bestLand) ? bestLand.ToString("F3") : "n/a")}");
                                if (bestLPref is not null)
                                {
                                    p.RollbackDeep(afterPark);
                                    var beforePref = p.Keys.Count;
                                    var walkedPref = p.WalkStep("AT1", bestRA, bestRPref, "AT1", lA, bestLPref, $"probe-pref-at1-{lA}");
                                    var clampPref = walkedPref ? PeakKeys(beforePref, park, true) : double.PositiveInfinity;
                                    _out.WriteLine($"T1M-009 AT1 pref land l={lA:F2} r={bestRA:F2}: {walkedPref} {p.Error} clamp={(double.IsFinite(clampPref) ? clampPref.ToString("F3") : "n/a")} peak={(walkedPref ? PeakKeys(beforePref, park).ToString("F3") : "n/a")}");
                                    if (walkedPref) ScanKeys($"T1M-009-pref-at1-{lA:F2}", beforePref, park, frame);
                                    if (walkedPref)
                                    {
                                        var nClearLow = 0; double bestClearLow = double.PositiveInfinity; double[]? clearQ = null;
                                        foreach (var cand in landQs.OrderBy(x => x.S))
                                        {
                                            if (p.ContactsNow(cand.Q, p.GRNow, p.GLNow, 0, p.LOn, p.ROn).Count != 0) continue;
                                            nClearLow++;
                                            if (cand.S < bestClearLow) { bestClearLow = cand.S; clearQ = cand.Q; }
                                        }
                                        var movedLow = clearQ is not null && p.ProbeMove(clearQ, p.GRNow, p.GLNow);
                                        var frameErr = bestLPref is null ? double.PositiveInfinity : p.ClampWorld.Zip(bestLPref, (a, b) => Math.Abs(a - b)).Take(12).Sum();
                                        _out.WriteLine($"T1M-009 AT1 low-stress rolls l={lA:F2}: clear={nClearLow}/{landQs.Count} bestClear={(double.IsFinite(bestClearLow) ? bestClearLow.ToString("F3") : "n/a")} probe={movedLow} frameErr={frameErr:F3}");
                                        if (movedLow) clampPref = PeakKeys(beforePref, park, true);
                                        if (clampPref > 50)
                                        {
                                            foreach (var cand in landQs.OrderBy(x => x.S))
                                            {
                                                p.RollbackDeep(afterPark);
                                                var beforeTry = p.Keys.Count;
                                                if (!p.WalkStep("AT1", cand.RA, cand.RWorld, "AT1", lA, cand.LWorld, $"probe-pref-at1-{lA}-{cand.S:F1}")) continue;
                                                var clampTry = PeakKeys(beforeTry, park, true);
                                                var errTry = p.ClampWorld.Zip(cand.LWorld, (a, b) => Math.Abs(a - b)).Take(12).Sum();
                                                _out.WriteLine($"T1M-009 AT1 try land l={lA:F2} s={cand.S:F3}: clamp={clampTry:F3} frameErr={errTry:F3}");
                                                if (clampTry <= 50) { clampPref = clampTry; break; }
                                            }
                                        }
                                        var afterPref = p.SaveDeep();
                                        if (clampPref <= 50)
                                        {
                                            var t1mPlace = BambooTrussLayout.Def("T1M")!.Place;
                                            var t1mLands = new List<(double S, double RT, double LT, double[] RWorld, double[] LWorld)>();
                                            var bestDual = double.PositiveInfinity; var bestDualNote = "";
                                            foreach (var rT in new[] { -0.09, -0.08, -0.06, -0.04, -0.02, 0.0, 0.02, 0.04, 0.06, 0.08, 0.09 })
                                            foreach (var qR in Motus.Construction.BambooGripKinematics.SolveGrip(
                                                Motus.Construction.BambooGripKinematics.Gripper.L, p.ClampWorld,
                                                Motus.Construction.BambooGripKinematics.OnStrut(t1mPlace, rT, "placed-T1M"), new[] { p.JointsNow }, 32))
                                            {
                                                var rWorld = Motus.Construction.BambooGripKinematics.Free(Motus.Construction.BambooGripKinematics.Gripper.L, p.ClampWorld, qR);
                                                foreach (var lT in new[] { -0.09, -0.06, -0.03, 0.0, 0.03, 0.06, 0.09 })
                                                foreach (var qL in Motus.Construction.BambooGripKinematics.SolveGrip(
                                                    Motus.Construction.BambooGripKinematics.Gripper.R, rWorld,
                                                    Motus.Construction.BambooGripKinematics.OnStrut(t1mPlace, lT, "placed-T1M"), new[] { qR }, 12))
                                                {
                                                    var lWorld = Motus.Construction.BambooGripKinematics.Free(Motus.Construction.BambooGripKinematics.Gripper.R, rWorld, qL);
                                                    double Dual(string on, double[] world, Motus.Construction.BambooGripKinematics.Gripper g, double[] q)
                                                    {
                                                        var aS = frame.EvaluateMember(frame.SelfWeight!, on, 0).ReferenceFrame;
                                                        var bS = frame.EvaluateMember(frame.SelfWeight!, on, 1).ReferenceFrame;
                                                        double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                                                        var tS = Math.Clamp(((world[3] - aS[3]) * dxS + (world[7] - aS[7]) * dyS + (world[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                                                        var comS = Motus.Construction.BambooGripKinematics.UniformCom(g, q);
                                                        var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z) };
                                                        var referenceS = frame.EvaluateMember(frame.SelfWeight!, on, tS).ReferenceFrame;
                                                        var mountS = new RobotAttachment(on, tS, Motus.Construction.BambooGripKinematics.Mul(
                                                            Motus.Construction.BambooGripKinematics.Inv(referenceS), world));
                                                        return StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                                                    }
                                                    var sMax = Math.Max(Dual("AT1", p.ClampWorld, Motus.Construction.BambooGripKinematics.Gripper.L, qR),
                                                        Dual("T1M", rWorld, Motus.Construction.BambooGripKinematics.Gripper.R, qL));
                                                    sMax = Math.Max(sMax, Dual("T1M", lWorld, Motus.Construction.BambooGripKinematics.Gripper.L, qL));
                                                    if (sMax < bestDual) { bestDual = sMax; bestDualNote = $"r={rT:F2} l={lT:F2}"; }
                                                    if (sMax <= 50.5)
                                                        _out.WriteLine($"T1M-009 T1M dual land from AT1 l={lA:F2}: r={rT:F2} l={lT:F2} max={sMax:F3}");
                                                    if (sMax <= 50 && !t1mLands.Any(x => Math.Abs(x.RT - rT) < 1e-9 && Math.Abs(x.LT - lT) < 1e-9))
                                                        t1mLands.Add((sMax, rT, lT, rWorld, lWorld));
                                                }
                                            }
                                            _out.WriteLine($"T1M-009 T1M dual best from AT1 l={lA:F2}: {(double.IsFinite(bestDual) ? bestDual.ToString("F3") : "n/a")} {bestDualNote} under50={t1mLands.Count}");
                                            foreach (var land in t1mLands.OrderBy(x => x.S).Take(8))
                                            {
                                                p.RollbackDeep(afterPref);
                                                var beforeT = p.Keys.Count;
                                                if (!p.WalkStep("T1M", land.RT, land.RWorld, "T1M", land.LT, land.LWorld, $"probe-pref-t1m-dual-{lA}-{land.RT}-{land.LT}")) continue;
                                                var clampT = PeakKeys(beforeT, park, true);
                                                var peakT = PeakKeys(beforeT, park);
                                                ScanKeys($"T1M-009-dual-t1m-{lA:F2}-{land.RT:F2}-{land.LT:F2}", beforeT, park, frame);
                                                var afterLandT = p.SaveDeep();
                                                var beforeP = p.Keys.Count;
                                                var placedT = p.BuildMember(t1);
                                                var clampP = placedT ? PeakKeys(beforeP, t1, true) : double.PositiveInfinity;
                                                _out.WriteLine($"T1M-009 dual T1M from AT1 l={lA:F2} r={land.RT:F2} l={land.LT:F2}: ik={land.S:F3} clampT={clampT:F3} peakT={peakT:F3} place={placedT} clampP={(double.IsFinite(clampP) ? clampP.ToString("F3") : "n/a")} {p.Error}");
                                                if (placedT) ScanKeys($"T1M-009-dual-place-{lA:F2}-{land.RT:F2}-{land.LT:F2}", beforeP, t1, frame);
                                                if (!placedT)
                                                {
                                                    foreach (var line in p.Diag.TakeLast(6)) _out.WriteLine($"  diag {line}");
                                                    var oldGrasp = BambooTrussPlanner.GraspSolutionsPerOffset;
                                                    BambooTrussPlanner.GraspSolutionsPerOffset = 8;
                                                    p.RollbackDeep(afterLandT);
                                                    beforeP = p.Keys.Count;
                                                    placedT = p.BuildMember(t1);
                                                    _out.WriteLine($"T1M-009 dual place retry grasps=8: {placedT} {p.Error}");
                                                    if (placedT) ScanKeys($"T1M-009-dual-place8-{lA:F2}-{land.RT:F2}-{land.LT:F2}", beforeP, t1, frame);
                                                    BambooTrussPlanner.GraspSolutionsPerOffset = oldGrasp;
                                                    if (!placedT)
                                                    {
                                                        p.RollbackDeep(afterLandT);
                                                        var rootP = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                                                        var reached = false;
                                                        foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(park.Length))
                                                        foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(rootP, p.ClampWorld,
                                                            Motus.Construction.BambooGripKinematics.OnStrut(park.Place, o, "park"), new[] { p.JointsNow }, 16))
                                                        {
                                                            if (p.ContactsNow(q, BambooTrussLayout.JawOpenMm, p.GLNow, 0, p.LOn, p.ROn).Count != 0) continue;
                                                            if (!p.ProbeMove(q, BambooTrussLayout.JawOpenMm, p.GLNow)) continue;
                                                            reached = true;
                                                            beforeP = p.Keys.Count;
                                                            placedT = p.BuildMember(t1);
                                                            _out.WriteLine($"T1M-009 dual place after probe o={o:F3}: {placedT} {p.Error}");
                                                            if (placedT) ScanKeys($"T1M-009-dual-place-probe-{lA:F2}", beforeP, t1, frame);
                                                            break;
                                                        }
                                                        if (!reached) _out.WriteLine("T1M-009 dual place probe: no park grasp");
                                                    }
                                                }
                                            }
                                        }
                                        foreach (var rT in new[] { -0.08, -0.06, -0.04, -0.02 })
                                        foreach (var lT in new[] { 0.09, 0.06, 0.0 })
                                        {
                                            p.RollbackDeep(afterPref);
                                            var beforeT = p.Keys.Count;
                                            if (!p.WalkStep("T1M", rT, null, "T1M", lT, null, $"probe-pref-t1m-{lA}-{rT}-{lT}")) continue;
                                            var clampT = PeakKeys(beforeT, park, true);
                                            var beforeP = p.Keys.Count;
                                            var placedT = p.BuildMember(t1);
                                            var clampP = placedT ? PeakKeys(beforeP, t1, true) : double.PositiveInfinity;
                                            _out.WriteLine($"T1M-009 pref AT1 l={lA:F2} → T1M r={rT:F2} l={lT:F2}: clampA={clampPref:F3} clampT={clampT:F3} place={placedT} clampP={(double.IsFinite(clampP) ? clampP.ToString("F3") : "n/a")}");
                                        }
                                    }
                                }
                            }
                            p.RollbackDeep(afterPark);
                            Assert.True(p.WalkStep("AT1", -0.08, null, "AT1", 0.0, null, "probe-park-at1-009-restore"), p.Error);
                            Assert.True(p.WalkStep("T1M", -0.08, null, "T1M", 0.09, null, "probe-at1-t1m-009-restore"), p.Error);
                        }
                        var memberId = BambooTrussLayout.RelayMember(relay);
                        var placeDef = BambooTrussLayout.Def(memberId)!;
                        var beforePlace = p.Keys.Count;
                        var placed009 = p.BuildMember(placeDef);
                        _out.WriteLine($"T1M-009 place {memberId} via AT1 after {relay}: {placed009} {p.Error}");
                        if (placed009) ScanKeys($"T1M-009-at1-place-{memberId}", beforePlace, placeDef, frame);
                        if (placed009 && relay == "T1T2>A/z+")
                        {
                            var keysPlace = p.Keys.ToList();
                            for (var i = beforePlace; i < keysPlace.Count; i++)
                            {
                                var key = keysPlace[i];
                                var onK = key.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true ? key.BaseOn[7..] : key.BaseOn;
                                if (onK != "T1M" || key.BaseWorld is null) continue;
                                var aa = frame.EvaluateMember(frame.SelfWeight!, onK, 0).ReferenceFrame;
                                var bb = frame.EvaluateMember(frame.SelfWeight!, onK, 1).ReferenceFrame;
                                double ddx = bb[3] - aa[3], ddy = bb[7] - aa[7], ddz = bb[11] - aa[11];
                                var tk = Math.Clamp(((key.BaseWorld[3] - aa[3]) * ddx + (key.BaseWorld[7] - aa[7]) * ddy + (key.BaseWorld[11] - aa[11]) * ddz) / (ddx * ddx + ddy * ddy + ddz * ddz), 0, 1);
                                var rk = key.Base == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                                double StressK(double[] q, int hold)
                                {
                                    var com = Motus.Construction.BambooGripKinematics.UniformCom(rk, q);
                                    var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z) };
                                    if (hold == 1 && key.PayloadInRight is { } held)
                                    {
                                        var jaw = Motus.Construction.BambooGripKinematics.Grippers(rk, Motus.Construction.BambooGripKinematics.Identity(), q).R;
                                        var center = Motus.Construction.BambooGripKinematics.Pos(Motus.Construction.BambooGripKinematics.Mul(jaw, Motus.Geometry.Transforms.FromFrame(held)));
                                        masses.Add(new("body", limits.MassPerMetre * placeDef.Length, center.X, center.Y, center.Z));
                                    }
                                    var referenceK = frame.EvaluateMember(frame.SelfWeight!, onK, tk).ReferenceFrame;
                                    var mountK = new RobotAttachment(onK, tk, Motus.Construction.BambooGripKinematics.Mul(
                                        Motus.Construction.BambooGripKinematics.Inv(referenceK), key.BaseWorld));
                                    return StructureMountedRobot.Evaluate(frame, body, masses, Array.Empty<double>(), mountK).Solution!.MaxStressPa / 1e6;
                                }
                                var startS = StressK(key.Q, key.Hold);
                                if (startS <= 50) continue;
                                var bestQ = key.Q.ToArray(); var bestS = startS;
                                for (var pass = 0; pass < 8; pass++)
                                {
                                    var improved = false;
                                    for (var j = 0; j < bestQ.Length; j++)
                                    foreach (var step in new[] { 2.0, 4.0, 8.0, 16.0 })
                                    foreach (var sign in new[] { -1.0, 1.0 })
                                    {
                                        var q = bestQ.ToArray(); q[j] += sign * step;
                                        if (!Motus.Construction.BambooGripKinematics.WithinLimits(q)) continue;
                                        if (p.ContactsNow(q, key.GR, key.GL, key.Hold, key.LOn, key.ROn).Count != 0) continue;
                                        var sMPa = StressK(q, key.Hold);
                                        if (sMPa + 1e-6 < bestS) { bestS = sMPa; bestQ = q; improved = true; }
                                    }
                                    if (!improved) break;
                                }
                                _out.WriteLine($"T1M-009 place repair k{i} {key.Label}: start={startS:F3} best={bestS:F3} q={string.Join(",", bestQ.Select(x => x.ToString("F1")))}");
                            }
                        }
                    }
                    if (relay == "T1T2>A/z+")
                    {
                        p.RollbackDeep(afterPark);
                        foreach (var lOffA in new[] { -0.09, -0.06, -0.03, 0.0, 0.03, 0.06, 0.09 })
                        foreach (var rOffA in new[] { -0.08, -0.04, -0.02, 0.0, 0.04 })
                        {
                            p.RollbackDeep(afterPark);
                            if (!p.WalkStep("AT1", rOffA, null, "AT1", lOffA, null, $"probe-at1-off-{rOffA}-{lOffA}"))
                            { _out.WriteLine($"T1M-009 AT1 stand r={rOffA:F2} l={lOffA:F2}: walk fail {p.Error}"); continue; }
                            var rootA = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                            double StressA(double[] q, double massKg)
                            {
                                var aS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 0).ReferenceFrame;
                                var bS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 1).ReferenceFrame;
                                double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                                var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                                var comS = Motus.Construction.BambooGripKinematics.UniformCom(rootA, q);
                                var massesS = new List<LinkMass> { new("body", massKg, comS.X, comS.Y, comS.Z) };
                                var referenceS = frame.EvaluateMember(frame.SelfWeight!, "AT1", tS).ReferenceFrame;
                                var mountS = new RobotAttachment("AT1", tS, Motus.Construction.BambooGripKinematics.Mul(
                                    Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                                return StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                            }
                            var qA = p.JointsNow.ToArray(); var sA = StressA(qA, limits.RobotMassKg);
                            for (var pass = 0; pass < 6; pass++)
                            {
                                var improved = false;
                                for (var j = 0; j < qA.Length; j++)
                                foreach (var step in new[] { 4.0, 8.0, 16.0 })
                                foreach (var sign in new[] { -1.0, 1.0 })
                                {
                                    var q = qA.ToArray(); q[j] += sign * step;
                                    if (!Motus.Construction.BambooGripKinematics.WithinLimits(q)) continue;
                                    if (p.ContactsNow(q, p.GRNow, p.GLNow, 0, p.LOn, p.ROn).Count != 0) continue;
                                    var sMPa = StressA(q, limits.RobotMassKg);
                                    if (sMPa + 1e-6 < sA) { sA = sMPa; qA = q; improved = true; }
                                }
                                if (!improved) break;
                            }
                            if (!p.ProbeMove(qA, p.GRNow, p.GLNow))
                            { _out.WriteLine($"T1M-009 AT1 stand r={rOffA:F2} l={lOffA:F2}: compact move fail empty={sA:F3}"); continue; }
                            var t1mDefA = BambooTrussLayout.Members.First(m => m.Id == "T1M");
                            var bestGA = double.PositiveInfinity; var nUnderA = 0; var bestOffA = double.NaN;
                            foreach (var rT in new[] { -0.09, -0.08, -0.06, -0.04, -0.02, 0.0, 0.02, 0.04, 0.06, 0.08, 0.09 })
                            {
                                var target = Motus.Construction.BambooGripKinematics.OnStrut(t1mDefA.Place, rT, "placed-T1M");
                                foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(rootA, p.ClampWorld, target, new[] { p.JointsNow }, 16))
                                {
                                    if (p.ContactsNow(q, BambooTrussLayout.JawClosedMm, p.GLNow, 0, p.LOn, "placed-T1M").Count != 0) continue;
                                    var sMPa = StressA(q, limits.RobotMassKg);
                                    if (sMPa < bestGA) { bestGA = sMPa; bestOffA = rT; }
                                    if (sMPa <= 50) nUnderA++;
                                }
                            }
                            var halfS = double.IsFinite(bestGA) && bestOffA is var offA && double.IsFinite(offA)
                                ? Motus.Construction.BambooGripKinematics.SolveGrip(rootA, p.ClampWorld,
                                    Motus.Construction.BambooGripKinematics.OnStrut(t1mDefA.Place, offA, "placed-T1M"), new[] { p.JointsNow }, 16)
                                    .Where(q => p.ContactsNow(q, BambooTrussLayout.JawClosedMm, p.GLNow, 0, p.LOn, "placed-T1M").Count == 0)
                                    .Select(q => StressA(q, limits.RobotMassKg / 2)).DefaultIfEmpty(double.PositiveInfinity).Min()
                                : double.PositiveInfinity;
                            _out.WriteLine($"T1M-009 AT1 stand r={rOffA:F2} l={lOffA:F2}: empty={sA:F3} graspBest={(double.IsFinite(bestGA) ? bestGA.ToString("F3") : "n/a")} rT={(double.IsFinite(bestOffA) ? bestOffA.ToString("F2") : "n/a")} under50={nUnderA} halfMass={(double.IsFinite(halfS) ? halfS.ToString("F3") : "n/a")}");
                        }
                        p.RollbackDeep(afterPark);
                        var beforeAt1L9Walk = p.Keys.Count;
                        if (p.WalkStep("AT1", -0.02, null, "AT1", 0.09, null, "probe-at1-l009"))
                        {
                            ScanKeys("T1M-009-at1-l009-walk", beforeAt1L9Walk, park, frame);
                            var rootL9 = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                            double StressL9(double[] q)
                            {
                                var aS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 0).ReferenceFrame;
                                var bS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 1).ReferenceFrame;
                                double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                                var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                                var comS = Motus.Construction.BambooGripKinematics.UniformCom(rootL9, q);
                                var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z) };
                                var referenceS = frame.EvaluateMember(frame.SelfWeight!, "AT1", tS).ReferenceFrame;
                                var mountS = new RobotAttachment("AT1", tS, Motus.Construction.BambooGripKinematics.Mul(
                                    Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                                return StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                            }
                            var qL9 = p.JointsNow.ToArray(); var sL9 = StressL9(qL9);
                            for (var pass = 0; pass < 8; pass++)
                            {
                                var improved = false;
                                for (var j = 0; j < qL9.Length; j++)
                                foreach (var step in new[] { 2.0, 4.0, 8.0, 16.0 })
                                foreach (var sign in new[] { -1.0, 1.0 })
                                {
                                    var q = qL9.ToArray(); q[j] += sign * step;
                                    if (!Motus.Construction.BambooGripKinematics.WithinLimits(q)) continue;
                                    if (p.ContactsNow(q, p.GRNow, p.GLNow, 0, p.LOn, p.ROn).Count != 0) continue;
                                    var sMPa = StressL9(q);
                                    if (sMPa + 1e-6 < sL9) { sL9 = sMPa; qL9 = q; improved = true; }
                                }
                                if (!improved) break;
                            }
                            var afterAt1L9 = p.SaveDeep();
                            foreach (var rWalkU in new[] { -0.08, -0.02 })
                            {
                                p.RollbackDeep(afterAt1L9);
                                var walkedU = p.WalkStep("T1M", rWalkU, null, "T1M", 0.09, null, $"probe-at1-l009-raw-t1m-{rWalkU}");
                                _out.WriteLine($"T1M-009 AT1 l=0.09 raw → T1M r={rWalkU:F2} l=0.09: {walkedU} {p.Error} clamp={p.ClampOn}");
                                if (!walkedU) continue;
                                var beforePlaceU = p.Keys.Count;
                                var placedU = p.BuildMember(t1);
                                _out.WriteLine($"T1M-009 AT1 l=0.09 raw place T1T2 r={rWalkU:F2}: {placedU} {p.Error}");
                                if (placedU) ScanKeys($"T1M-009-l009-raw-place-{rWalkU:F2}", beforePlaceU, t1, frame);
                            }
                            p.RollbackDeep(afterAt1L9);
                            _out.WriteLine($"T1M-009 AT1 l=0.09 compact: start={StressL9(p.JointsNow):F3} best={sL9:F3}");
                            if (p.ProbeMove(qL9, p.GRNow, p.GLNow))
                            {
                                var afterCompactAt1 = p.SaveDeep();
                                var beforeAt1Place = p.Keys.Count;
                                var at1Place = p.BuildMember(t1);
                                _out.WriteLine($"T1M-009 AT1 l=0.09 retrieve/place T1T2: {at1Place} {p.Error}");
                                if (at1Place)
                                {
                                    ScanKeys("T1M-009-at1-l009-place", beforeAt1Place, t1, frame);
                                    var keysAt1Place = p.Keys.ToList();
                                    for (var i = beforeAt1Place; i < keysAt1Place.Count; i++)
                                    {
                                        var key = keysAt1Place[i];
                                        var onK = key.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true ? key.BaseOn[7..] : key.BaseOn;
                                        if (onK != "AT1" || key.BaseWorld is null) continue;
                                        var aa = frame.EvaluateMember(frame.SelfWeight!, onK, 0).ReferenceFrame;
                                        var bb = frame.EvaluateMember(frame.SelfWeight!, onK, 1).ReferenceFrame;
                                        double ddx = bb[3] - aa[3], ddy = bb[7] - aa[7], ddz = bb[11] - aa[11];
                                        var tk = Math.Clamp(((key.BaseWorld[3] - aa[3]) * ddx + (key.BaseWorld[7] - aa[7]) * ddy + (key.BaseWorld[11] - aa[11]) * ddz) / (ddx * ddx + ddy * ddy + ddz * ddz), 0, 1);
                                        var rk = key.Base == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                                        double StressAt1Place(double[] q, int hold)
                                        {
                                            var com = Motus.Construction.BambooGripKinematics.UniformCom(rk, q);
                                            var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z) };
                                            if (hold == 1 && key.PayloadInRight is { } held)
                                            {
                                                var jaw = Motus.Construction.BambooGripKinematics.Grippers(rk, Motus.Construction.BambooGripKinematics.Identity(), q).R;
                                                var center = Motus.Construction.BambooGripKinematics.Pos(Motus.Construction.BambooGripKinematics.Mul(jaw, Motus.Geometry.Transforms.FromFrame(held)));
                                                masses.Add(new("body", limits.MassPerMetre * t1.Length, center.X, center.Y, center.Z));
                                            }
                                            var referenceK = frame.EvaluateMember(frame.SelfWeight!, onK, tk).ReferenceFrame;
                                            var mountK = new RobotAttachment(onK, tk, Motus.Construction.BambooGripKinematics.Mul(
                                                Motus.Construction.BambooGripKinematics.Inv(referenceK), key.BaseWorld));
                                            return StructureMountedRobot.Evaluate(frame, body, masses, Array.Empty<double>(), mountK).Solution!.MaxStressPa / 1e6;
                                        }
                                        var startS = StressAt1Place(key.Q, key.Hold);
                                        if (startS <= 50) continue;
                                        var bestQ = key.Q.ToArray(); var bestS = startS;
                                        for (var pass = 0; pass < 8; pass++)
                                        {
                                            var improved = false;
                                            for (var j = 0; j < bestQ.Length; j++)
                                            foreach (var step in new[] { 2.0, 4.0, 8.0, 16.0 })
                                            foreach (var sign in new[] { -1.0, 1.0 })
                                            {
                                                var q = bestQ.ToArray(); q[j] += sign * step;
                                                if (!Motus.Construction.BambooGripKinematics.WithinLimits(q)) continue;
                                                if (p.ContactsNow(q, key.GR, key.GL, key.Hold, key.LOn, key.ROn).Count != 0) continue;
                                                var sMPa = StressAt1Place(q, key.Hold);
                                                if (sMPa + 1e-6 < bestS) { bestS = sMPa; bestQ = q; improved = true; }
                                            }
                                            if (!improved) break;
                                        }
                                        var free0 = Motus.Construction.BambooGripKinematics.Free(rk, key.BaseWorld, key.Q);
                                        var holdTarget = new Motus.Construction.BambooGripKinematics.GripTarget(free0[3], free0[7], free0[11], free0[2], free0[6], free0[10], "p");
                                        var needHold = key.Hold == 1 && (key.Label.Contains("Place", StringComparison.Ordinal) || key.Label.Contains("Grasp", StringComparison.Ordinal)
                                            || key.Label.Contains("pull out", StringComparison.Ordinal) || key.Label.Contains("Close", StringComparison.Ordinal));
                                        if (needHold)
                                        {
                                            var reIk = Motus.Construction.BambooGripKinematics.SolveGrip(rk, key.BaseWorld, holdTarget, new[] { bestQ, key.Q }, 16)
                                                .Where(q => p.ContactsNow(q, key.GR, key.GL, key.Hold, key.LOn, key.ROn).Count == 0)
                                                .Select(q => (q, s: StressAt1Place(q, key.Hold)))
                                                .OrderBy(x => x.s).FirstOrDefault();
                                            if (reIk.q is not null) { bestQ = reIk.q; bestS = reIk.s; }
                                            else { bestQ = key.Q.ToArray(); bestS = startS; }
                                        }
                                        var free1 = Motus.Construction.BambooGripKinematics.Free(rk, key.BaseWorld, bestQ);
                                        var resid = Motus.Construction.BambooGripKinematics.Residual(free1, holdTarget);
                                        if (needHold && (resid.PosM > Motus.Construction.BambooGripKinematics.GripPosTolM || resid.AxisDeg > Motus.Construction.BambooGripKinematics.GripAxisTolDeg))
                                        { bestQ = key.Q.ToArray(); bestS = startS; resid = (0, 0); }
                                        _out.WriteLine($"T1M-009 AT1 place repair k{i} {key.Label}: start={startS:F3} best={bestS:F3} hold={needHold} pos={resid.PosM * 1000:F3} mm axis={resid.AxisDeg:F3} deg");
                                    }
                                }
                                p.RollbackDeep(afterCompactAt1);
                                var nPlaceIk = 0; var nPlaceUnder = 0; var bestPlaceS = double.PositiveInfinity;
                                var rootAt1P = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                                foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(t1.Length))
                                {
                                    var target = new Motus.Construction.BambooGripKinematics.GripTarget(
                                        t1.Place.X + o * t1.Place.Axis.X, t1.Place.Y + o * t1.Place.Axis.Y, t1.Place.Z + o * t1.Place.Axis.Z,
                                        t1.Place.Axis.X, t1.Place.Axis.Y, t1.Place.Axis.Z, "p");
                                    foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(rootAt1P, p.ClampWorld, target, new[] { p.JointsNow }, 16))
                                    {
                                        nPlaceIk++;
                                        if (p.ContactsNow(q, BambooTrussLayout.JawClosedMm, p.GLNow, 1, p.LOn, p.ROn).Count != 0) continue;
                                        var aS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 0).ReferenceFrame;
                                        var bS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 1).ReferenceFrame;
                                        double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                                        var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                                        var comS = Motus.Construction.BambooGripKinematics.UniformCom(rootAt1P, q);
                                        var jawS = Motus.Construction.BambooGripKinematics.Free(rootAt1P, p.ClampWorld, q);
                                        var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z), new("body", limits.MassPerMetre * t1.Length, jawS[3], jawS[7], jawS[11]) };
                                        var referenceS = frame.EvaluateMember(frame.SelfWeight!, "AT1", tS).ReferenceFrame;
                                        var mountS = new RobotAttachment("AT1", tS, Motus.Construction.BambooGripKinematics.Mul(
                                            Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                                        var sMPa = StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                                        if (sMPa < bestPlaceS) bestPlaceS = sMPa;
                                        if (sMPa <= 50) nPlaceUnder++;
                                    }
                                }
                                _out.WriteLine($"T1M-009 AT1 l=0.09 held place IK: sol={nPlaceIk} under50={nPlaceUnder} best={(double.IsFinite(bestPlaceS) ? bestPlaceS.ToString("F3") : "n/a")}");
                                if (at1Place)
                                {
                                    p.RollbackDeep(afterCompactAt1);
                                    Assert.True(p.BuildMember(t1), p.Error);
                                    var placeKey = p.Keys.Last(k => k.Label.Contains("PTP Place", StringComparison.Ordinal) && k.Hold == 1);
                                    var freeP = Motus.Construction.BambooGripKinematics.Free(
                                        placeKey.Base == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R,
                                        placeKey.BaseWorld!, placeKey.Q);
                                    var placeTarget = new Motus.Construction.BambooGripKinematics.GripTarget(freeP[3], freeP[7], freeP[11], freeP[2], freeP[6], freeP[10], "p");
                                    p.RollbackDeep(afterCompactAt1);
                                    var oldSeed = Motus.Construction.BambooGripKinematics.SeedScale;
                                    Motus.Construction.BambooGripKinematics.SeedScale = 4;
                                    var nDense = 0; var nDenseUnder = 0; var bestDense = double.PositiveInfinity;
                                    foreach (var axisSign in new[] { 1, -1 })
                                    foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(rootAt1P, p.ClampWorld, placeTarget, new[] { p.JointsNow, placeKey.Q }, 48, axisSign: axisSign))
                                    {
                                        nDense++;
                                        if (p.ContactsNow(q, BambooTrussLayout.JawClosedMm, p.GLNow, 1, p.LOn, p.ROn).Count != 0) continue;
                                        var aS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 0).ReferenceFrame;
                                        var bS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 1).ReferenceFrame;
                                        double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                                        var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                                        var comS = Motus.Construction.BambooGripKinematics.UniformCom(rootAt1P, q);
                                        var jawS = Motus.Construction.BambooGripKinematics.Free(rootAt1P, p.ClampWorld, q);
                                        var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z), new("body", limits.MassPerMetre * t1.Length, jawS[3], jawS[7], jawS[11]) };
                                        var referenceS = frame.EvaluateMember(frame.SelfWeight!, "AT1", tS).ReferenceFrame;
                                        var mountS = new RobotAttachment("AT1", tS, Motus.Construction.BambooGripKinematics.Mul(
                                            Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                                        var sMPa = StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                                        if (sMPa < bestDense) bestDense = sMPa;
                                        if (sMPa <= 50) nDenseUnder++;
                                    }
                                    Motus.Construction.BambooGripKinematics.SeedScale = oldSeed;
                                    _out.WriteLine($"T1M-009 AT1 l=0.09 dense place IK: sol={nDense} under50={nDenseUnder} best={(double.IsFinite(bestDense) ? bestDense.ToString("F3") : "n/a")}");
                                }
                                p.RollbackDeep(afterPark);
                                Assert.True(p.WalkStep("AT1", -0.02, null, "AT1", 0.09, null, "probe-at1-l009-again"), p.Error);
                                Assert.True(p.ProbeMove(qL9, p.GRNow, p.GLNow), p.Error);
                                var afterCompactL9 = p.SaveDeep();
                                var oldGraspN = BambooTrussPlanner.GraspSolutionsPerOffset;
                                BambooTrussPlanner.GraspSolutionsPerOffset = 8;
                                foreach (var rWalk in new[] { -0.02, -0.08, -0.06, -0.04 })
                                foreach (var lLand in new[] { 0.09, 0.06, 0.03, 0.0, -0.03, -0.06, -0.09 })
                                {
                                    p.RollbackDeep(afterCompactL9);
                                    var beforeWalkL9 = p.Keys.Count;
                                    var walkedL9 = p.WalkStep("T1M", rWalk, null, "T1M", lLand, null, $"probe-at1-l009-t1m-{rWalk}-{lLand}");
                                    _out.WriteLine($"T1M-009 AT1 l=0.09 → T1M r={rWalk:F2} l={lLand:F2}: {walkedL9} {p.Error} clamp={p.ClampOn}");
                                    if (!walkedL9) continue;
                                    ScanKeys($"T1M-009-l009-walk-{rWalk:F2}-{lLand:F2}", beforeWalkL9, park, frame);
                                    var rootP = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                                    var nParkIk = 0; var nParkClear = 0;
                                    foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(park.Length))
                                    foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(rootP, p.ClampWorld,
                                        Motus.Construction.BambooGripKinematics.OnStrut(park.Place, o, "park"), new[] { p.JointsNow }, 16))
                                    {
                                        nParkIk++;
                                        if (p.ContactsNow(q, BambooTrussLayout.JawOpenMm, p.GLNow, 0, p.LOn, p.ROn).Count == 0) nParkClear++;
                                    }
                                    _out.WriteLine($"T1M-009 park grasp r={rWalk:F2} l={lLand:F2}: ik={nParkIk} clear={nParkClear}");
                                    if (nParkClear > 0)
                                    {
                                        var afterLandGrasp = p.SaveDeep();
                                        foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(park.Length))
                                        foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(rootP, p.ClampWorld,
                                            Motus.Construction.BambooGripKinematics.OnStrut(park.Place, o, "park"), new[] { p.JointsNow }, 16))
                                        {
                                            if (p.ContactsNow(q, BambooTrussLayout.JawOpenMm, p.GLNow, 0, p.LOn, p.ROn).Count != 0) continue;
                                            var reached = p.ProbeMove(q, BambooTrussLayout.JawOpenMm, p.GLNow);
                                            _out.WriteLine($"T1M-009 probe park grasp r={rWalk:F2} l={lLand:F2} o={o:F3}: {reached} {p.Error}");
                                            if (reached)
                                            {
                                                var sameBase = p.ClampWorld.Zip(p.BaseWorldNow, (a, b) => Math.Abs(a - b)).Max() < 1e-9;
                                                var nClamp = Motus.Construction.BambooGripKinematics.SolveGrip(rootP, p.ClampWorld,
                                                    Motus.Construction.BambooGripKinematics.OnStrut(park.Place, 0, Motus.Construction.BambooIcdCell.Strut), new[] { p.JointsNow }, 32).Count;
                                                var nBase = Motus.Construction.BambooGripKinematics.SolveGrip(rootP, p.BaseWorldNow,
                                                    Motus.Construction.BambooGripKinematics.OnStrut(park.Place, 0, Motus.Construction.BambooIcdCell.Strut), new[] { p.JointsNow }, 32).Count;
                                                _out.WriteLine($"T1M-009 after probe: base={p.BaseGripper} clamp={p.ClampOn} sameBase={sameBase} ikClamp={nClamp} ikBase={nBase} q={string.Join(",", p.JointsNow.Select(x => x.ToString("F1")))}");
                                                goto PlaceAfterProbe;
                                            }
                                            p.RollbackDeep(afterLandGrasp);
                                        }
                                        PlaceAfterProbe:;
                                    }
                                    var beforePlaceL9 = p.Keys.Count;
                                    var placedL9 = p.BuildMember(t1);
                                    _out.WriteLine($"T1M-009 AT1 l=0.09 place T1T2 r={rWalk:F2} l={lLand:F2}: {placedL9} {p.Error}");
                                    foreach (var line in p.Diag.TakeLast(4)) _out.WriteLine($"  diag {line}");
                                    if (placedL9) ScanKeys($"T1M-009-l009-place-{rWalk:F2}-{lLand:F2}", beforePlaceL9, t1, frame);
                                    if (!placedL9 && rWalk == -0.02 && lLand == 0.09)
                                    {
                                        var landPull = p.SaveDeep();
                                        var rootPull = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                                        var pd = BambooTrussLayout.RelayDir("T1T2>A/z+");
                                        var nGrasp = 0; var nPull = 0;
                                        foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(park.Length))
                                        foreach (var qG in Motus.Construction.BambooGripKinematics.SolveGrip(rootPull, p.ClampWorld,
                                            Motus.Construction.BambooGripKinematics.OnStrut(park.Place, o, "park"), new[] { p.JointsNow }, 16))
                                        {
                                            p.RollbackDeep(landPull);
                                            if (p.ContactsNow(qG, BambooTrussLayout.JawOpenMm, p.GLNow, 0, p.LOn, p.ROn).Count != 0) continue;
                                            if (!p.ProbeMove(qG, BambooTrussLayout.JawOpenMm, p.GLNow)) continue;
                                            if (!p.ProbeMove(qG, BambooTrussLayout.JawClosedMm, p.GLNow))
                                            { _out.WriteLine($"T1M-009 pull diag o={o:F3}: close fail"); continue; }
                                            nGrasp++;
                                            var pick = Motus.Construction.BambooGripKinematics.OnStrut(park.Place, o, "park");
                                            foreach (var distM in new[] { 0.01, 0.02, 0.03 })
                                            {
                                                var pt = pick.Offset(distM * pd.X, distM * pd.Y, distM * pd.Z);
                                                var qo = Motus.Construction.BambooGripKinematics.SolveGrip(rootPull, p.ClampWorld, pt, new[] { p.JointsNow }, 8)
                                                    .OrderBy(x => Motus.Construction.BambooGripKinematics.JointDist(x, p.JointsNow)).FirstOrDefault();
                                                var jd = qo is null ? double.PositiveInfinity : Motus.Construction.BambooGripKinematics.JointDist(qo, p.JointsNow);
                                                var pulledOk = qo is not null && jd < 30 && p.ProbeMove(qo, BambooTrussLayout.JawClosedMm, p.GLNow);
                                                if (pulledOk) nPull++;
                                                _out.WriteLine($"T1M-009 pull diag o={o:F3} d={distM:F2}: ik={(qo is null ? 0 : 1)} jd={(double.IsFinite(jd) ? jd.ToString("F1") : "n/a")} moved={pulledOk}");
                                                p.RollbackDeep(landPull);
                                                if (!p.ProbeMove(qG, BambooTrussLayout.JawOpenMm, p.GLNow) || !p.ProbeMove(qG, BambooTrussLayout.JawClosedMm, p.GLNow))
                                                { _out.WriteLine($"T1M-009 pull diag o={o:F3}: regrasp fail"); break; }
                                            }
                                        }
                                        _out.WriteLine($"T1M-009 pull diag: grasps={nGrasp} pulls={nPull}");
                                        p.RollbackDeep(landPull);
                                    }
                                }
                                BambooTrussPlanner.GraspSolutionsPerOffset = oldGraspN;
                            }
                            else _out.WriteLine($"T1M-009 AT1 l=0.09 compact move fail {p.Error}");
                        }
                        else _out.WriteLine($"T1M-009 AT1 l=0.09 walk fail {p.Error}");
                        foreach (var lAt1 in new[] { 0.03, 0.06 })
                        {
                            p.RollbackDeep(afterPark);
                            var walkedAt1M = p.WalkStep("AT1", -0.02, null, "AT1", lAt1, null, $"probe-at1-l{lAt1:F2}");
                            _out.WriteLine($"T1M-009 AT1 l={lAt1:F2} walk: {walkedAt1M} {p.Error} clamp={p.ClampOn}");
                            if (!walkedAt1M) continue;
                            var afterAt1M = p.SaveDeep();
                            foreach (var rWalkM in new[] { -0.08, -0.02 })
                            {
                                p.RollbackDeep(afterAt1M);
                                var beforeWalkM = p.Keys.Count;
                                var walkedM = p.WalkStep("T1M", rWalkM, null, "T1M", 0.09, null, $"probe-at1-l{lAt1:F2}-t1m-{rWalkM}");
                                _out.WriteLine($"T1M-009 AT1 l={lAt1:F2} → T1M r={rWalkM:F2} l=0.09: {walkedM} {p.Error} clamp={p.ClampOn}");
                                if (!walkedM) continue;
                                ScanKeys($"T1M-009-l{lAt1:F2}-walk-{rWalkM:F2}", beforeWalkM, park, frame);
                                var beforePlaceM = p.Keys.Count;
                                var placedM = p.BuildMember(t1);
                                _out.WriteLine($"T1M-009 AT1 l={lAt1:F2} place T1T2 r={rWalkM:F2}: {placedM} {p.Error}");
                                if (placedM) ScanKeys($"T1M-009-l{lAt1:F2}-place-{rWalkM:F2}", beforePlaceM, t1, frame);
                            }
                        }
                        p.RollbackDeep(at1AfterPark);
                        var at1RootC = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                        double StressAt1C(double[] q)
                        {
                            var aS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 0).ReferenceFrame;
                            var bS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 1).ReferenceFrame;
                            double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                            var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                            var comS = Motus.Construction.BambooGripKinematics.UniformCom(at1RootC, q);
                            var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z) };
                            var referenceS = frame.EvaluateMember(frame.SelfWeight!, "AT1", tS).ReferenceFrame;
                            var mountS = new RobotAttachment("AT1", tS, Motus.Construction.BambooGripKinematics.Mul(
                                Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                            return StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                        }
                        var compactParkQ = p.JointsNow.ToArray(); var compactParkS = StressAt1C(compactParkQ);
                        for (var pass = 0; pass < 8; pass++)
                        {
                            var improved = false;
                            for (var j = 0; j < compactParkQ.Length; j++)
                            foreach (var step in new[] { 2.0, 4.0, 8.0, 16.0 })
                            foreach (var sign in new[] { -1.0, 1.0 })
                            {
                                var q = compactParkQ.ToArray(); q[j] += sign * step;
                                if (!Motus.Construction.BambooGripKinematics.WithinLimits(q)) continue;
                                if (p.ContactsNow(q, p.GRNow, p.GLNow, 0, p.LOn, p.ROn).Count != 0) continue;
                                var sMPa = StressAt1C(q);
                                if (sMPa + 1e-6 < compactParkS) { compactParkS = sMPa; compactParkQ = q; improved = true; }
                            }
                            if (!improved) break;
                        }
                        _out.WriteLine($"T1M-009 AT1 compact after park: start={StressAt1C(p.JointsNow):F3} best={compactParkS:F3}");
                        if (p.ProbeMove(compactParkQ, p.GRNow, p.GLNow))
                        {
                            var t1mDef = BambooTrussLayout.Members.First(m => m.Id == "T1M");
                            var bestT1mOff = -0.08; var bestT1mGraspS = double.PositiveInfinity; var nT1mUnder = 0;
                            foreach (var rOff in new[] { -0.09, -0.08, -0.06, -0.04, -0.02, 0.0, 0.02, 0.04, 0.06, 0.08, 0.09 })
                            {
                                var target = Motus.Construction.BambooGripKinematics.OnStrut(t1mDef.Place, rOff, "placed-T1M");
                                var nT1mSol = 0; var nT1mClear = 0; var bestT1mOffS = double.PositiveInfinity;
                                foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(at1RootC, p.ClampWorld, target, new[] { p.JointsNow }, 32))
                                {
                                    nT1mSol++;
                                    if (p.ContactsNow(q, BambooTrussLayout.JawClosedMm, p.GLNow, 0, p.LOn, "placed-T1M").Count != 0) continue;
                                    nT1mClear++;
                                    var sMPa = StressAt1C(q);
                                    if (sMPa < bestT1mOffS) bestT1mOffS = sMPa;
                                    if (sMPa < bestT1mGraspS) { bestT1mGraspS = sMPa; bestT1mOff = rOff; }
                                    if (sMPa <= 50) nT1mUnder++;
                                }
                                _out.WriteLine($"T1M-009 compact AT1 R-grasp T1M r={rOff:F2}: sol={nT1mSol} clear={nT1mClear} best={(double.IsFinite(bestT1mOffS) ? bestT1mOffS.ToString("F3") : "n/a")}");
                            }
                            _out.WriteLine($"T1M-009 compact AT1 R-grasp T1M best r={bestT1mOff:F2} stress={(double.IsFinite(bestT1mGraspS) ? bestT1mGraspS.ToString("F3") : "n/a")} under50={nT1mUnder}");
                            var beforeWalkC = p.Keys.Count;
                            var walkedC = p.WalkStep("T1M", bestT1mOff, null, "T1M", 0.09, null, "probe-compact-at1-t1m-009");
                            _out.WriteLine($"T1M-009 compact AT1→T1M: {walkedC} {p.Error} clamp={p.ClampOn}");
                            if (walkedC)
                            {
                                ScanKeys("T1M-009-compact-walk", beforeWalkC, park, frame);
                                var beforePlaceC = p.Keys.Count;
                                var placedC = p.BuildMember(t1);
                                _out.WriteLine($"T1M-009 compact place T1T2: {placedC} {p.Error}");
                                if (placedC)
                                {
                                    ScanKeys("T1M-009-compact-place", beforePlaceC, t1, frame);
                                    var keysCompactPlace = p.Keys.ToList();
                                    for (var i = beforePlaceC; i < keysCompactPlace.Count; i++)
                                    {
                                        var key = keysCompactPlace[i];
                                        var onK = key.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true ? key.BaseOn[7..] : key.BaseOn;
                                        if (onK != "T1M" || key.BaseWorld is null) continue;
                                        var aa = frame.EvaluateMember(frame.SelfWeight!, onK, 0).ReferenceFrame;
                                        var bb = frame.EvaluateMember(frame.SelfWeight!, onK, 1).ReferenceFrame;
                                        double ddx = bb[3] - aa[3], ddy = bb[7] - aa[7], ddz = bb[11] - aa[11];
                                        var tk = Math.Clamp(((key.BaseWorld[3] - aa[3]) * ddx + (key.BaseWorld[7] - aa[7]) * ddy + (key.BaseWorld[11] - aa[11]) * ddz) / (ddx * ddx + ddy * ddy + ddz * ddz), 0, 1);
                                        var rk = key.Base == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                                        double StressCompactPlace(double[] q, int hold)
                                        {
                                            var com = Motus.Construction.BambooGripKinematics.UniformCom(rk, q);
                                            var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z) };
                                            if (hold == 1 && key.PayloadInRight is { } held)
                                            {
                                                var jaw = Motus.Construction.BambooGripKinematics.Grippers(rk, Motus.Construction.BambooGripKinematics.Identity(), q).R;
                                                var center = Motus.Construction.BambooGripKinematics.Pos(Motus.Construction.BambooGripKinematics.Mul(jaw, Motus.Geometry.Transforms.FromFrame(held)));
                                                masses.Add(new("body", limits.MassPerMetre * t1.Length, center.X, center.Y, center.Z));
                                            }
                                            var referenceK = frame.EvaluateMember(frame.SelfWeight!, onK, tk).ReferenceFrame;
                                            var mountK = new RobotAttachment(onK, tk, Motus.Construction.BambooGripKinematics.Mul(
                                                Motus.Construction.BambooGripKinematics.Inv(referenceK), key.BaseWorld));
                                            return StructureMountedRobot.Evaluate(frame, body, masses, Array.Empty<double>(), mountK).Solution!.MaxStressPa / 1e6;
                                        }
                                        var startS = StressCompactPlace(key.Q, key.Hold);
                                        if (startS <= 50) continue;
                                        var bestQ = key.Q.ToArray(); var bestS = startS;
                                        for (var pass = 0; pass < 8; pass++)
                                        {
                                            var improved = false;
                                            for (var j = 0; j < bestQ.Length; j++)
                                            foreach (var step in new[] { 1.0, 2.0, 4.0, 8.0 })
                                            foreach (var sign in new[] { -1.0, 1.0 })
                                            {
                                                var q = bestQ.ToArray(); q[j] += sign * step;
                                                if (!Motus.Construction.BambooGripKinematics.WithinLimits(q)) continue;
                                                if (p.ContactsNow(q, key.GR, key.GL, key.Hold, key.LOn, key.ROn).Count != 0) continue;
                                                var sMPa = StressCompactPlace(q, key.Hold);
                                                if (sMPa + 1e-6 < bestS) { bestS = sMPa; bestQ = q; improved = true; }
                                            }
                                            if (!improved) break;
                                        }
                                        var free0 = Motus.Construction.BambooGripKinematics.Free(rk, key.BaseWorld, key.Q);
                                        var holdTarget = new Motus.Construction.BambooGripKinematics.GripTarget(free0[3], free0[7], free0[11], free0[2], free0[6], free0[10], "p");
                                        var reIk = Motus.Construction.BambooGripKinematics.SolveGrip(rk, key.BaseWorld, holdTarget, new[] { bestQ, key.Q }, 8)
                                            .Where(q => p.ContactsNow(q, key.GR, key.GL, key.Hold, key.LOn, key.ROn).Count == 0)
                                            .Select(q => (q, s: StressCompactPlace(q, key.Hold)))
                                            .OrderBy(x => x.s).FirstOrDefault();
                                        if (reIk.q is not null) { bestQ = reIk.q; bestS = reIk.s; }
                                        else { bestQ = key.Q.ToArray(); bestS = startS; }
                                        var free1 = Motus.Construction.BambooGripKinematics.Free(rk, key.BaseWorld, bestQ);
                                        var resid = Motus.Construction.BambooGripKinematics.Residual(free1, holdTarget);
                                        if (resid.PosM > Motus.Construction.BambooGripKinematics.GripPosTolM || resid.AxisDeg > Motus.Construction.BambooGripKinematics.GripAxisTolDeg)
                                        { bestQ = key.Q.ToArray(); bestS = startS; resid = (0, 0); }
                                        _out.WriteLine($"T1M-009 compact place repair k{i} {key.Label}: start={startS:F3} best={bestS:F3} pos={resid.PosM * 1000:F3} mm axis={resid.AxisDeg:F3} deg");
                                    }
                                }
                            }
                        }
                        else _out.WriteLine($"T1M-009 AT1 compact move fail {p.Error}");
                    }
                }
                p.RollbackDeep(snapRelay);
            }
            foreach (var lOff in new[] { -0.09, -0.06, -0.03, 0.0, 0.03, 0.06, 0.09 })
            foreach (var rOff in new[] { -0.08, -0.04, -0.02, 0.0, 0.04 })
            {
                var snapOff = p.SaveDeep();
                if (!p.WalkStep("AT1", rOff, null, "T1M", lOff, null, $"probe-t1m-{rOff}-{lOff}")
                    && !p.WalkStep("T1M", rOff, null, "T1M", lOff, null, $"probe-t1m-self-{rOff}-{lOff}"))
                { _out.WriteLine($"T1M offset r={rOff:F2} l={lOff:F2}: walk fail {p.Error}"); p.RollbackDeep(snapOff); continue; }
                SweepMember($"T1M-{lOff:F2}", t1);
                SweepMember($"T1M-{lOff:F2}", md);
                SweepOtherBase("T1M", t1);
                SweepOtherBase("T1M", md);
                {
                    var t1mRoot = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                    double[]? bestStockQ = null; var bestStockS = double.PositiveInfinity;
                    Motus.Construction.BambooGripKinematics.GripTarget? bestStockT = null;
                    foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(t1.Length))
                    {
                        var target = Motus.Construction.BambooGripKinematics.OnStrut(t1.Store, o, "s");
                        foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(t1mRoot, p.ClampWorld, target, new[] { p.JointsNow }, 16))
                        {
                            var jaw = Motus.Construction.BambooGripKinematics.Free(t1mRoot, p.ClampWorld, q);
                            var aS = frame.EvaluateMember(frame.SelfWeight!, "T1M", 0).ReferenceFrame;
                            var bS = frame.EvaluateMember(frame.SelfWeight!, "T1M", 1).ReferenceFrame;
                            double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                            var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                            var comS = Motus.Construction.BambooGripKinematics.UniformCom(t1mRoot, q);
                            var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z), new("body", limits.MassPerMetre * t1.Length, jaw[3], jaw[7], jaw[11]) };
                            var referenceS = frame.EvaluateMember(frame.SelfWeight!, "T1M", tS).ReferenceFrame;
                            var mountS = new RobotAttachment("T1M", tS, Motus.Construction.BambooGripKinematics.Mul(
                                Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                            var sMPa = StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                            if (sMPa < bestStockS) { bestStockS = sMPa; bestStockQ = q; bestStockT = target; }
                        }
                    }
                    var repaired = bestStockQ?.ToArray(); var repairedS = bestStockS; var under = 0; var tried = 0; var underGrasp = 0;
                    if (repaired is not null && bestStockT is { } stockT)
                    {
                        for (var pass = 0; pass < 10; pass++)
                        {
                            var improved = false;
                            for (var j = 0; j < repaired.Length; j++)
                            foreach (var step in new[] { 1.0, 2.0, 4.0, 8.0 })
                            foreach (var sign in new[] { -1.0, 1.0 })
                            {
                                var q = repaired.ToArray(); q[j] += sign * step;
                                if (!Motus.Construction.BambooGripKinematics.WithinLimits(q)) continue;
                                tried++;
                                if (p.ContactsNow(q, BambooTrussLayout.JawOpenMm, p.GLNow, 0, p.LOn, p.ROn).Count != 0) continue;
                                var jaw = Motus.Construction.BambooGripKinematics.Free(t1mRoot, p.ClampWorld, q);
                                var aS = frame.EvaluateMember(frame.SelfWeight!, "T1M", 0).ReferenceFrame;
                                var bS = frame.EvaluateMember(frame.SelfWeight!, "T1M", 1).ReferenceFrame;
                                double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                                var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                                var comS = Motus.Construction.BambooGripKinematics.UniformCom(t1mRoot, q);
                                var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z), new("body", limits.MassPerMetre * t1.Length, jaw[3], jaw[7], jaw[11]) };
                                var referenceS = frame.EvaluateMember(frame.SelfWeight!, "T1M", tS).ReferenceFrame;
                                var mountS = new RobotAttachment("T1M", tS, Motus.Construction.BambooGripKinematics.Mul(
                                    Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                                var sMPa = StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                                var (posM, axisDeg) = Motus.Construction.BambooGripKinematics.GripResidual(t1mRoot, p.ClampWorld, stockT, q);
                                if (sMPa <= 50) under++;
                                if (sMPa <= 50 && posM <= Motus.Construction.BambooGripKinematics.GripPosTolM && axisDeg <= Motus.Construction.BambooGripKinematics.GripAxisTolDeg) underGrasp++;
                                if (sMPa + 1e-6 < repairedS && Motus.Construction.BambooGripKinematics.JointDist(q, bestStockQ!) < 25)
                                { repairedS = sMPa; repaired = q; improved = true; }
                            }
                            if (!improved) break;
                        }
                    }
                    var endRes = repaired is null || bestStockT is null ? (PosM: double.NaN, AxisDeg: double.NaN) : Motus.Construction.BambooGripKinematics.GripResidual(t1mRoot, p.ClampWorld, bestStockT.Value, repaired);
                    _out.WriteLine($"T1M T1T2 stock repair: start={bestStockS:F3} best={repairedS:F3} under50={under} underGrasp={underGrasp} tried={tried} residual={endRes.PosM * 1000:F2} mm / {endRes.AxisDeg:F2} deg");
                }
                var beforeOff = p.Keys.Count;
                var builtOff = p.BuildMember(t1);
                _out.WriteLine($"T1M offset r={rOff:F2} l={lOff:F2}: T1T2 {builtOff} {p.Error}");
                if (builtOff) ScanKeys($"T1Moff-{rOff:F2}-{lOff:F2}", beforeOff, t1, frame);
                p.RollbackDeep(snapOff);
            }
            p.RollbackDeep(prefix);
            Assert.True(p.WalkStep("AT1", -0.08, null, "AT1", 0.0, null, "probe-at1-compact"));
            var at1Q = p.JointsNow.ToArray();
            var at1Root2 = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
            double StressAt1(double[] q)
            {
                var aS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 0).ReferenceFrame;
                var bS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 1).ReferenceFrame;
                double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                var comS = Motus.Construction.BambooGripKinematics.UniformCom(at1Root2, q);
                var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z) };
                var referenceS = frame.EvaluateMember(frame.SelfWeight!, "AT1", tS).ReferenceFrame;
                var mountS = new RobotAttachment("AT1", tS, Motus.Construction.BambooGripKinematics.Mul(
                    Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                return StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
            }
            var compactAt1 = at1Q.ToArray(); var compactAt1S = StressAt1(at1Q);
            for (var pass = 0; pass < 8; pass++)
            {
                var improved = false;
                for (var j = 0; j < compactAt1.Length; j++)
                foreach (var step in new[] { 2.0, 4.0, 8.0, 16.0 })
                foreach (var sign in new[] { -1.0, 1.0 })
                {
                    var q = compactAt1.ToArray(); q[j] += sign * step;
                    if (!Motus.Construction.BambooGripKinematics.WithinLimits(q)) continue;
                    var sMPa = StressAt1(q);
                    if (sMPa + 1e-6 < compactAt1S && p.ContactsNow(q, p.GRNow, p.GLNow, 0, p.LOn, p.ROn).Count == 0)
                    { compactAt1S = sMPa; compactAt1 = q; improved = true; }
                }
                if (!improved) break;
            }
            _out.WriteLine($"AT1 compact empty: start={StressAt1(at1Q):F3} best={compactAt1S:F3} q={string.Join(",", compactAt1.Select(x => x.ToString("F1")))}");
            if (p.ProbeMove(compactAt1, p.GRNow, p.GLNow))
            {
                var beforeCompactBuild = p.Keys.Count;
                var builtCompact = p.BuildMember(t1);
                _out.WriteLine($"AT1 compact T1T2: {builtCompact} {p.Error}");
                if (builtCompact) ScanKeys("AT1compact-T1T2", beforeCompactBuild, t1, frame);
            }
            else _out.WriteLine($"AT1 compact move fail {p.Error}");
            p.RollbackDeep(prefix);
            if (p.WalkStep("AT1", -0.06, null, "AM", -0.059, null, "probe-am-t1t2"))
            {
                SweepMember("AM", t1);
                SweepMember("AM", md);
                var beforeAm = p.Keys.Count;
                var amT1 = p.BuildMember(t1);
                _out.WriteLine($"AM build T1T2: {amT1} {p.Error} stand={p.LStake}");
                if (amT1) ScanKeys("AM-T1T2", beforeAm, t1, frame);
            }
            else _out.WriteLine($"AM walk for T1T2 fail {p.Error}");
            p.RollbackDeep(prefix);
            if (p.WalkStep("AT1", -0.08, null, "AT1", 0.0, null, "probe-at1-park-t1t2"))
            {
                foreach (var relay in new[] { "T1T2>A/z+", "T1T2>M/z+", "T1T2>T1/z+", "T1T2>A/z-", "T1T2>A/90", "T1T2>A/270" })
                {
                    var snapPark = p.SaveDeep();
                    var park = BambooTrussLayout.Def(relay);
                    if (park is null) { _out.WriteLine($"AT1 park {relay}: unknown"); continue; }
                    var beforeParkAt1 = p.Keys.Count;
                    var parkedAt1 = p.BuildMember(park);
                    _out.WriteLine($"AT1 park {relay}: {parkedAt1} {p.Error} stand={p.LStake}");
                    foreach (var line in p.Diag.TakeLast(8)) _out.WriteLine($"  diag {line}");
                    if (parkedAt1)
                    {
                        ScanKeys($"AT1-{relay}", beforeParkAt1, park, frame);
                        var toT1M = p.WalkStep("AT1", -0.02, null, "T1M", -0.09, null, "probe-at1-parked-t1m");
                        _out.WriteLine($"  then T1M walk: {toT1M} {p.Error} stand={p.LStake}");
                        if (toT1M)
                        {
                            var beforePlace = p.Keys.Count;
                            var place = p.BuildMember(t1);
                            _out.WriteLine($"  then T1T2 place from T1M: {place} {p.Error}");
                            if (place) ScanKeys("AT1park-T1M-place", beforePlace, t1, frame);
                        }
                    }
                    p.RollbackDeep(snapPark);
                }
            }
            p.RollbackDeep(prefix);
            foreach (var relay in new[] { "MD>A/z+", "MD>M/z+", "MD>T1/z+", "MD>D/z+", "MD>D/90", "MD>M/90", "MD>M/270", "MD>A/z-", "MD>M/z-", "MD>A/90", "MD>T1/90", "T1T2>A/z+", "T1T2>T1/z+", "T1T2>D/z+", "T1T2>M/90" })
            {
                var snap = p.SaveDeep();
                var park = BambooTrussLayout.Def(relay);
                if (park is null) { _out.WriteLine($"prefix park {relay}: unknown"); continue; }
                var beforePark = p.Keys.Count;
                var parked = p.BuildMember(park);
                _out.WriteLine($"prefix park {relay}: {parked} {p.Error} stand={p.LStake} clamp={p.ClampOn}");
                foreach (var line in p.Diag.TakeLast(6)) _out.WriteLine($"  diag {line}");
                if (parked)
                {
                    ScanKeys($"prefix-{relay}", beforePark, park, frame);
                    var memberId = BambooTrussLayout.RelayMember(relay);
                    var afterPark = p.SaveDeep();
                    if (relay == "MD>M/z+")
                    {
                        var toAt1First = p.WalkStep("AT1", -0.08, null, "AT1", 0.0, null, "probe-park-then-at1");
                        _out.WriteLine($"  compact-walk AT1 first: {toAt1First} {p.Error} clamp={p.ClampOn}");
                        if (toAt1First)
                        {
                            ScanKeys("park-MD-at1-walk", beforePark, park, frame);
                            var compactWalk = p.JointsNow.ToArray();
                            var compactWalkS = double.PositiveInfinity;
                            // Reuse AT1 empty compact from the earlier stand search if the clamp matches.
                            if (p.ClampOn == "placed-AT1")
                            {
                                compactWalk = compactAt1;
                                compactWalkS = compactAt1S;
                            }
                            _out.WriteLine($"  compact AT1 after park walk: {compactWalkS:F3} q={string.Join(",", compactWalk.Select(x => x.ToString("F1")))}");
                            if (p.ProbeMove(compactWalk, p.GRNow, p.GLNow))
                            {
                                var freeCompact = Motus.Construction.BambooGripKinematics.Free(
                                    p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R,
                                    p.ClampWorld, compactWalk);
                                var toT1MCompact = false;
                                foreach (var rOff in new[] { -0.08, -0.04, -0.02, 0.0, 0.04 })
                                {
                                    toT1MCompact = p.WalkStep("AT1", rOff, freeCompact, "T1M", -0.09, freeCompact, $"probe-compact-at1-t1m-{rOff}");
                                    _out.WriteLine($"  compact AT1 to T1M r={rOff:F2}: {toT1MCompact} {p.Error} clamp={p.ClampOn}");
                                    if (toT1MCompact) { ScanKeys("park-MD-compact-t1m-walk", beforePark, park, frame); break; }
                                }
                            }
                        }
                        p.RollbackDeep(afterPark);
                    }
                    var toT1M = p.WalkStep("AT1", -0.02, null, "T1M", -0.09, null, "probe-prefix-park-t1m");
                    if (!toT1M) toT1M = p.WalkStep("T1M", -0.02, null, "T1M", -0.09, null, "probe-prefix-park-t1m-direct");
                    _out.WriteLine($"  then T1M walk: {toT1M} {p.Error} stand={p.LStake} clamp={p.ClampOn}");
                    if (toT1M) ScanKeys($"prefix-{relay}-t1m-walk", beforePark, park, frame);
                    if (toT1M)
                    {
                        var t1mRootP = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                        var nRe = 0; var nReUnder = 0; var bestRe = double.PositiveInfinity;
                        double[]? bestReQ = null; Motus.Construction.BambooGripKinematics.GripTarget? bestReT = null;
                        foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(park.Length))
                        {
                            var parkT = Motus.Construction.BambooGripKinematics.OnStrut(park.Place, o, "park");
                            foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(t1mRootP, p.ClampWorld, parkT, new[] { p.JointsNow }, 32))
                            {
                                nRe++;
                                var jaw = Motus.Construction.BambooGripKinematics.Free(t1mRootP, p.ClampWorld, q);
                                var aS = frame.EvaluateMember(frame.SelfWeight!, "T1M", 0).ReferenceFrame;
                                var bS = frame.EvaluateMember(frame.SelfWeight!, "T1M", 1).ReferenceFrame;
                                double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                                var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                                var comS = Motus.Construction.BambooGripKinematics.UniformCom(t1mRootP, q);
                                var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z), new("body", limits.MassPerMetre * park.Length, jaw[3], jaw[7], jaw[11]) };
                                var referenceS = frame.EvaluateMember(frame.SelfWeight!, "T1M", tS).ReferenceFrame;
                                var mountS = new RobotAttachment("T1M", tS, Motus.Construction.BambooGripKinematics.Mul(
                                    Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                                var sMPa = StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                                var clear = p.ContactsNow(q, BambooTrussLayout.JawOpenMm, p.GLNow, 0, p.LOn, p.ROn).Count == 0;
                                if (clear && sMPa < bestRe) { bestRe = sMPa; bestReQ = q; bestReT = parkT; }
                                if (clear && sMPa <= 50) nReUnder++;
                            }
                        }
                        _out.WriteLine($"  T1M regrasp {relay}: sol={nRe} under50={nReUnder} best={(double.IsFinite(bestRe) ? bestRe.ToString("F3") : "n/a")}");
                        if (bestReQ is not null && bestReT is { } reT && bestRe > 50)
                        {
                            var repaired = bestReQ.ToArray(); var repairedS = bestRe; var underGrasp = 0; var tried = 0;
                            for (var pass = 0; pass < 6; pass++)
                            {
                                var improved = false;
                                for (var j = 0; j < repaired.Length; j++)
                                foreach (var step in new[] { 4.0, 8.0, 16.0 })
                                foreach (var sign in new[] { -1.0, 1.0 })
                                {
                                    var seed = repaired.ToArray(); seed[j] += sign * step;
                                    if (!Motus.Construction.BambooGripKinematics.WithinLimits(seed)) continue;
                                    foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(t1mRootP, p.ClampWorld, reT, new[] { seed }, 4))
                                    {
                                        tried++;
                                        if (p.ContactsNow(q, BambooTrussLayout.JawOpenMm, p.GLNow, 0, p.LOn, p.ROn).Count != 0) continue;
                                        var jaw = Motus.Construction.BambooGripKinematics.Free(t1mRootP, p.ClampWorld, q);
                                        var aS = frame.EvaluateMember(frame.SelfWeight!, "T1M", 0).ReferenceFrame;
                                        var bS = frame.EvaluateMember(frame.SelfWeight!, "T1M", 1).ReferenceFrame;
                                        double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                                        var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                                        var comS = Motus.Construction.BambooGripKinematics.UniformCom(t1mRootP, q);
                                        var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z), new("body", limits.MassPerMetre * park.Length, jaw[3], jaw[7], jaw[11]) };
                                        var referenceS = frame.EvaluateMember(frame.SelfWeight!, "T1M", tS).ReferenceFrame;
                                        var mountS = new RobotAttachment("T1M", tS, Motus.Construction.BambooGripKinematics.Mul(
                                            Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                                        var sMPa = StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                                        if (sMPa <= 50) underGrasp++;
                                        if (sMPa + 1e-6 < repairedS) { repairedS = sMPa; repaired = q; improved = true; }
                                    }
                                }
                                if (!improved) break;
                            }
                            _out.WriteLine($"  T1M regrasp repair {relay}: start={bestRe:F3} best={repairedS:F3} underGrasp={underGrasp} tried={tried}");
                            if (repairedS <= 50) nReUnder++;
                        }
                        if (nReUnder > 0)
                        {
                            double[]? qUnder = null; var sUnder = double.PositiveInfinity;
                            foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(park.Length))
                            foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(t1mRootP, p.ClampWorld,
                                Motus.Construction.BambooGripKinematics.OnStrut(park.Place, o, "park"), new[] { p.JointsNow }, 16))
                            {
                                var jaw = Motus.Construction.BambooGripKinematics.Free(t1mRootP, p.ClampWorld, q);
                                var aS = frame.EvaluateMember(frame.SelfWeight!, "T1M", 0).ReferenceFrame;
                                var bS = frame.EvaluateMember(frame.SelfWeight!, "T1M", 1).ReferenceFrame;
                                double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                                var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                                var comS = Motus.Construction.BambooGripKinematics.UniformCom(t1mRootP, q);
                                var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z), new("body", limits.MassPerMetre * park.Length, jaw[3], jaw[7], jaw[11]) };
                                var referenceS = frame.EvaluateMember(frame.SelfWeight!, "T1M", tS).ReferenceFrame;
                                var mountS = new RobotAttachment("T1M", tS, Motus.Construction.BambooGripKinematics.Mul(
                                    Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                                var sMPa = StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                                if (sMPa <= 50 && sMPa < sUnder && p.ContactsNow(q, BambooTrussLayout.JawOpenMm, p.GLNow, 0, p.LOn, p.ROn).Count == 0) { sUnder = sMPa; qUnder = q; }
                            }
                            var design = BambooTrussLayout.Def(memberId)!;
                            var nPlaceFromUnder = 0; var bestPlaceFromUnder = double.PositiveInfinity;
                            if (qUnder is not null)
                            {
                                foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(design.Length))
                                {
                                    var target = new Motus.Construction.BambooGripKinematics.GripTarget(
                                        design.Place.X + o * design.Place.Axis.X, design.Place.Y + o * design.Place.Axis.Y, design.Place.Z + o * design.Place.Axis.Z,
                                        design.Place.Axis.X, design.Place.Axis.Y, design.Place.Axis.Z, "p");
                                    foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(t1mRootP, p.ClampWorld, target, new[] { qUnder }, 16))
                                    {
                                        nPlaceFromUnder++;
                                        var jaw = Motus.Construction.BambooGripKinematics.Free(t1mRootP, p.ClampWorld, q);
                                        var aS = frame.EvaluateMember(frame.SelfWeight!, "T1M", 0).ReferenceFrame;
                                        var bS = frame.EvaluateMember(frame.SelfWeight!, "T1M", 1).ReferenceFrame;
                                        double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                                        var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                                        var comS = Motus.Construction.BambooGripKinematics.UniformCom(t1mRootP, q);
                                        var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z), new("body", limits.MassPerMetre * design.Length, jaw[3], jaw[7], jaw[11]) };
                                        var referenceS = frame.EvaluateMember(frame.SelfWeight!, "T1M", tS).ReferenceFrame;
                                        var mountS = new RobotAttachment("T1M", tS, Motus.Construction.BambooGripKinematics.Mul(
                                            Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                                        var sMPa = StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                                        if (sMPa < bestPlaceFromUnder) bestPlaceFromUnder = sMPa;
                                    }
                                }
                            }
                            _out.WriteLine($"  under50 regrasp {sUnder:F3} MPa then {memberId} placeSol={nPlaceFromUnder} placeBest={(double.IsFinite(bestPlaceFromUnder) ? bestPlaceFromUnder.ToString("F3") : "n/a")}");
                            if (qUnder is not null)
                            {
                                var reachedUnder = p.ProbeMove(qUnder, BambooTrussLayout.JawOpenMm, p.GLNow);
                                var hit = p.ContactsNow(qUnder, BambooTrussLayout.JawOpenMm, p.GLNow, 0, p.LOn, p.ROn);
                                _out.WriteLine($"  probe to under50 regrasp: {reachedUnder} {p.Error} contacts={hit.Count} {BambooIcdCell.Describe(hit)}");
                            }
                        }
                        var beforePlace = p.Keys.Count;
                        var prevGraspN = BambooTrussPlanner.GraspSolutionsPerOffset;
                        BambooTrussPlanner.GraspSolutionsPerOffset = 8;
                        var place = p.BuildMember(BambooTrussLayout.Def(memberId)!);
                        BambooTrussPlanner.GraspSolutionsPerOffset = prevGraspN;
                        _out.WriteLine($"  then {memberId} place from T1M: {place} {p.Error} stand={p.LStake}");
                        foreach (var line in p.Diag.TakeLast(8)) _out.WriteLine($"    diag {line}");
                        if (place) ScanKeys($"prefix-{memberId}-place", beforePlace, BambooTrussLayout.Def(memberId)!, frame);
                    }
                    p.RollbackDeep(afterPark);
                    var toAt1 = p.WalkStep("AT1", -0.08, null, "AT1", 0.0, null, "probe-prefix-park-at1");
                    _out.WriteLine($"  then AT1 walk: {toAt1} {p.Error} stand={p.LStake} clamp={p.ClampOn}");
                    if (toAt1)
                    {
                        SweepMember($"AT1-after-{relay}", BambooTrussLayout.Def(memberId)!);
                        var beforeAt1Place = p.Keys.Count;
                        var placeAt1 = p.BuildMember(BambooTrussLayout.Def(memberId)!);
                        _out.WriteLine($"  then {memberId} place from AT1: {placeAt1} {p.Error} stand={p.LStake}");
                        foreach (var line in p.Diag.TakeLast(8)) _out.WriteLine($"    diag {line}");
                        if (placeAt1) ScanKeys($"prefix-{memberId}-at1-place", beforeAt1Place, BambooTrussLayout.Def(memberId)!, frame);
                    }
                }
                p.RollbackDeep(snap);
            }
        }
        else _out.WriteLine($"AT1 walk fail {p.Error}");
        p.RollbackDeep(prefix);
        var landPref = p.WalkStep("AT1", -0.02, compactFree, "T1M", -0.09, compactFree, "probe-compact-land");
        _out.WriteLine($"compact-pref T1M land: {landPref} {p.Error} clamp={p.ClampOn} empty={(landPref ? Stress(p.JointsNow, null).ToString("F3") : "n/a")} q={string.Join(",", p.JointsNow.Select(x => x.ToString("F1")))}");
        if (landPref) SweepFrom("compact-pref-land", p.JointsNow);
        p.RollbackDeep(prefix);
        Assert.True(compactS > 0);
    }

    [Fact]
    public void Probe_BracedPostureRepairNear50MPa()
    {
        if (Environment.GetEnvironmentVariable("MOTUS_BAMBOO_PROBE") != "1") return;
        BambooTrussMotion.UseCell(Cell);
        var p = new BambooTrussPlanner(Cell);
        Assert.True(p.Start(), p.Error);
        var runner = new BambooMoveRunner(p);
        foreach (var task in BambooTaskModel.ToCore(BambooTrussMotion.ShippedTasks()))
        {
            if (CoreTasks.ObjectOf(task) == "T1T2") break;
            Assert.True(runner.Run(task).Ok, p.Error);
        }
        var beforeT1T2 = p.SaveDeep();
        var land = BambooTrussMotion.LandStep(p, "T1T2", null);
        Assert.True(land.Ok, land.Note);
        var afterLand = p.SaveDeep();
        var landKeys = p.Keys.ToList();
        Assert.True(p.BuildMember(BambooTrussLayout.Def("T1T2")!), p.Error);
        var graph = BambooStructureGraph.FromLayout();
        var placed = new List<string> { "AT1", "T1M", "AM" };
        var limits = new BambooFrameStability.Settings
        {
            TemporarySupports = new[] { "M", "T1", "T2" }.Select(n => new BambooFrameStability.TemporaryJointSupport(n, 1e6)).ToArray()
        };
        var model = BambooFrameStability.Model(graph, placed.Select(graph.EdgeOf).ToArray(), limits);
        var (stages, before, _) = BambooFrameStability.BuildStages(placed, null, limits);
        var frame = StagedFrame.Prepare(model, stages).Stage(Math.Max(0, before));
        var body = new Motus.Geometry.TreeForwardKinematics(new Motus.Geometry.KinematicTree("body",
            new[] { new Motus.Geometry.KinematicLink("body") }, Array.Empty<Motus.Geometry.KinematicJoint>(), 0, Array.Empty<int>()));
        var keys = p.Keys.ToList();
        double worst = 0; int worstI = -1; double worstU = 0; string worstLabel = "";
        double[]? worstQ = null; string worstOn = ""; double[]? worstBase = null; string worstGrip = "L";
        double firstOver = 0; int firstI = -1; double firstU = 0; string firstLabel = "";
        double[]? firstQ = null; double[]? firstBase = null; string firstGrip = "L"; int firstHold = 0;
        string? firstLOn = null, firstROn = null; double firstGR = 40, firstGL = 24; var overCount = 0;
        for (var i = 1; i < keys.Count; i++)
        {
            var key = keys[i]; var prev = keys[i - 1];
            var on = key.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true ? key.BaseOn[7..] : key.BaseOn;
            if (on != "AT1" || key.BaseWorld is null) continue;
            for (var s = 0; s <= 8; s++)
            {
                var u = s / 8.0;
                var q = prev.Q.Select((v, j) => v + (key.Q[j] - v) * u).ToArray();
                var a = frame.EvaluateMember(frame.SelfWeight!, "AT1", 0).ReferenceFrame;
                var b = frame.EvaluateMember(frame.SelfWeight!, "AT1", 1).ReferenceFrame;
                double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
                var t = Math.Clamp(((key.BaseWorld[3] - a[3]) * dx + (key.BaseWorld[7] - a[7]) * dy + (key.BaseWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
                var root = key.Base == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                var com = Motus.Construction.BambooGripKinematics.UniformCom(root, q);
                var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z) };
                if (key.Hold == 1 && key.PayloadInRight is { } held)
                {
                    var jaw = Motus.Construction.BambooGripKinematics.Grippers(root, Motus.Construction.BambooGripKinematics.Identity(), key.Q).R;
                    var center = Motus.Construction.BambooGripKinematics.Pos(Motus.Construction.BambooGripKinematics.Mul(jaw, Motus.Geometry.Transforms.FromFrame(held)));
                    masses.Add(new LinkMass("body", limits.MassPerMetre * BambooTrussLayout.LengthOf("T1T2"), center.X, center.Y, center.Z));
                }
                var reference = frame.EvaluateMember(frame.SelfWeight!, "AT1", t).ReferenceFrame;
                var mount = new RobotAttachment("AT1", t, Motus.Construction.BambooGripKinematics.Mul(
                    Motus.Construction.BambooGripKinematics.Inv(reference), key.BaseWorld));
                var eval = StructureMountedRobot.Evaluate(frame, body, masses, Array.Empty<double>(), mount);
                var sMPa = eval.Solution!.MaxStressPa / 1e6;
                if (sMPa > worst)
                {
                    worst = sMPa; worstI = i; worstU = u; worstLabel = key.Label; worstQ = q;
                    worstOn = on; worstBase = key.BaseWorld; worstGrip = key.Base ?? "L";
                }
                if (sMPa > 50) overCount++;
                if (firstI < 0 && sMPa > 50)
                {
                    firstOver = sMPa; firstI = i; firstU = u; firstLabel = key.Label; firstQ = q;
                    firstBase = key.BaseWorld; firstGrip = key.Base ?? "L"; firstHold = key.Hold;
                    firstLOn = key.LOn; firstROn = key.ROn;
                    firstGR = prev.GR + (key.GR - prev.GR) * u; firstGL = prev.GL + (key.GL - prev.GL) * u;
                }
            }
        }
        _out.WriteLine($"braced T1T2 peak {worstLabel} k{worstI} u={worstU:F3} stress={worst:F3} MPa");
        _out.WriteLine($"braced T1T2 first-over {firstLabel} k{firstI} u={firstU:F3} hold={firstHold} stress={firstOver:F3} MPa overSamples={overCount} base={firstGrip} LOn={firstLOn} ROn={firstROn} q={string.Join(",", firstQ!.Select(x => x.ToString("F1")))}");
        Assert.NotNull(firstQ);
        double StressOf(double[] q)
        {
            var root = firstGrip == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
            var com = Motus.Construction.BambooGripKinematics.UniformCom(root, q);
            var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z) };
            var a = frame.EvaluateMember(frame.SelfWeight!, "AT1", 0).ReferenceFrame;
            var b = frame.EvaluateMember(frame.SelfWeight!, "AT1", 1).ReferenceFrame;
            double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
            var t = Math.Clamp(((firstBase![3] - a[3]) * dx + (firstBase[7] - a[7]) * dy + (firstBase[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
            var reference = frame.EvaluateMember(frame.SelfWeight!, "AT1", t).ReferenceFrame;
            var mount = new RobotAttachment("AT1", t, Motus.Construction.BambooGripKinematics.Mul(
                Motus.Construction.BambooGripKinematics.Inv(reference), firstBase));
            return StructureMountedRobot.Evaluate(frame, body, masses, Array.Empty<double>(), mount).Solution!.MaxStressPa / 1e6;
        }
        var best = firstOver; double[]? bestQ = firstQ.ToArray(); var under = 0; var tried = 0;
        var underQs = new List<(double S, double[] Q)>();
        void Consider(double[] q)
        {
            if (!Motus.Construction.BambooGripKinematics.WithinLimits(q)) return;
            tried++;
            var sMPa = StressOf(q);
            if (sMPa < best) { best = sMPa; bestQ = q; }
            if (sMPa <= 50) { under++; underQs.Add((sMPa, q)); }
        }
        foreach (var step in new[] { 0.5, 1.0, 2.0, 4.0, 8.0, 12.0, 16.0, 24.0 })
        for (var j = 0; j < firstQ.Length; j++)
        foreach (var sign in new[] { -1.0, 1.0 })
        {
            var q = firstQ.ToArray(); q[j] += sign * step; Consider(q);
        }
        var descend = bestQ!.ToArray();
        for (var pass = 0; pass < 8; pass++)
        {
            var improved = false;
            for (var j = 0; j < descend.Length; j++)
            foreach (var step in new[] { 0.25, 0.5, 1.0, 2.0, 4.0 })
            foreach (var sign in new[] { -1.0, 1.0 })
            {
                var q = descend.ToArray(); q[j] += sign * step;
                var prevBest = best; Consider(q);
                if (best + 1e-6 < prevBest) { descend = bestQ!.ToArray(); improved = true; }
            }
            if (!improved) break;
        }
        _out.WriteLine($"first-over joint repair: best={best:F3} MPa under50={under} tried={tried} q={string.Join(",", bestQ!.Select(x => x.ToString("F1")))}");
        p.RollbackDeep(afterLand);
        if (firstI < landKeys.Count && firstHold == 0)
        {
            p.ResumeAt(landKeys, Array.Empty<BambooTrussMotion.CycleBound>(), firstI,
                afterLand.Placed, "probe-repair");
            var origHits = p.ContactsNow(firstQ, firstGR, firstGL, firstHold, firstLOn, firstROn);
            _out.WriteLine($"original first-over contacts={origHits.Count}");
            var hits = p.ContactsNow(bestQ, firstGR, firstGL, firstHold, firstLOn, firstROn);
            _out.WriteLine($"best repair collision contacts={hits.Count}{(hits.Count == 0 ? "" : " " + BambooIcdCell.Describe(hits))}");
            double clearBest = double.PositiveInfinity; double[]? clearQ = null; var clearN = 0;
            foreach (var (sMPa, q) in underQs.OrderBy(x => x.S))
            {
                if (p.ContactsNow(q, firstGR, firstGL, firstHold, firstLOn, firstROn).Count != 0) continue;
                clearN++;
                if (sMPa < clearBest) { clearBest = sMPa; clearQ = q; }
            }
            _out.WriteLine($"collision-free under50={clearN} best={(clearQ is null ? "none" : clearBest.ToString("F3") + " MPa q=" + string.Join(",", clearQ.Select(x => x.ToString("F1"))))}");
        }
        else _out.WriteLine($"skip collision: firstI={firstI} landKeys={landKeys.Count} hold={firstHold}");
        var builtKeys = keys;
        var repairable = 0; var stuck = 0; var stuckNotes = new List<string>();
        for (var i = 1; i < builtKeys.Count; i++)
        {
            var key = builtKeys[i]; var prev = builtKeys[i - 1];
            var on = key.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true ? key.BaseOn[7..] : key.BaseOn;
            if (on != "AT1" || key.BaseWorld is null) continue;
            for (var s = 0; s <= 8; s++)
            {
                var u = s / 8.0;
                var q0 = prev.Q.Select((v, j) => v + (key.Q[j] - v) * u).ToArray();
                double SampleStress(double[] q)
                {
                    var a = frame.EvaluateMember(frame.SelfWeight!, "AT1", 0).ReferenceFrame;
                    var b = frame.EvaluateMember(frame.SelfWeight!, "AT1", 1).ReferenceFrame;
                    double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
                    var t = Math.Clamp(((key.BaseWorld[3] - a[3]) * dx + (key.BaseWorld[7] - a[7]) * dy + (key.BaseWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
                    var root = key.Base == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                    var com = Motus.Construction.BambooGripKinematics.UniformCom(root, q);
                    var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z) };
                    if (key.Hold == 1 && key.PayloadInRight is { } held)
                    {
                        var jaw = Motus.Construction.BambooGripKinematics.Grippers(root, Motus.Construction.BambooGripKinematics.Identity(), q).R;
                        var center = Motus.Construction.BambooGripKinematics.Pos(Motus.Construction.BambooGripKinematics.Mul(jaw, Motus.Geometry.Transforms.FromFrame(held)));
                        masses.Add(new LinkMass("body", limits.MassPerMetre * BambooTrussLayout.LengthOf("T1T2"), center.X, center.Y, center.Z));
                    }
                    var reference = frame.EvaluateMember(frame.SelfWeight!, "AT1", t).ReferenceFrame;
                    var mount = new RobotAttachment("AT1", t, Motus.Construction.BambooGripKinematics.Mul(
                        Motus.Construction.BambooGripKinematics.Inv(reference), key.BaseWorld));
                    return StructureMountedRobot.Evaluate(frame, body, masses, Array.Empty<double>(), mount).Solution!.MaxStressPa / 1e6;
                }
                var s0 = SampleStress(q0);
                if (s0 <= 50) continue;
                var found = false; var bestS = s0; var sampleBestQ = q0.ToArray();
                foreach (var step in new[] { 2.0, 4.0, 8.0, 12.0, 16.0, 24.0 })
                for (var j = 0; j < 5; j++)
                foreach (var sign in new[] { -1.0, 1.0 })
                {
                    var q = q0.ToArray(); q[j] += sign * step;
                    if (!Motus.Construction.BambooGripKinematics.WithinLimits(q)) continue;
                    var sMPa = SampleStress(q);
                    if (sMPa < bestS) { bestS = sMPa; sampleBestQ = q; }
                    if (sMPa <= 50) found = true;
                }
                for (var pass = 0; pass < 6 && !found; pass++)
                {
                    var improved = false;
                    for (var j = 0; j < 5; j++)
                    foreach (var step in new[] { 1.0, 2.0, 4.0 })
                    foreach (var sign in new[] { -1.0, 1.0 })
                    {
                        var q = sampleBestQ.ToArray(); q[j] += sign * step;
                        if (!Motus.Construction.BambooGripKinematics.WithinLimits(q)) continue;
                        var sMPa = SampleStress(q);
                        if (sMPa + 1e-6 < bestS) { bestS = sMPa; sampleBestQ = q; improved = true; }
                        if (sMPa <= 50) found = true;
                    }
                    if (!improved) break;
                }
                if (!found)
                {
                    foreach (var s1 in new[] { -8.0, -4.0, 4.0, 8.0, 12.0 })
                    foreach (var s2 in new[] { -8.0, -4.0, 4.0, 8.0, 12.0 })
                    for (var j1 = 0; j1 < 5 && !found; j1++)
                    for (var j2 = j1 + 1; j2 < 5 && !found; j2++)
                    {
                        var q = sampleBestQ.ToArray(); q[j1] += s1; q[j2] += s2;
                        if (!Motus.Construction.BambooGripKinematics.WithinLimits(q)) continue;
                        var sMPa = SampleStress(q);
                        if (sMPa < bestS) { bestS = sMPa; sampleBestQ = q; }
                        if (sMPa <= 50) found = true;
                    }
                }
                if (found) repairable++;
                else { stuck++; if (stuckNotes.Count < 12) stuckNotes.Add($"{key.Label} k{i} u={u:F3} hold={key.Hold} {s0:F3}->{bestS:F3}"); }
            }
        }
        _out.WriteLine($"over-50 samples repairable={repairable} stuck={stuck}");
        foreach (var note in stuckNotes) _out.WriteLine("  stuck " + note);
        p.RollbackDeep(afterLand);
        _out.WriteLine($"after land stand={p.LStake} clamp={p.ClampOn} base={p.BaseGripper}");
        var member = BambooTrussLayout.Def("T1T2")!;
        var d = member.Place; var axis = d.Axis;
        foreach (var (kind, targets) in new[]
        {
            ("stock", BambooTrussLayout.StockGraspOffsetsFor(member.Length).Select(o => Motus.Construction.BambooGripKinematics.OnStrut(member.Store, o, "s")).ToList()),
            ("place", BambooTrussLayout.StockGraspOffsetsFor(member.Length).Select(o => new Motus.Construction.BambooGripKinematics.GripTarget(d.X + o * axis.X, d.Y + o * axis.Y, d.Z + o * axis.Z, axis.X, axis.Y, axis.Z, "p")).ToList())
        })
        {
            var nSol = 0; var nUnder = 0; var bestIk = double.PositiveInfinity;
            foreach (var target in targets)
            foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(
                p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R,
                p.ClampWorld, target, new[] { p.JointsNow }, 32))
            {
                nSol++;
                var on = p.ClampOn.StartsWith("placed-", StringComparison.Ordinal) ? p.ClampOn[7..] : p.ClampOn;
                if (on != "AT1") continue;
                var a = frame.EvaluateMember(frame.SelfWeight!, "AT1", 0).ReferenceFrame;
                var b = frame.EvaluateMember(frame.SelfWeight!, "AT1", 1).ReferenceFrame;
                double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
                var t = Math.Clamp(((p.ClampWorld[3] - a[3]) * dx + (p.ClampWorld[7] - a[7]) * dy + (p.ClampWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
                var root = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                var com = Motus.Construction.BambooGripKinematics.UniformCom(root, q);
                var jaw = Motus.Construction.BambooGripKinematics.Free(root, p.ClampWorld, q);
                var masses = new List<LinkMass> {
                    new("body", limits.RobotMassKg, com.X, com.Y, com.Z),
                    new("body", limits.MassPerMetre * member.Length, jaw[3], jaw[7], jaw[11])
                };
                var reference = frame.EvaluateMember(frame.SelfWeight!, "AT1", t).ReferenceFrame;
                var mount = new RobotAttachment("AT1", t, Motus.Construction.BambooGripKinematics.Mul(
                    Motus.Construction.BambooGripKinematics.Inv(reference), p.ClampWorld));
                var sMPa = StructureMountedRobot.Evaluate(frame, body, masses, Array.Empty<double>(), mount).Solution!.MaxStressPa / 1e6;
                if (sMPa < bestIk) bestIk = sMPa;
                if (sMPa <= 50) nUnder++;
            }
            _out.WriteLine($"  {kind} IK from land: sols={nSol} under50={nUnder} best={(double.IsFinite(bestIk) ? bestIk.ToString("F3") : "n/a")} MPa");
        }
        var cache = new BambooBuildSearch.StructuralPoseCache();
        p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, "T1T2", p, q, hold, limits, cache);
        var screenedBuild = p.BuildMember(BambooTrussLayout.Def("T1T2")!);
        _out.WriteLine($"pose-screen build after unscreened land: {screenedBuild} {p.Error}");
        if (!screenedBuild) foreach (var line in p.Diag.TakeLast(16)) _out.WriteLine("    diag " + line);
        p.StructurePoseOk = null;
        p.RollbackDeep(beforeT1T2);
        foreach (var (rCane, rOff, lCane, lOff) in new[]
        {
            ("AT1", -0.08, "T1M", 0.0), ("AT1", -0.06, "T1M", 0.0), ("AM", 0.0, "T1M", 0.0),
            ("AT1", 0.0, "T1M", -0.06), ("T1M", 0.0, "AM", 0.0), ("AT1", -0.08, "AM", 0.0),
            ("AT1", -0.06, "AT1", 0.09), ("AM", -0.08, "AM", 0.0)
        })
        {
            p.RollbackDeep(beforeT1T2);
            var walked = p.WalkStep(rCane, rOff, null, lCane, lOff, null, "probe-stand");
            if (!walked) { _out.WriteLine($"stand R {rCane} {rOff:+0.000;-0.000} L {lCane} {lOff:+0.000;-0.000}: walk fail {p.Error}"); continue; }
            var on = p.ClampOn.StartsWith("placed-", StringComparison.Ordinal) ? p.ClampOn[7..] : p.ClampOn;
            var standLimits = limits;
            var standModel = BambooFrameStability.Model(graph, placed.Select(graph.EdgeOf).ToArray(), standLimits);
            var (standStages, standBefore, _) = BambooFrameStability.BuildStages(placed, null, standLimits);
            var standFrame = StagedFrame.Prepare(standModel, standStages).Stage(Math.Max(0, standBefore));
            var nPlace = 0; var nUnder = 0; var bestPlace = double.PositiveInfinity; var nStock = 0;
            foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(member.Length))
            {
                if (Motus.Construction.BambooGripKinematics.SolveGrip(
                    p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R,
                    p.ClampWorld, Motus.Construction.BambooGripKinematics.OnStrut(member.Store, o, "s"), new[] { p.JointsNow }, 8).Count > 0) nStock++;
                var target = new Motus.Construction.BambooGripKinematics.GripTarget(d.X + o * axis.X, d.Y + o * axis.Y, d.Z + o * axis.Z, axis.X, axis.Y, axis.Z, "p");
                foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(
                    p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R,
                    p.ClampWorld, target, new[] { p.JointsNow }, 32))
                {
                    nPlace++;
                    if (!standFrame.Model.Members.Any(m => m.Id == on)) continue;
                    var a = standFrame.EvaluateMember(standFrame.SelfWeight!, on, 0).ReferenceFrame;
                    var b = standFrame.EvaluateMember(standFrame.SelfWeight!, on, 1).ReferenceFrame;
                    double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
                    var t = Math.Clamp(((p.ClampWorld[3] - a[3]) * dx + (p.ClampWorld[7] - a[7]) * dy + (p.ClampWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
                    var root = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                    var com = Motus.Construction.BambooGripKinematics.UniformCom(root, q);
                    var jaw = Motus.Construction.BambooGripKinematics.Free(root, p.ClampWorld, q);
                    var masses = new List<LinkMass> {
                        new("body", standLimits.RobotMassKg, com.X, com.Y, com.Z),
                        new("body", standLimits.MassPerMetre * member.Length, jaw[3], jaw[7], jaw[11])
                    };
                    var reference = standFrame.EvaluateMember(standFrame.SelfWeight!, on, t).ReferenceFrame;
                    var mount = new RobotAttachment(on, t, Motus.Construction.BambooGripKinematics.Mul(
                        Motus.Construction.BambooGripKinematics.Inv(reference), p.ClampWorld));
                    var sMPa = StructureMountedRobot.Evaluate(standFrame, body, masses, Array.Empty<double>(), mount).Solution!.MaxStressPa / 1e6;
                    if (sMPa < bestPlace) bestPlace = sMPa;
                    if (sMPa <= 50) nUnder++;
                }
            }
            _out.WriteLine($"stand R {rCane} {rOff:+0.000;-0.000} L {lCane} {lOff:+0.000;-0.000}: clamp={p.ClampOn} stockIK={nStock} placeSol={nPlace} under50={nUnder} best={(double.IsFinite(bestPlace) ? bestPlace.ToString("F3") : "n/a")} MPa");
        }
        p.RollbackDeep(beforeT1T2);
        foreach (var id in new[] { "MD", "MT2" })
        {
            var other = BambooTrussLayout.Def(id)!;
            var od = other.Place; var oa = od.Axis;
            p.RollbackDeep(beforeT1T2);
            Sweep(id, other, od, oa, "prefix");
            p.RollbackDeep(beforeT1T2);
            if (p.WalkStep("AM", -0.08, null, "AM", 0.0, null, "probe-am"))
                Sweep(id, other, od, oa, "AM");
            else _out.WriteLine($"{id} AM walk fail {p.Error}");
            p.RollbackDeep(beforeT1T2);
            if (p.WalkStep("AT1", -0.06, null, "AT1", 0.09, null, "probe-at1"))
                Sweep(id, other, od, oa, "AT1+0.090");
            else _out.WriteLine($"{id} AT1 walk fail {p.Error}");
            p.RollbackDeep(beforeT1T2);
            if (p.WalkStep("AM", -0.08, null, "AM", 0.0, null, "probe-am")
                && (p.WalkStep("AM", 0.0, null, "T1M", 0.0, null, "probe-t1m")
                    || p.WalkStep("AT1", 0.0, null, "T1M", 0.0, null, "probe-t1m")
                    || p.WalkStep("T1M", -0.06, null, "T1M", 0.0, null, "probe-t1m")))
                Sweep(id, other, od, oa, "T1M");
            else _out.WriteLine($"{id} T1M walk fail {p.Error} clamp={p.ClampOn}");
        }
        p.RollbackDeep(beforeT1T2);
        foreach (var id in new[] { "MD", "MT2", "T1T2" })
        {
            p.RollbackDeep(beforeT1T2);
            var built = p.BuildMember(BambooTrussLayout.Def(id)!);
            _out.WriteLine($"direct unscreened {id} from prefix: {built} {p.Error}");
        }
        p.RollbackDeep(beforeT1T2);
        var mdLand = BambooTrussMotion.LandStep(p, "MD", null);
        _out.WriteLine($"unscreened MD land: {mdLand.Ok} {mdLand.Note} clamp={p.ClampOn}");
        if (mdLand.Ok)
        {
            var md = BambooTrussLayout.Def("MD")!;
            Sweep("MD", md, md.Place, md.Place.Axis, "after-MD-land");
            var mdBuilt = p.BuildMember(md);
            _out.WriteLine($"unscreened MD build after land: {mdBuilt} {p.Error} clamp={p.ClampOn}");
            if (mdBuilt)
            {
                var afterMd = placed.Append("MD").ToList();
                var t1 = BambooTrussLayout.Def("T1T2")!;
                var on = p.ClampOn.StartsWith("placed-", StringComparison.Ordinal) ? p.ClampOn[7..] : p.ClampOn;
                var mdModel = BambooFrameStability.Model(graph, afterMd.Select(graph.EdgeOf).ToArray(), limits);
                var (mdStages, mdBefore, _) = BambooFrameStability.BuildStages(afterMd, null, limits);
                var mdFrame = StagedFrame.Prepare(mdModel, mdStages).Stage(Math.Max(0, mdBefore));
                var nPlace = 0; var nUnder = 0; var bestPlace = double.PositiveInfinity;
                foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(t1.Length))
                {
                    var target = new Motus.Construction.BambooGripKinematics.GripTarget(
                        t1.Place.X + o * t1.Place.Axis.X, t1.Place.Y + o * t1.Place.Axis.Y, t1.Place.Z + o * t1.Place.Axis.Z,
                        t1.Place.Axis.X, t1.Place.Axis.Y, t1.Place.Axis.Z, "p");
                    foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(
                        p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R,
                        p.ClampWorld, target, new[] { p.JointsNow }, 32))
                    {
                        nPlace++;
                        Score(mdFrame, on, q, t1, ref bestPlace, ref nUnder);
                    }
                }
                _out.WriteLine($"T1T2 place after MD: clamp={p.ClampOn} placeSol={nPlace} under50={nUnder} best={(double.IsFinite(bestPlace) ? bestPlace.ToString("F3") : "n/a")}");
                var nStock = 0; var nStockUnder = 0; var bestStock = double.PositiveInfinity;
                foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(t1.Length))
                foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(
                    p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R,
                    p.ClampWorld, Motus.Construction.BambooGripKinematics.OnStrut(t1.Store, o, "s"), new[] { p.JointsNow }, 16))
                {
                    nStock++;
                    Score(mdFrame, on, q, t1, ref bestStock, ref nStockUnder);
                }
                _out.WriteLine($"T1T2 stock after MD: clamp={p.ClampOn} stockSol={nStock} under50={nStockUnder} best={(double.IsFinite(bestStock) ? bestStock.ToString("F3") : "n/a")}");
            }
        }
        p.RollbackDeep(beforeT1T2);
        var mdLand2 = BambooTrussMotion.LandStep(p, "MD", null);
        if (mdLand2.Ok)
        {
            var cacheMd = new BambooBuildSearch.StructuralPoseCache();
            p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, "MD", p, q, hold, limits, cacheMd);
            var screenedMd = p.BuildMember(BambooTrussLayout.Def("MD")!);
            _out.WriteLine($"pose-screen MD build after unscreened land: {screenedMd} {p.Error} clamp={p.ClampOn}");
            if (!screenedMd) foreach (var line in p.Diag.TakeLast(12)) _out.WriteLine("    diag " + line);
            p.StructurePoseOk = null;
        }
        p.RollbackDeep(beforeT1T2);
        foreach (var (memberId, relay) in new[]
        {
            ("MD", "MD>A/z+"), ("MD", "MD>A/z-"), ("MD", "MD>M/z+"), ("MD", "MD>M/z-"),
            ("MT2", "MT2>A/z+"), ("MT2", "MT2>M/z+"), ("MT2", "MT2>T1/z+"),
            ("T1T2", "T1T2>A/z+"), ("T1T2", "T1T2>M/z+"), ("T1T2", "T1T2>T1/z+")
        })
        {
            p.RollbackDeep(beforeT1T2);
            var cacheRelay = new BambooBuildSearch.StructuralPoseCache();
            p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, memberId, p, q, hold, limits, cacheRelay);
            var park = BambooTrussLayout.Def(relay);
            if (park is null) { _out.WriteLine($"relay {relay}: unknown"); p.StructurePoseOk = null; continue; }
            if (!p.BuildMember(park))
            {
                _out.WriteLine($"relay {relay}: park fail {p.Error} stand={p.LStake}");
                p.StructurePoseOk = null;
                continue;
            }
            _out.WriteLine($"relay {relay}: parked stand={p.LStake} clamp={p.ClampOn}");
            var relayLand = BambooTrussMotion.LandStep(p, memberId, null);
            _out.WriteLine($"  land after park: {relayLand.Ok} {relayLand.Note} stand={p.LStake}");
            if (!relayLand.Ok) { p.StructurePoseOk = null; continue; }
            var built = p.BuildMember(BambooTrussLayout.Def(memberId)!);
            _out.WriteLine($"  place after park: {built} {p.Error} stand={p.LStake} clamp={p.ClampOn}");
            if (!built) foreach (var line in p.Diag.TakeLast(8)) _out.WriteLine("    diag " + line);
            p.StructurePoseOk = null;
        }
        p.RollbackDeep(beforeT1T2);
        p.StructurePoseOk = null;
        var amWalk = p.WalkStep("AM", -0.08, null, "AM", 0.0, null, "probe-am-then-relay");
        _out.WriteLine($"unscreened AM walk from prefix: {amWalk} {p.Error} stand={p.LStake} clamp={p.ClampOn}");
        if (amWalk)
        {
            foreach (var relay in new[] { "MD>A/z+", "MD>M/z+", "T1T2>A/z+", "T1T2>M/z+", "MT2>A/z+", "MT2>M/z+" })
            {
                var snap = p.SaveDeep();
                var park = BambooTrussLayout.Def(relay)!;
                var parked = p.BuildMember(park);
                _out.WriteLine($"  unscreened park {relay} from AM: {parked} {p.Error} stand={p.LStake}");
                if (parked)
                {
                    foreach (var (rCane, rOff, lCane, lOff) in new[]
                    {
                        ("AT1", -0.02, "T1M", -0.09), ("AM", 0.0, "T1M", -0.09), ("AM", -0.04, "T1M", 0.0),
                        ("AT1", -0.06, "AT1", 0.03), ("T1M", 0.0, "AT1", 0.09)
                    })
                    {
                        var hop = p.SaveDeep();
                        if (!p.WalkStep(rCane, rOff, null, lCane, lOff, null, "probe-am-relay-walk"))
                        { _out.WriteLine($"    walk R {rCane} L {lCane} {lOff:+0.000;-0.000}: FAIL {p.Error}"); p.RollbackDeep(hop); continue; }
                        var memberId = relay[..relay.IndexOf('>')];
                        var placedNow = p.BuildMember(BambooTrussLayout.Def(memberId)!);
                        _out.WriteLine($"    walk R {rCane} L {lCane} {lOff:+0.000;-0.000}: place={placedNow} {p.Error} stand={p.LStake}");
                        p.RollbackDeep(hop);
                    }
                }
                p.RollbackDeep(snap);
            }
        }
        p.RollbackDeep(beforeT1T2);
        var cacheAm = new BambooBuildSearch.StructuralPoseCache();
        p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, null, p, q, hold, limits, cacheAm);
        var amScreen = p.WalkStep("AM", -0.08, null, "AM", 0.0, null, "probe-am-screen");
        _out.WriteLine($"pose-screen AM walk from prefix: {amScreen} {p.Error} stand={p.LStake} clamp={p.ClampOn}");
        if (amScreen)
        {
            cacheAm = new BambooBuildSearch.StructuralPoseCache();
            p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, "MD", p, q, hold, limits, cacheAm);
            var parkMd = p.BuildMember(BambooTrussLayout.Def("MD>A/z+")!);
            _out.WriteLine($"  pose-screen park MD>A/z+ from AM: {parkMd} {p.Error} stand={p.LStake}");
            if (parkMd)
            {
                cacheAm = new BambooBuildSearch.StructuralPoseCache();
                p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, null, p, q, hold, limits, cacheAm);
                var toT1M = p.WalkStep("AT1", -0.02, null, "T1M", -0.09, null, "probe-am-park-t1m")
                    || p.WalkStep("AM", 0.0, null, "T1M", -0.09, null, "probe-am-park-t1m");
                _out.WriteLine($"  pose-screen T1M after AM park: {toT1M} {p.Error} stand={p.LStake}");
                if (toT1M)
                {
                    cacheAm = new BambooBuildSearch.StructuralPoseCache();
                    p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, "MD", p, q, hold, limits, cacheAm);
                    var mdPlace = p.BuildMember(BambooTrussLayout.Def("MD")!);
                    _out.WriteLine($"  pose-screen MD place from T1M after park: {mdPlace} {p.Error} stand={p.LStake}");
                }
            }
        }
        p.StructurePoseOk = null;
        p.RollbackDeep(beforeT1T2);
        foreach (var relay in new[] { "MD>A/z+", "MD>M/z+", "T1T2>M/z+" })
        {
            p.RollbackDeep(beforeT1T2);
            var park = BambooTrussLayout.Def(relay)!;
            if (!p.BuildMember(park)) { _out.WriteLine($"chain park {relay}: fail {p.Error}"); continue; }
            var memberId = relay[..relay.IndexOf('>')];
            var fromAnchor = p.BuildMember(BambooTrussLayout.Def(memberId)!);
            _out.WriteLine($"chain {relay}: place from anchor={fromAnchor} {p.Error} stand={p.LStake}");
            p.RollbackDeep(beforeT1T2);
            if (!p.BuildMember(park)) continue;
            var toAm = p.WalkStep("AM", -0.08, null, "AM", 0.0, null, "probe-park-am");
            _out.WriteLine($"chain {relay}: AM walk after park={toAm} {p.Error} stand={p.LStake}");
            if (!toAm) continue;
            var toAt1 = p.WalkStep("AT1", -0.06, null, "AT1", 0.03, null, "probe-park-at1")
                || p.WalkStep("AM", 0.0, null, "AT1", 0.03, null, "probe-park-at1")
                || p.WalkStep("AT1", -0.02, null, "AT1", 0.0, null, "probe-park-at1");
            _out.WriteLine($"chain {relay}: AT1 walk after AM={toAt1} {p.Error} stand={p.LStake}");
            var toT1M = p.WalkStep("AT1", -0.02, null, "T1M", -0.09, null, "probe-park-t1m")
                || p.WalkStep("AM", 0.0, null, "T1M", -0.09, null, "probe-park-t1m")
                || p.WalkStep("T1M", 0.0, null, "T1M", -0.09, null, "probe-park-t1m");
            _out.WriteLine($"chain {relay}: T1M walk={toT1M} {p.Error} stand={p.LStake}");
            if (!toT1M && !toAt1) continue;
            var placedNow = p.BuildMember(BambooTrussLayout.Def(memberId)!);
            _out.WriteLine($"chain {relay}: place after walks={placedNow} {p.Error} stand={p.LStake} clamp={p.ClampOn}");
        }
        p.RollbackDeep(beforeT1T2);
        p.StructurePoseOk = null;
        if (p.WalkStep("AM", -0.08, null, "AM", 0.0, null, "probe-empty-am"))
        {
            var amAt1 = p.WalkStep("AT1", -0.06, null, "AT1", 0.03, null, "probe-empty-at1")
                || p.WalkStep("AT1", -0.02, null, "AT1", 0.0, null, "probe-empty-at1")
                || p.WalkStep("AM", 0.0, null, "AT1", 0.09, null, "probe-empty-at1");
            _out.WriteLine($"empty AM then AT1: {amAt1} {p.Error} stand={p.LStake}");
            p.RollbackDeep(beforeT1T2);
            p.WalkStep("AM", -0.08, null, "AM", 0.0, null, "probe-empty-am");
            var amT1M = p.WalkStep("AT1", -0.02, null, "T1M", -0.09, null, "probe-empty-t1m")
                || p.WalkStep("T1M", 0.0, null, "T1M", 0.0, null, "probe-empty-t1m")
                || p.WalkStep("AM", 0.0, null, "T1M", -0.09, null, "probe-empty-t1m");
            _out.WriteLine($"empty AM then T1M: {amT1M} {p.Error} stand={p.LStake}");
        }
        p.RollbackDeep(beforeT1T2);
        var mdLand3 = BambooTrussMotion.LandStep(p, "MD", null);
        if (mdLand3.Ok)
        {
            var md = BambooTrussLayout.Def("MD")!;
            foreach (var lOff in new[] { -0.09, -0.06, -0.03, 0.0, 0.03, 0.06, 0.09 })
            {
                var snap = p.SaveDeep();
                if (Math.Abs(lOff + 0.09) > 1e-9
                    && !p.WalkStep("AT1", -0.02, null, "T1M", lOff, null, "probe-t1m-off")
                    && !p.WalkStep("T1M", 0.0, null, "T1M", lOff, null, "probe-t1m-off")
                    && !p.HandOverHand("placed-AT1", "T1M", lOff / Math.Max(1e-6, md.Length / 2 - 0.03), cycle: "probe-t1m-hoh"))
                { _out.WriteLine($"T1M offset {lOff:+0.000;-0.000}: walk fail {p.Error} stand={p.LStake}"); p.RollbackDeep(snap); continue; }
                Sweep("MD", md, md.Place, md.Place.Axis, $"T1M{lOff:+0.000;-0.000}");
                p.RollbackDeep(snap);
            }
        }
        p.RollbackDeep(beforeT1T2);
        p.StructurePoseOk = null;
        foreach (var node in new[] { "A", "M", "T1", "T2" })
        foreach (var dir in new[] { "z+", "z-", "90", "270" })
        {
            var relay = $"MD>{node}/{dir}";
            var park = BambooTrussLayout.Def(relay);
            if (park is null) { _out.WriteLine($"park-dir {relay}: unknown"); continue; }
            p.RollbackDeep(beforeT1T2);
            if (!p.BuildMember(park)) { _out.WriteLine($"park-dir {relay}: park fail {p.Error}"); continue; }
            var walked = p.WalkStep("AT1", -0.02, null, "T1M", -0.09, null, "probe-park-dir");
            _out.WriteLine($"park-dir {relay}: parked, T1M walk={walked} {p.Error} stand={p.LStake}");
            if (!walked) continue;
            var placedNow = p.BuildMember(BambooTrussLayout.Def("MD")!);
            _out.WriteLine($"park-dir {relay}: MD place={placedNow} {p.Error} stand={p.LStake}");
            if (!placedNow) foreach (var line in p.Diag.TakeLast(16)) _out.WriteLine("    diag " + line);
            foreach (var lOff in new[] { -0.06, -0.03, 0.0, 0.03, 0.06, 0.09 })
            {
                var snap = p.SaveDeep();
                if (!p.WalkStep("AT1", -0.02, null, "T1M", lOff, null, "probe-park-t1m-off")
                    && !p.WalkStep("T1M", -0.09, null, "T1M", lOff, null, "probe-park-t1m-off"))
                { _out.WriteLine($"park-dir {relay}: T1M {lOff:+0.000;-0.000} walk fail {p.Error}"); p.RollbackDeep(snap); continue; }
                var again = p.BuildMember(BambooTrussLayout.Def("MD")!);
                _out.WriteLine($"park-dir {relay}: T1M {lOff:+0.000;-0.000} place={again} {p.Error} stand={p.LStake}");
                if (!again) foreach (var line in p.Diag.TakeLast(8)) _out.WriteLine("    diag " + line);
                p.RollbackDeep(snap);
            }
            foreach (var lOff in new[] { 0.0, 0.03, 0.059, 0.09 })
            {
                var snap = p.SaveDeep();
                p.RollbackDeep(beforeT1T2);
                if (!p.BuildMember(park)) { p.RollbackDeep(snap); continue; }
                if (!p.WalkStep("AT1", -0.06, null, "AT1", lOff, null, "probe-park-at1-off")
                    && !p.WalkStep("AT1", -0.02, null, "AT1", lOff, null, "probe-park-at1-off"))
                { _out.WriteLine($"park-dir {relay}: AT1 {lOff:+0.000;-0.000} walk fail {p.Error}"); continue; }
                var at1Place = p.BuildMember(BambooTrussLayout.Def("MD")!);
                _out.WriteLine($"park-dir {relay}: AT1 {lOff:+0.000;-0.000} place={at1Place} {p.Error} stand={p.LStake}");
            }
        }
        p.RollbackDeep(beforeT1T2);
        var cachePark = new BambooBuildSearch.StructuralPoseCache();
        p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, "MD", p, q, hold, limits, cachePark);
        if (p.BuildMember(BambooTrussLayout.Def("MD>M/z+")!))
        {
            cachePark = new BambooBuildSearch.StructuralPoseCache();
            p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, null, p, q, hold, limits, cachePark);
            var screenWalk = p.WalkStep("AT1", -0.02, null, "T1M", -0.09, null, "probe-park-screen-walk");
            _out.WriteLine($"pose-screen T1M walk after MD>M/z+: {screenWalk} {p.Error} stand={p.LStake}");
            if (screenWalk)
            {
                cachePark = new BambooBuildSearch.StructuralPoseCache();
                p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, "MD", p, q, hold, limits, cachePark);
                var screenPlace = p.BuildMember(BambooTrussLayout.Def("MD")!);
                _out.WriteLine($"pose-screen MD place after park+T1M: {screenPlace} {p.Error} stand={p.LStake}");
                if (!screenPlace) foreach (var line in p.Diag.TakeLast(12)) _out.WriteLine("    diag " + line);
            }
        }
        else _out.WriteLine($"pose-screen park MD>M/z+: fail {p.Error}");
        p.StructurePoseOk = null;
        p.RollbackDeep(beforeT1T2);
        var mdLand4 = BambooTrussMotion.LandStep(p, "MD", null);
        if (mdLand4.Ok)
        {
            var on = p.ClampOn.StartsWith("placed-", StringComparison.Ordinal) ? p.ClampOn[7..] : p.ClampOn;
            var standModel = BambooFrameStability.Model(graph, placed.Select(graph.EdgeOf).ToArray(), limits);
            var (standStages, standBefore, _) = BambooFrameStability.BuildStages(placed, null, limits);
            var standFrame = StagedFrame.Prepare(standModel, standStages).Stage(Math.Max(0, standBefore));
            var a = standFrame.EvaluateMember(standFrame.SelfWeight!, on, 0).ReferenceFrame;
            var b = standFrame.EvaluateMember(standFrame.SelfWeight!, on, 1).ReferenceFrame;
            double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
            var t = Math.Clamp(((p.ClampWorld[3] - a[3]) * dx + (p.ClampWorld[7] - a[7]) * dy + (p.ClampWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
            var root = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
            var com = Motus.Construction.BambooGripKinematics.UniformCom(root, p.JointsNow);
            var emptyMasses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z) };
            var reference = standFrame.EvaluateMember(standFrame.SelfWeight!, on, t).ReferenceFrame;
            var mount = new RobotAttachment(on, t, Motus.Construction.BambooGripKinematics.Mul(
                Motus.Construction.BambooGripKinematics.Inv(reference), p.ClampWorld));
            var emptyEval = StructureMountedRobot.Evaluate(standFrame, body, emptyMasses, Array.Empty<double>(), mount);
            _out.WriteLine($"empty stand after MD land clamp={on} t={t:F3} stress={emptyEval.Solution!.MaxStressPa / 1e6:F3} MPa u={emptyEval.Solution.MaxTranslationM * 1000:F3} mm member={emptyEval.Solution.MaxStressMember}");
            foreach (var kg in new[] { 8.0, 10.0, 12.0, 15.0 })
            {
                var bestStock = double.PositiveInfinity; var nUnder = 0; var nSol = 0;
                var md = BambooTrussLayout.Def("MD")!;
                foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(md.Length))
                foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(root, p.ClampWorld, Motus.Construction.BambooGripKinematics.OnStrut(md.Store, o, "s"), new[] { p.JointsNow }, 32))
                {
                    nSol++;
                    var qCom = Motus.Construction.BambooGripKinematics.UniformCom(root, q);
                    var jaw = Motus.Construction.BambooGripKinematics.Free(root, p.ClampWorld, q);
                    var masses = new List<LinkMass> { new("body", kg, qCom.X, qCom.Y, qCom.Z), new("body", limits.MassPerMetre * md.Length, jaw[3], jaw[7], jaw[11]) };
                    var sMPa = StructureMountedRobot.Evaluate(standFrame, body, masses, Array.Empty<double>(), mount).Solution!.MaxStressPa / 1e6;
                    if (sMPa < bestStock) bestStock = sMPa;
                    if (sMPa <= 50) nUnder++;
                }
                _out.WriteLine($"MD stock from T1M at {kg:F0} kg: sols={nSol} under50={nUnder} best={(double.IsFinite(bestStock) ? bestStock.ToString("F3") : "n/a")}");
            }
        }
        p.RollbackDeep(beforeT1T2);
        if (p.BuildMember(BambooTrussLayout.Def("MD>M/z+")!))
        {
            var fails = 0;
            p.StructurePoseOk = (q, hold) =>
            {
                var ok = BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, null, p, q, hold, limits, new BambooBuildSearch.StructuralPoseCache());
                if (!ok && fails++ < 8)
                    _out.WriteLine($"  walk pose-screen fail clamp={p.ClampOn} hold={hold} q={string.Join(",", q.Select(x => x.ToString("F1")))}");
                return ok;
            };
            var walked = p.WalkStep("AT1", -0.02, null, "T1M", -0.09, null, "probe-park-screen-walk2");
            _out.WriteLine($"pose-screen T1M walk after MD>M/z+ retry: {walked} {p.Error} stand={p.LStake} screenFails={fails}");
            p.StructurePoseOk = null;
        }
        p.RollbackDeep(beforeT1T2);
        foreach (var (rCane, rOff, lCane, lOff) in new[]
        {
            ("AT1", -0.02, "T1M", -0.09), ("AT1", -0.02, "T1M", -0.06), ("AT1", -0.06, "AT1", 0.03),
            ("AT1", -0.08, "AT1", 0.0), ("AT1", -0.06, "AT1", 0.09), ("AM", -0.08, "AM", 0.0),
            ("AT1", -0.06, "AM", -0.059)
        })
        {
            p.RollbackDeep(beforeT1T2);
            p.StructurePoseOk = null;
            if (!p.WalkStep(rCane, rOff, null, lCane, lOff, null, "probe-empty-stress"))
            { _out.WriteLine($"empty stress walk R {rCane} {rOff:+0.000;-0.000} L {lCane} {lOff:+0.000;-0.000}: fail {p.Error}"); continue; }
            var on = p.ClampOn.StartsWith("placed-", StringComparison.Ordinal) ? p.ClampOn[7..] : p.ClampOn;
            if (!placed.Contains(on)) { _out.WriteLine($"empty stress stand={p.LStake} clamp={on} not in frame"); continue; }
            var standModel = BambooFrameStability.Model(graph, placed.Select(graph.EdgeOf).ToArray(), limits);
            var (standStages, standBefore, _) = BambooFrameStability.BuildStages(placed, null, limits);
            var standFrame = StagedFrame.Prepare(standModel, standStages).Stage(Math.Max(0, standBefore));
            var a = standFrame.EvaluateMember(standFrame.SelfWeight!, on, 0).ReferenceFrame;
            var b = standFrame.EvaluateMember(standFrame.SelfWeight!, on, 1).ReferenceFrame;
            double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
            var t = Math.Clamp(((p.ClampWorld[3] - a[3]) * dx + (p.ClampWorld[7] - a[7]) * dy + (p.ClampWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
            var root = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
            var com = Motus.Construction.BambooGripKinematics.UniformCom(root, p.JointsNow);
            var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z) };
            var reference = standFrame.EvaluateMember(standFrame.SelfWeight!, on, t).ReferenceFrame;
            var mount = new RobotAttachment(on, t, Motus.Construction.BambooGripKinematics.Mul(
                Motus.Construction.BambooGripKinematics.Inv(reference), p.ClampWorld));
            var eval = StructureMountedRobot.Evaluate(standFrame, body, masses, Array.Empty<double>(), mount);
            _out.WriteLine($"empty stress R {rCane} L {lCane} {lOff:+0.000;-0.000}: clamp={on} t={t:F3} stress={eval.Solution!.MaxStressPa / 1e6:F3} MPa u={eval.Solution.MaxTranslationM * 1000:F3} mm member={eval.Solution.MaxStressMember}");
        }
        p.RollbackDeep(beforeT1T2);
        if (p.BuildMember(BambooTrussLayout.Def("MD>M/z+")!)
            && (p.WalkStep("AT1", -0.06, null, "AT1", 0.03, null, "probe-park-at1-md")
                || p.WalkStep("AT1", -0.02, null, "AT1", 0.09, null, "probe-park-at1-md")))
        {
            var md = BambooTrussLayout.Def("MD")!;
            var nPlace = 0;
            foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(md.Length))
            {
                var target = new Motus.Construction.BambooGripKinematics.GripTarget(
                    md.Place.X + o * md.Place.Axis.X, md.Place.Y + o * md.Place.Axis.Y, md.Place.Z + o * md.Place.Axis.Z,
                    md.Place.Axis.X, md.Place.Axis.Y, md.Place.Axis.Z, "p");
                nPlace += Motus.Construction.BambooGripKinematics.SolveGrip(
                    p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R,
                    p.ClampWorld, target, new[] { p.JointsNow }, 16).Count;
            }
            var built = p.BuildMember(md);
            _out.WriteLine($"MD after park+AT1: stand={p.LStake} placeSol={nPlace} build={built} {p.Error}");
            if (!built) foreach (var line in p.Diag.TakeLast(10)) _out.WriteLine("    diag " + line);
        }
        else _out.WriteLine($"MD park+AT1 walk fail {p.Error} stand={p.LStake}");
        p.RollbackDeep(beforeT1T2);
        p.StructurePoseOk = null;
        if (p.WalkStep("AM", -0.08, null, "AM", 0.0, null, "probe-am-off0"))
        {
            foreach (var lOff in new[] { -0.09, -0.059, -0.03, 0.0, 0.03, 0.059, 0.09 })
            {
                var snap = p.SaveDeep();
                if (Math.Abs(lOff) > 1e-9
                    && !p.WalkStep("AM", 0.0, null, "AM", lOff, null, "probe-am-off")
                    && !p.WalkStep("AT1", -0.06, null, "AM", lOff, null, "probe-am-off"))
                { _out.WriteLine($"AM offset {lOff:+0.000;-0.000}: walk fail {p.Error}"); p.RollbackDeep(snap); continue; }
                foreach (var id in new[] { "MD", "MT2", "T1T2" })
                {
                    var other = BambooTrussLayout.Def(id)!;
                    Sweep(id, other, other.Place, other.Place.Axis, $"AM{lOff:+0.000;-0.000}");
                }
                p.RollbackDeep(snap);
            }
        }
        p.RollbackDeep(beforeT1T2);
        var mdLand5 = BambooTrussMotion.LandStep(p, "MD", null);
        if (mdLand5.Ok)
        {
            var on = "T1M";
            var standModel = BambooFrameStability.Model(graph, placed.Select(graph.EdgeOf).ToArray(), limits);
            var (standStages, standBefore, _) = BambooFrameStability.BuildStages(placed, null, limits);
            var standFrame = StagedFrame.Prepare(standModel, standStages).Stage(Math.Max(0, standBefore));
            var a = standFrame.EvaluateMember(standFrame.SelfWeight!, on, 0).ReferenceFrame;
            var b = standFrame.EvaluateMember(standFrame.SelfWeight!, on, 1).ReferenceFrame;
            double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
            var t = Math.Clamp(((p.ClampWorld[3] - a[3]) * dx + (p.ClampWorld[7] - a[7]) * dy + (p.ClampWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
            var root = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
            var reference = standFrame.EvaluateMember(standFrame.SelfWeight!, on, t).ReferenceFrame;
            var mount = new RobotAttachment(on, t, Motus.Construction.BambooGripKinematics.Mul(
                Motus.Construction.BambooGripKinematics.Inv(reference), p.ClampWorld));
            double EmptyStress(double[] q)
            {
                var com = Motus.Construction.BambooGripKinematics.UniformCom(root, q);
                var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z) };
                return StructureMountedRobot.Evaluate(standFrame, body, masses, Array.Empty<double>(), mount).Solution!.MaxStressPa / 1e6;
            }
            var q0 = p.JointsNow.ToArray();
            var compactQ = q0.ToArray(); var compactS = EmptyStress(q0); var compactUnder = 0; var compactTried = 0;
            foreach (var step in new[] { 2.0, 4.0, 8.0, 12.0, 16.0, 24.0, 32.0 })
            for (var j = 0; j < q0.Length; j++)
            foreach (var sign in new[] { -1.0, 1.0 })
            {
                var q = q0.ToArray(); q[j] += sign * step;
                if (!Motus.Construction.BambooGripKinematics.WithinLimits(q)) continue;
                compactTried++;
                var sMPa = EmptyStress(q);
                if (sMPa < compactS) { compactS = sMPa; compactQ = q; }
                if (sMPa <= 50) compactUnder++;
            }
            for (var pass = 0; pass < 8; pass++)
            {
                var improved = false;
                for (var j = 0; j < compactQ.Length; j++)
                foreach (var step in new[] { 1.0, 2.0, 4.0, 8.0 })
                foreach (var sign in new[] { -1.0, 1.0 })
                {
                    var q = compactQ.ToArray(); q[j] += sign * step;
                    if (!Motus.Construction.BambooGripKinematics.WithinLimits(q)) continue;
                    compactTried++;
                    var sMPa = EmptyStress(q);
                    if (sMPa + 1e-6 < compactS) { compactS = sMPa; compactQ = q; improved = true; }
                    if (sMPa <= 50) compactUnder++;
                }
                if (!improved) break;
            }
            var clear = p.ContactsNow(compactQ, 40, 24, 0, p.LStake, null).Count;
            _out.WriteLine($"T1M compact empty: start={EmptyStress(q0):F3} best={compactS:F3} under50={compactUnder} tried={compactTried} contacts={clear} q={string.Join(",", compactQ.Select(x => x.ToString("F1")))}");
            var cacheCompact = new BambooBuildSearch.StructuralPoseCache();
            var compactOk = BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, null, p, compactQ, 0, limits, cacheCompact);
            _out.WriteLine($"T1M compact pose-screen empty: {compactOk}");
            var ptpClear = true; var ptpPeak = 0.0;
            for (var s = 0; s <= 8; s++)
            {
                var u = s / 8.0;
                var q = q0.Select((v, j) => v + (compactQ[j] - v) * u).ToArray();
                if (p.ContactsNow(q, 40, 24, 0, p.LStake, null).Count != 0) ptpClear = false;
                ptpPeak = Math.Max(ptpPeak, EmptyStress(q));
            }
            _out.WriteLine($"T1M compact PTP: clear={ptpClear} peak={ptpPeak:F3} MPa");
            for (var s = 0; s <= 8; s++)
            {
                var u = s / 8.0;
                var q = q0.Select((v, j) => v + (compactQ[j] - v) * u).ToArray();
                _out.WriteLine($"  compact PTP u={u:F3} stress={EmptyStress(q):F3} MPa");
            }
            var t1mLandKeys = p.Keys.ToList();
            for (var i = Math.Max(1, t1mLandKeys.Count - 12); i < t1mLandKeys.Count; i++)
            {
                var key = t1mLandKeys[i];
                var onK = key.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true ? key.BaseOn[7..] : key.BaseOn;
                if (onK != "T1M" || key.Q is null) continue;
                _out.WriteLine($"  land key {i} {key.Label} hold={key.Hold} stress={EmptyStress(key.Q):F3} MPa");
            }
            var md = BambooTrussLayout.Def("MD")!;
            Sweep("MD", md, md.Place, md.Place.Axis, "T1M-compact-seed");
        }
        p.RollbackDeep(beforeT1T2);
        p.StructurePoseOk = null;
        var mdDef = BambooTrussLayout.Def("MD")!;
        var t1mLands = 0; var t1mUnder = 0; double t1mBest = double.PositiveInfinity; string t1mBestNote = "";
        foreach (var c in p.LandingCandidates(mdDef).GroupBy(c => (c.RCane, c.ROff, c.LCane, c.LOff)).Select(g => g.First()))
        {
            if (c.LCane != "T1M") continue;
            p.RollbackDeep(beforeT1T2);
            if (!p.WalkStep(c.RCane, c.ROff, c.RFrame, c.LCane, c.LOff, c.LFrame, "probe-t1m-land")) continue;
            t1mLands++;
            var on = "T1M";
            var standModel = BambooFrameStability.Model(graph, placed.Select(graph.EdgeOf).ToArray(), limits);
            var (standStages, standBefore, _) = BambooFrameStability.BuildStages(placed, null, limits);
            var standFrame = StagedFrame.Prepare(standModel, standStages).Stage(Math.Max(0, standBefore));
            var a = standFrame.EvaluateMember(standFrame.SelfWeight!, on, 0).ReferenceFrame;
            var b = standFrame.EvaluateMember(standFrame.SelfWeight!, on, 1).ReferenceFrame;
            double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
            var t = Math.Clamp(((p.ClampWorld[3] - a[3]) * dx + (p.ClampWorld[7] - a[7]) * dy + (p.ClampWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
            var root = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
            var com = Motus.Construction.BambooGripKinematics.UniformCom(root, p.JointsNow);
            var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z) };
            var reference = standFrame.EvaluateMember(standFrame.SelfWeight!, on, t).ReferenceFrame;
            var mount = new RobotAttachment(on, t, Motus.Construction.BambooGripKinematics.Mul(
                Motus.Construction.BambooGripKinematics.Inv(reference), p.ClampWorld));
            var sMPa = StructureMountedRobot.Evaluate(standFrame, body, masses, Array.Empty<double>(), mount).Solution!.MaxStressPa / 1e6;
            if (sMPa < t1mBest) { t1mBest = sMPa; t1mBestNote = $"R {c.RCane} {c.ROff:+0.000;-0.000} L {c.LOff:+0.000;-0.000} t={t:F3}"; }
            if (sMPa <= 50) t1mUnder++;
            _out.WriteLine($"T1M land R {c.RCane} {c.ROff:+0.000;-0.000} L {c.LOff:+0.000;-0.000}: t={t:F3} stress={sMPa:F3} MPa");
        }
        _out.WriteLine($"T1M land ends: walked={t1mLands} under50={t1mUnder} best={(double.IsFinite(t1mBest) ? t1mBest.ToString("F3") : "n/a")} {t1mBestNote}");
        p.RollbackDeep(beforeT1T2);
        p.StructurePoseOk = null;
        if (p.BuildMember(BambooTrussLayout.Def("MD>M/z+")!)
            && p.WalkStep("AT1", -0.02, null, "T1M", -0.09, null, "probe-park-regrasp"))
        {
            var park = BambooTrussLayout.Def("MD>M/z+")!;
            var md = BambooTrussLayout.Def("MD")!;
            var nGrasp = 0; var nPlace = 0;
            foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(md.Length))
            {
                var grasps = Motus.Construction.BambooGripKinematics.SolveGrip(
                    p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R,
                    p.ClampWorld, Motus.Construction.BambooGripKinematics.OnStrut(park.Place, o, "s"), new[] { p.JointsNow }, 16);
                nGrasp += grasps.Count;
                foreach (var q in grasps)
                foreach (var po in BambooTrussLayout.StockGraspOffsetsFor(md.Length))
                {
                    var target = new Motus.Construction.BambooGripKinematics.GripTarget(
                        md.Place.X + po * md.Place.Axis.X, md.Place.Y + po * md.Place.Axis.Y, md.Place.Z + po * md.Place.Axis.Z,
                        md.Place.Axis.X, md.Place.Axis.Y, md.Place.Axis.Z, "p");
                    nPlace += Motus.Construction.BambooGripKinematics.SolveGrip(
                        p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R,
                        p.ClampWorld, target, new[] { q }, 8).Count;
                }
            }
            _out.WriteLine($"park regrasp from T1M: graspSol={nGrasp} placeSolFromThose={nPlace} stand={p.LStake}");
        }
        else _out.WriteLine($"park regrasp setup fail {p.Error} stand={p.LStake}");
        p.RollbackDeep(beforeT1T2);
        Assert.True(worst > 0);

        void Sweep(string id, BambooTrussLayout.MemberDef other, BambooIcdCell.StrutPlacement od, (double X, double Y, double Z) oa, string stand)
        {
            var on = p.ClampOn.StartsWith("placed-", StringComparison.Ordinal) ? p.ClampOn[7..] : p.ClampOn;
            var standModel = BambooFrameStability.Model(graph, placed.Select(graph.EdgeOf).ToArray(), limits);
            var (standStages, standBefore, _) = BambooFrameStability.BuildStages(placed, null, limits);
            var standFrame = StagedFrame.Prepare(standModel, standStages).Stage(Math.Max(0, standBefore));
            var nPlace = 0; var nUnder = 0; var bestPlace = double.PositiveInfinity; var nStock = 0; var nStockUnder = 0; var bestStock = double.PositiveInfinity;
            foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(other.Length))
            {
                foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(
                    p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R,
                    p.ClampWorld, Motus.Construction.BambooGripKinematics.OnStrut(other.Store, o, "s"), new[] { p.JointsNow }, 16))
                {
                    nStock++;
                    Score(standFrame, on, q, other, ref bestStock, ref nStockUnder);
                }
                var target = new Motus.Construction.BambooGripKinematics.GripTarget(od.X + o * oa.X, od.Y + o * oa.Y, od.Z + o * oa.Z, oa.X, oa.Y, oa.Z, "p");
                foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(
                    p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R,
                    p.ClampWorld, target, new[] { p.JointsNow }, 32))
                {
                    nPlace++;
                    Score(standFrame, on, q, other, ref bestPlace, ref nUnder);
                }
            }
            _out.WriteLine($"{id} from {stand} clamp={p.ClampOn}: stockSol={nStock} stockUnder50={nStockUnder} stockBest={(double.IsFinite(bestStock) ? bestStock.ToString("F3") : "n/a")} placeSol={nPlace} placeUnder50={nUnder} placeBest={(double.IsFinite(bestPlace) ? bestPlace.ToString("F3") : "n/a")}");
        }

        void Score(PreparedFrame standFrame, string on, double[] q, BambooTrussLayout.MemberDef other, ref double best, ref int nUnder)
        {
            if (!standFrame.Model.Members.Any(m => m.Id == on)) return;
            var a = standFrame.EvaluateMember(standFrame.SelfWeight!, on, 0).ReferenceFrame;
            var b = standFrame.EvaluateMember(standFrame.SelfWeight!, on, 1).ReferenceFrame;
            double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
            var t = Math.Clamp(((p.ClampWorld[3] - a[3]) * dx + (p.ClampWorld[7] - a[7]) * dy + (p.ClampWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
            var root = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
            var com = Motus.Construction.BambooGripKinematics.UniformCom(root, q);
            var jaw = Motus.Construction.BambooGripKinematics.Free(root, p.ClampWorld, q);
            var masses = new List<LinkMass> {
                new("body", limits.RobotMassKg, com.X, com.Y, com.Z),
                new("body", limits.MassPerMetre * other.Length, jaw[3], jaw[7], jaw[11])
            };
            var reference = standFrame.EvaluateMember(standFrame.SelfWeight!, on, t).ReferenceFrame;
            var mount = new RobotAttachment(on, t, Motus.Construction.BambooGripKinematics.Mul(
                Motus.Construction.BambooGripKinematics.Inv(reference), p.ClampWorld));
            var sMPa = StructureMountedRobot.Evaluate(standFrame, body, masses, Array.Empty<double>(), mount).Solution!.MaxStressPa / 1e6;
            if (sMPa < best) best = sMPa;
            if (sMPa <= 50) nUnder++;
        }
    }

    [Fact]
    public void Probe_BracedAt1WalkUnderPoseScreen()
    {
        if (Environment.GetEnvironmentVariable("MOTUS_BAMBOO_PROBE") != "1") return;
        BambooTrussMotion.UseCell(Cell);
        var p = new BambooTrussPlanner(Cell);
        Assert.True(p.Start(), p.Error);
        var runner = new BambooMoveRunner(p);
        foreach (var task in BambooTaskModel.ToCore(BambooTrussMotion.ShippedTasks()))
        {
            if (CoreTasks.ObjectOf(task) == "T1T2") break;
            Assert.True(runner.Run(task).Ok, p.Error);
        }
        var start = p.SaveDeep();
        var graph = BambooStructureGraph.FromLayout();
        var placed = p.PlacedIds.Where(x => !x.Contains('>')).ToList();
        var limits = new BambooFrameStability.Settings
        {
            TemporarySupports = new[] { "M", "T1", "T2" }.Select(n => new BambooFrameStability.TemporaryJointSupport(n, 1e6)).ToArray()
        };
        var cache = new BambooBuildSearch.StructuralPoseCache();
        p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, null, p, q, hold, limits, cache);
        var landed = false;
        foreach (var rOff in new[] { -0.08, -0.06, -0.04, -0.02, 0.0, 0.02, 0.04 })
        foreach (var lOff in new[] { 0.0, 0.03, 0.059, 0.075, 0.09 })
        {
            p.RollbackDeep(start);
            cache = new BambooBuildSearch.StructuralPoseCache();
            p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, null, p, q, hold, limits, cache);
            var ok = p.WalkStep("AT1", rOff, null, "AT1", lOff, null, "probe-at1");
            _out.WriteLine($"pose-screen walk R AT1 {rOff:+0.000;-0.000} L AT1 {lOff:+0.000;-0.000}: {ok} {p.Error} stand={p.LStake}");
            if (!ok) continue;
            landed = true;
            foreach (var id in new[] { "T1T2", "MD", "MT2" })
            {
                var snap = p.SaveDeep();
                cache = new BambooBuildSearch.StructuralPoseCache();
                p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, id, p, q, hold, limits, cache);
                var built = p.BuildMember(BambooTrussLayout.Def(id)!);
                _out.WriteLine($"  pose-screen build {id} from {p.LStake}: {built} {p.Error}");
                p.RollbackDeep(snap);
            }
        }
        p.RollbackDeep(start);
        cache = new BambooBuildSearch.StructuralPoseCache();
        p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, null, p, q, hold, limits, cache);
        var am = p.WalkStep("AT1", -0.06, null, "AM", -0.059, null, "probe-am");
        _out.WriteLine($"pose-screen AM entry: {am} {p.Error} stand={p.LStake}");
        if (am)
        {
            foreach (var lOff in new[] { 0.0, 0.059, 0.09 })
            {
                var snap = p.SaveDeep();
                var ok = p.WalkStep("AM", 0.0, null, "AT1", lOff, null, "probe-am-at1")
                    || p.WalkStep("T1M", 0.0, null, "AT1", lOff, null, "probe-am-at1")
                    || p.WalkStep("AT1", -0.06, null, "AT1", lOff, null, "probe-am-at1");
                _out.WriteLine($"  from AM to AT1 L {lOff:+0.000;-0.000}: {ok} {p.Error} stand={p.LStake}");
                p.RollbackDeep(snap);
            }
        }
        p.RollbackDeep(start);
        cache = new BambooBuildSearch.StructuralPoseCache();
        p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, null, p, q, hold, limits, cache);
        Assert.True(p.WalkStep("AT1", -0.06, null, "AT1", 0.03, null, "probe-at1-stand"), p.Error);
        _out.WriteLine($"AT1 stand for place: {p.LStake} clamp={p.ClampOn}");
        var body = new Motus.Geometry.TreeForwardKinematics(new Motus.Geometry.KinematicTree("body",
            new[] { new Motus.Geometry.KinematicLink("body") }, Array.Empty<Motus.Geometry.KinematicJoint>(), 0, Array.Empty<int>()));
        var model = BambooFrameStability.Model(graph, placed.Select(graph.EdgeOf).ToArray(), limits);
        var (stages, before, _) = BambooFrameStability.BuildStages(placed, null, limits);
        var frame = StagedFrame.Prepare(model, stages).Stage(Math.Max(0, before));
        foreach (var id in new[] { "T1T2", "MD", "MT2" })
        {
            var member = BambooTrussLayout.Def(id)!;
            var d = member.Place; var u = d.Axis;
            var best = double.PositiveInfinity; var nOk = 0; var nSol = 0; string bestMember = "";
            var stock = 0;
            foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(member.Length))
            {
                if (Motus.Construction.BambooGripKinematics.SolveGrip(
                    Motus.Construction.BambooGripKinematics.Gripper.L, p.BaseWorldNow,
                    Motus.Construction.BambooGripKinematics.OnStrut(member.Store, o, "s"), new[] { p.JointsNow }, 8).Count > 0) stock++;
                var target = new Motus.Construction.BambooGripKinematics.GripTarget(d.X + o * u.X, d.Y + o * u.Y, d.Z + o * u.Z, u.X, u.Y, u.Z, "p");
                foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(
                    Motus.Construction.BambooGripKinematics.Gripper.L, p.BaseWorldNow, target, new[] { p.JointsNow }, 32))
                {
                    nSol++;
                    var on = "AT1";
                    var a = frame.EvaluateMember(frame.SelfWeight!, on, 0).ReferenceFrame;
                    var b = frame.EvaluateMember(frame.SelfWeight!, on, 1).ReferenceFrame;
                    double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
                    var t = Math.Clamp(((p.ClampWorld[3] - a[3]) * dx + (p.ClampWorld[7] - a[7]) * dy + (p.ClampWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
                    var com = Motus.Construction.BambooGripKinematics.UniformCom(Motus.Construction.BambooGripKinematics.Gripper.L, q);
                    var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z), new("body", limits.MassPerMetre * member.Length, d.X, d.Y, d.Z) };
                    var reference = frame.EvaluateMember(frame.SelfWeight!, on, t).ReferenceFrame;
                    var mount = new RobotAttachment(on, t, Motus.Construction.BambooGripKinematics.Mul(
                        Motus.Construction.BambooGripKinematics.Inv(reference), p.ClampWorld));
                    var eval = StructureMountedRobot.Evaluate(frame, body, masses, Array.Empty<double>(), mount);
                    var sMPa = eval.Solution!.MaxStressPa / 1e6;
                    if (sMPa < best) { best = sMPa; bestMember = eval.Solution.MaxStressMember ?? ""; }
                    if (sMPa <= 50) nOk++;
                }
            }
            _out.WriteLine($"  {id} from AT1 +0.030: stockIK={stock} placeSol={nSol} under50={nOk} best={(double.IsFinite(best) ? best.ToString("F3") : "n/a")} MPa member={bestMember}");
            var snap = p.SaveDeep();
            p.StructurePoseOk = null;
            var rigid = p.BuildMember(member);
            _out.WriteLine($"  unscreened build {id}: {rigid} {p.Error}");
            p.RollbackDeep(snap);
            cache = new BambooBuildSearch.StructuralPoseCache();
            p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, id, p, q, hold, limits, cache);
            var screened = p.BuildMember(member);
            _out.WriteLine($"  pose-screen build {id}: {screened} {p.Error}");
            if (!screened) foreach (var line in p.Diag.TakeLast(12)) _out.WriteLine("    diag " + line);
            p.RollbackDeep(snap);
        }
        p.RollbackDeep(start);
        cache = new BambooBuildSearch.StructuralPoseCache();
        p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, null, p, q, hold, limits, cache);
        Assert.True(p.WalkStep("AT1", -0.06, null, "AM", -0.059, null, "probe-am2"), p.Error);
        var toAt1 = p.WalkStep("AM", 0.0, null, "AT1", 0.059, null, "probe-am-at1b")
            || p.WalkStep("T1M", 0.0, null, "AT1", 0.059, null, "probe-am-at1b")
            || p.WalkStep("AT1", -0.06, null, "AT1", 0.059, null, "probe-am-at1b");
        _out.WriteLine($"from AM to AT1 +0.059: {toAt1} stand={p.LStake} clamp={p.ClampOn}");
        if (toAt1)
        {
            foreach (var id in new[] { "T1T2", "MD", "MT2" })
            {
                var member = BambooTrussLayout.Def(id)!;
                var d = member.Place; var u = d.Axis;
                var best = double.PositiveInfinity; var nOk = 0; var nSol = 0;
                var stock = BambooTrussLayout.StockGraspOffsetsFor(member.Length).Count(o =>
                    Motus.Construction.BambooGripKinematics.SolveGrip(
                        Motus.Construction.BambooGripKinematics.Gripper.L, p.BaseWorldNow,
                        Motus.Construction.BambooGripKinematics.OnStrut(member.Store, o, "s"), new[] { p.JointsNow }, 8).Count > 0);
                foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(member.Length))
                {
                    var target = new Motus.Construction.BambooGripKinematics.GripTarget(d.X + o * u.X, d.Y + o * u.Y, d.Z + o * u.Z, u.X, u.Y, u.Z, "p");
                    foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(
                        Motus.Construction.BambooGripKinematics.Gripper.L, p.BaseWorldNow, target, new[] { p.JointsNow }, 32))
                    {
                        nSol++;
                        var on = p.ClampOn.StartsWith("placed-", StringComparison.Ordinal) ? p.ClampOn[7..] : p.ClampOn;
                        var a = frame.EvaluateMember(frame.SelfWeight!, on, 0).ReferenceFrame;
                        var b = frame.EvaluateMember(frame.SelfWeight!, on, 1).ReferenceFrame;
                        double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
                        var t = Math.Clamp(((p.ClampWorld[3] - a[3]) * dx + (p.ClampWorld[7] - a[7]) * dy + (p.ClampWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
                        var com = Motus.Construction.BambooGripKinematics.UniformCom(Motus.Construction.BambooGripKinematics.Gripper.L, q);
                        var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z), new("body", limits.MassPerMetre * member.Length, d.X, d.Y, d.Z) };
                        var reference = frame.EvaluateMember(frame.SelfWeight!, on, t).ReferenceFrame;
                        var mount = new RobotAttachment(on, t, Motus.Construction.BambooGripKinematics.Mul(
                            Motus.Construction.BambooGripKinematics.Inv(reference), p.ClampWorld));
                        var eval = StructureMountedRobot.Evaluate(frame, body, masses, Array.Empty<double>(), mount);
                        var sMPa = eval.Solution!.MaxStressPa / 1e6;
                        if (sMPa < best) best = sMPa;
                        if (sMPa <= 50) nOk++;
                    }
                }
                _out.WriteLine($"  {id} from AM-then-AT1: stockIK={stock} placeSol={nSol} under50={nOk} best={(double.IsFinite(best) ? best.ToString("F3") : "n/a")} MPa");
                var snap = p.SaveDeep();
                p.StructurePoseOk = null;
                var rigid = p.BuildMember(member);
                _out.WriteLine($"  unscreened build {id} from AM-then-AT1: {rigid} {p.Error}");
                p.RollbackDeep(snap);
                cache = new BambooBuildSearch.StructuralPoseCache();
                p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, id, p, q, hold, limits, cache);
                var screened = p.BuildMember(member);
                _out.WriteLine($"  pose-screen build {id} from AM-then-AT1: {screened} {p.Error}");
                p.RollbackDeep(snap);
            }
        }
        foreach (var origin in new[] { "prefix", "AM", "AT1" })
        {
            p.RollbackDeep(start);
            cache = new BambooBuildSearch.StructuralPoseCache();
            p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, null, p, q, hold, limits, cache);
            if (origin == "AM" && !p.WalkStep("AT1", -0.06, null, "AM", -0.059, null, "probe-am3"))
            { _out.WriteLine("T1M sweep: AM entry failed"); continue; }
            if (origin == "AT1" && !p.WalkStep("AT1", -0.06, null, "AT1", 0.03, null, "probe-at1-t1m"))
            { _out.WriteLine("T1M sweep: AT1 entry failed"); continue; }
            var t1mTried = 0; var t1mOk = 0;
            foreach (var rCane in new[] { "AT1", "AM", "T1M" })
            foreach (var rOff in new[] { -0.08, -0.06, -0.02, 0.0, 0.04 })
            foreach (var lOff in new[] { -0.09, -0.059, 0.0, 0.059, 0.09 })
            {
                if (rCane == "T1M") continue;
                var snap = p.SaveDeep();
                t1mTried++;
                var ok = p.WalkStep(rCane, rOff, null, "T1M", lOff, null, "probe-t1m");
                if (ok)
                {
                    t1mOk++;
                    _out.WriteLine($"pose-screen T1M from {origin} R {rCane} {rOff:+0.000;-0.000} L {lOff:+0.000;-0.000}: stand={p.LStake}");
                    foreach (var id in new[] { "MD", "T1T2", "MT2" })
                    {
                        var member = BambooTrussLayout.Def(id)!;
                        var d = member.Place; var u = d.Axis;
                        var best = double.PositiveInfinity; var nOk = 0; var nSol = 0;
                        var on = p.ClampOn.StartsWith("placed-", StringComparison.Ordinal) ? p.ClampOn[7..] : p.ClampOn;
                        foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(member.Length))
                        {
                            var target = new Motus.Construction.BambooGripKinematics.GripTarget(d.X + o * u.X, d.Y + o * u.Y, d.Z + o * u.Z, u.X, u.Y, u.Z, "p");
                            foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(
                                Motus.Construction.BambooGripKinematics.Gripper.L, p.BaseWorldNow, target, new[] { p.JointsNow }, 24))
                            {
                                nSol++;
                                var a = frame.EvaluateMember(frame.SelfWeight!, on, 0).ReferenceFrame;
                                var b = frame.EvaluateMember(frame.SelfWeight!, on, 1).ReferenceFrame;
                                double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
                                var t = Math.Clamp(((p.ClampWorld[3] - a[3]) * dx + (p.ClampWorld[7] - a[7]) * dy + (p.ClampWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
                                var com = Motus.Construction.BambooGripKinematics.UniformCom(Motus.Construction.BambooGripKinematics.Gripper.L, q);
                                var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z), new("body", limits.MassPerMetre * member.Length, d.X, d.Y, d.Z) };
                                var reference = frame.EvaluateMember(frame.SelfWeight!, on, t).ReferenceFrame;
                                var mount = new RobotAttachment(on, t, Motus.Construction.BambooGripKinematics.Mul(
                                    Motus.Construction.BambooGripKinematics.Inv(reference), p.ClampWorld));
                                var eval = StructureMountedRobot.Evaluate(frame, body, masses, Array.Empty<double>(), mount);
                                var sMPa = eval.Solution!.MaxStressPa / 1e6;
                                if (sMPa < best) best = sMPa;
                                if (sMPa <= 50) nOk++;
                            }
                        }
                        var buildSnap = p.SaveDeep();
                        p.StructurePoseOk = null;
                        var rigid = p.BuildMember(member);
                        p.RollbackDeep(buildSnap);
                        cache = new BambooBuildSearch.StructuralPoseCache();
                        p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, id, p, q, hold, limits, cache);
                        var screened = p.BuildMember(member);
                        _out.WriteLine($"  {id}: placeSol={nSol} under50={nOk} best={(double.IsFinite(best) ? best.ToString("F3") : "n/a")} rigid={rigid} screened={screened} {p.Error}");
                        p.RollbackDeep(buildSnap);
                    }
                }
                p.RollbackDeep(snap);
            }
            _out.WriteLine($"T1M sweep from {origin}: tried={t1mTried} ok={t1mOk}");
        }
        p.RollbackDeep(start);
        cache = new BambooBuildSearch.StructuralPoseCache();
        p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, null, p, q, hold, limits, cache);
        foreach (var relay in new[] { "T1T2>A/z+", "T1T2>M/z+", "MD>A/z+", "MT2>A/z+" })
        {
            p.RollbackDeep(start);
            var park = BambooTrussLayout.Def(relay);
            if (park is null) { _out.WriteLine($"pose-screen park {relay}: unknown"); continue; }
            var parked = p.BuildMember(park);
            _out.WriteLine($"pose-screen park {relay}: {parked} {p.Error} stand={p.LStake}");
        }
        p.RollbackDeep(start);
        cache = new BambooBuildSearch.StructuralPoseCache();
        p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, null, p, q, hold, limits, cache);
        if (p.WalkStep("AT1", -0.06, null, "AT1", 0.03, null, "probe-hoh-stand"))
        {
            foreach (var frac in new[] { -1.0, -0.66, -0.33, 0.0, 0.33, 0.66, 1.0 })
            {
                var snap = p.SaveDeep();
                var ok = p.HandOverHand("placed-AT1", "AT1", frac, cycle: "probe-hoh");
                _out.WriteLine($"pose-screen hand-over-hand AT1 f={frac:+0.00;-0.00}: {ok} {p.Error} stand={p.LStake}");
                if (ok)
                {
                    var stock = BambooTrussLayout.StockGraspOffsetsFor(BambooTrussLayout.Def("T1T2")!.Length).Count(o =>
                        Motus.Construction.BambooGripKinematics.SolveGrip(
                            Motus.Construction.BambooGripKinematics.Gripper.R, p.BaseWorldNow,
                            Motus.Construction.BambooGripKinematics.OnStrut(BambooTrussLayout.Def("T1T2")!.Store, o, "s"), new[] { p.JointsNow }, 8).Count > 0);
                    _out.WriteLine($"  R stock IK after hand-over-hand: {stock}");
                }
                p.RollbackDeep(snap);
            }
        }
        foreach (var (memberId, relay) in new[] { ("T1T2", "T1T2>A/z+"), ("MD", "MD>A/z+"), ("MT2", "MT2>A/z+") })
        {
            p.RollbackDeep(start);
            cache = new BambooBuildSearch.StructuralPoseCache();
            p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, memberId, p, q, hold, limits, cache);
            var park = BambooTrussLayout.Def(relay)!;
            if (!p.BuildMember(park)) { _out.WriteLine($"relay {relay}: park failed {p.Error}"); continue; }
            _out.WriteLine($"relay {relay}: parked stand={p.LStake}");
            foreach (var (rCane, rOff, lCane, lOff) in new[]
            {
                ("AT1", -0.06, "AT1", 0.03), ("AT1", -0.06, "AM", -0.059), ("AT1", -0.08, "AT1", 0.0),
                ("AT1", -0.08, "AT1", 0.09), ("AM", -0.08, "AM", 0.0), ("AT1", -0.02, "T1M", -0.09)
            })
            {
                var snap = p.SaveDeep();
                if (!p.WalkStep(rCane, rOff, null, lCane, lOff, null, "probe-relay-walk"))
                { _out.WriteLine($"  after {relay} walk R {rCane} {rOff:+0.000;-0.000} L {lCane} {lOff:+0.000;-0.000}: FAIL {p.Error}"); p.RollbackDeep(snap); continue; }
                var placedNow = p.BuildMember(BambooTrussLayout.Def(memberId)!);
                _out.WriteLine($"  after {relay} walk R {rCane} L {lCane} {lOff:+0.000;-0.000}: place={placedNow} {p.Error} stand={p.LStake}");
                p.RollbackDeep(snap);
            }
        }
        p.RollbackDeep(start);
        cache = new BambooBuildSearch.StructuralPoseCache();
        p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, "T1T2", p, q, hold, limits, cache);
        Assert.True(p.BuildMember(BambooTrussLayout.Def("T1T2>A/z+")!), p.Error);
        foreach (var lOff in new[] { -0.09, -0.059, -0.03, 0.0, 0.03, 0.059, 0.075, 0.09 })
        foreach (var rOff in new[] { -0.08, -0.06, -0.04, -0.02, 0.0 })
        {
            var snap = p.SaveDeep();
            if (!p.WalkStep("AT1", rOff, null, "AT1", lOff, null, "probe-park-at1"))
            { p.RollbackDeep(snap); continue; }
            var placedNow = p.BuildMember(BambooTrussLayout.Def("T1T2")!);
            _out.WriteLine($"parked T1T2 walk R AT1 {rOff:+0.000;-0.000} L AT1 {lOff:+0.000;-0.000}: place={placedNow} {p.Error} stand={p.LStake}");
            p.RollbackDeep(snap);
        }
        if (p.WalkStep("AT1", -0.06, null, "AM", -0.059, null, "probe-park-am"))
        {
            foreach (var lOff in new[] { 0.0, 0.03, 0.059, 0.09 })
            {
                var snap = p.SaveDeep();
                var walked = p.WalkStep("AM", 0.0, null, "AT1", lOff, null, "probe-park-am-at1")
                    || p.WalkStep("AT1", -0.06, null, "AT1", lOff, null, "probe-park-am-at1");
                if (!walked) { _out.WriteLine($"parked T1T2 AM then AT1 {lOff:+0.000;-0.000}: walk fail {p.Error}"); p.RollbackDeep(snap); continue; }
                var placedNow = p.BuildMember(BambooTrussLayout.Def("T1T2")!);
                _out.WriteLine($"parked T1T2 AM then AT1 {lOff:+0.000;-0.000}: place={placedNow} {p.Error} stand={p.LStake}");
                p.RollbackDeep(snap);
            }
        }
        p.RollbackDeep(start);
        cache = new BambooBuildSearch.StructuralPoseCache();
        p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, "T1T2", p, q, hold, limits, cache);
        Assert.True(p.BuildMember(BambooTrussLayout.Def("T1T2>A/z+")!), p.Error);
        Assert.True(p.WalkStep("AT1", -0.06, null, "AT1", 0.03, null, "probe-park-hop1"), p.Error);
        foreach (var rCane in new[] { "AT1", "AM", "T1M" })
        foreach (var rOff in new[] { -0.08, -0.06, -0.02, 0.0, 0.04 })
        foreach (var lOff in new[] { 0.0, 0.059, 0.075, 0.09 })
        {
            if (rCane == "AT1") continue;
            var snap = p.SaveDeep();
            if (!p.WalkStep(rCane, rOff, null, "AT1", lOff, null, "probe-park-hop2"))
            { p.RollbackDeep(snap); continue; }
            var placedNow = p.BuildMember(BambooTrussLayout.Def("T1T2")!);
            _out.WriteLine($"parked two-hop R {rCane} {rOff:+0.000;-0.000} L AT1 {lOff:+0.000;-0.000}: place={placedNow} {p.Error} stand={p.LStake}");
            p.RollbackDeep(snap);
        }
        foreach (var lOff in new[] { 0.059, 0.075, 0.09 })
        {
            var snap = p.SaveDeep();
            if (!p.WalkStep("AM", 0.0, null, "AT1", lOff, null, "probe-park-hop2b")
                && !p.WalkStep("T1M", 0.0, null, "AT1", lOff, null, "probe-park-hop2b"))
            { _out.WriteLine($"parked hop2 to AT1 {lOff:+0.000;-0.000}: fail {p.Error}"); p.RollbackDeep(snap); continue; }
            var placedNow = p.BuildMember(BambooTrussLayout.Def("T1T2")!);
            _out.WriteLine($"parked hop2 place AT1 {lOff:+0.000;-0.000}: {placedNow} {p.Error} stand={p.LStake}");
            p.RollbackDeep(snap);
        }
        _out.WriteLine($"any AT1 landing under pose screen: {landed}");
        Assert.True(placed.Count == 3);
    }

    [Fact]
    public void Probe_BracedMdThenT1T2UnderPoseScreen()
    {
        if (Environment.GetEnvironmentVariable("MOTUS_BAMBOO_PROBE") != "1") return;
        BambooTrussMotion.UseCell(Cell);
        var p = new BambooTrussPlanner(Cell);
        Assert.True(p.Start(), p.Error);
        var runner = new BambooMoveRunner(p);
        foreach (var task in BambooTaskModel.ToCore(BambooTrussMotion.ShippedTasks()))
        {
            if (CoreTasks.ObjectOf(task) == "T1T2") break;
            Assert.True(runner.Run(task).Ok, p.Error);
        }
        var start = p.SaveDeep();
        var graph = BambooStructureGraph.FromLayout();
        var placed = p.PlacedIds.Where(x => !x.Contains('>')).ToList();
        var limits = new BambooFrameStability.Settings
        {
            TemporarySupports = new[] { "M", "T1", "T2" }.Select(n => new BambooFrameStability.TemporaryJointSupport(n, 1e6)).ToArray()
        };
        var body = new Motus.Geometry.TreeForwardKinematics(new Motus.Geometry.KinematicTree("body",
            new[] { new Motus.Geometry.KinematicLink("body") }, Array.Empty<Motus.Geometry.KinematicJoint>(), 0, Array.Empty<int>()));

        void ReportPlace(string id, List<string> installed)
        {
            var member = BambooTrussLayout.Def(id)!;
            var model = BambooFrameStability.Model(graph, installed.Select(graph.EdgeOf).ToArray(), limits);
            var (stages, before, _) = BambooFrameStability.BuildStages(installed, null, limits);
            var frame = StagedFrame.Prepare(model, stages).Stage(Math.Max(0, before));
            var on = p.ClampOn.StartsWith("placed-", StringComparison.Ordinal) ? p.ClampOn[7..] : p.ClampOn;
            if (!frame.Model.Members.Any(m => m.Id == on)) { _out.WriteLine($"  {id} place-ik stand={p.LStake} clamp={on} not in frame"); return; }
            var d = member.Place; var u = d.Axis;
            var best = double.PositiveInfinity; var nOk = 0; var nSol = 0; string bestMember = "";
            foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(member.Length))
            {
                var target = new Motus.Construction.BambooGripKinematics.GripTarget(d.X + o * u.X, d.Y + o * u.Y, d.Z + o * u.Z, u.X, u.Y, u.Z, "p");
                foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(
                    p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R,
                    p.BaseWorldNow, target, new[] { p.JointsNow }, 32))
                {
                    nSol++;
                    var a = frame.EvaluateMember(frame.SelfWeight!, on, 0).ReferenceFrame;
                    var b = frame.EvaluateMember(frame.SelfWeight!, on, 1).ReferenceFrame;
                    double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
                    var t = Math.Clamp(((p.ClampWorld[3] - a[3]) * dx + (p.ClampWorld[7] - a[7]) * dy + (p.ClampWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
                    var root = p.ClampGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                    var com = Motus.Construction.BambooGripKinematics.UniformCom(root, q);
                    var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z), new("body", limits.MassPerMetre * member.Length, d.X, d.Y, d.Z) };
                    var reference = frame.EvaluateMember(frame.SelfWeight!, on, t).ReferenceFrame;
                    var mount = new RobotAttachment(on, t, Motus.Construction.BambooGripKinematics.Mul(
                        Motus.Construction.BambooGripKinematics.Inv(reference), p.ClampWorld));
                    var eval = StructureMountedRobot.Evaluate(frame, body, masses, Array.Empty<double>(), mount);
                    var sMPa = eval.Solution!.MaxStressPa / 1e6;
                    if (sMPa < best) { best = sMPa; bestMember = eval.Solution.MaxStressMember ?? ""; }
                    if (sMPa <= 50) nOk++;
                }
            }
            _out.WriteLine($"  {id} place-ik stand={p.LStake} clamp={on} placeSol={nSol} under50={nOk} best={(double.IsFinite(best) ? best.ToString("F3") : "n/a")} MPa member={bestMember}");
        }

        void ReportKeys(string tag, List<string> prefix, string payloadId, string? afterRelease = null)
        {
            double peakS = 0, peakU = 0; string peakLabel = "";
            var now = prefix.ToList();
            var started = afterRelease is null;
            foreach (var key in p.Keys)
            {
                if (!started)
                {
                    if (key.ReleasedMember == afterRelease) { started = true; now.Add(afterRelease!); }
                    continue;
                }
                if (key.ReleasedMember is { } rel && !rel.Contains('>') && !now.Contains(rel)) now.Add(rel);
                var on = key.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true ? key.BaseOn[7..] : key.BaseOn;
                if (on is null || key.BaseWorld is null || !now.Contains(on)) continue;
                var modelK = BambooFrameStability.Model(graph, now.Select(graph.EdgeOf).ToArray(), limits);
                var (stagesK, beforeK, _) = BambooFrameStability.BuildStages(now, null, limits);
                var frameK = StagedFrame.Prepare(modelK, stagesK).Stage(Math.Max(0, beforeK));
                var a = frameK.EvaluateMember(frameK.SelfWeight!, on, 0).ReferenceFrame;
                var b = frameK.EvaluateMember(frameK.SelfWeight!, on, 1).ReferenceFrame;
                double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
                var t = Math.Clamp(((key.BaseWorld[3] - a[3]) * dx + (key.BaseWorld[7] - a[7]) * dy + (key.BaseWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
                var root = key.Base == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                var com = Motus.Construction.BambooGripKinematics.UniformCom(root, key.Q);
                var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z) };
                if (key.Hold == 1 && key.PayloadInRight is { } held)
                {
                    var jaw = Motus.Construction.BambooGripKinematics.Grippers(root, Motus.Construction.BambooGripKinematics.Identity(), key.Q).R;
                    var center = Motus.Construction.BambooGripKinematics.Pos(Motus.Construction.BambooGripKinematics.Mul(jaw, Motus.Geometry.Transforms.FromFrame(held)));
                    masses.Add(new LinkMass("body", limits.MassPerMetre * BambooTrussLayout.LengthOf(payloadId), center.X, center.Y, center.Z));
                }
                var reference = frameK.EvaluateMember(frameK.SelfWeight!, on, t).ReferenceFrame;
                var mount = new RobotAttachment(on, t, Motus.Construction.BambooGripKinematics.Mul(
                    Motus.Construction.BambooGripKinematics.Inv(reference), key.BaseWorld));
                var eval = StructureMountedRobot.Evaluate(frameK, body, masses, Array.Empty<double>(), mount);
                var sMPa = eval.Solution!.MaxStressPa / 1e6; var uMm = eval.Solution.MaxTranslationM * 1000;
                if (sMPa > peakS) { peakS = sMPa; peakLabel = $"{key.Label} on {on} t={t:F3} hold={key.Hold} member={eval.Solution.MaxStressMember}"; }
                peakU = Math.Max(peakU, uMm);
                if (sMPa > 49.5 || uMm > 4.5)
                    _out.WriteLine($"  {tag} {key.Label} on {on} t={t:F3} hold={key.Hold} stress={sMPa:F3} MPa u={uMm:F3} mm member={eval.Solution.MaxStressMember}");
            }
            _out.WriteLine($"{tag} peak {peakLabel} stress={peakS:F3} MPa u={peakU:F3} mm");
        }

        p.RollbackDeep(start);
        var mdLand = BambooTrussMotion.LandStep(p, "MD", _out.WriteLine);
        _out.WriteLine($"unscreened MD land: {mdLand.Ok} {mdLand.Note} stand={p.LStake}");
        if (mdLand.Ok)
        {
            ReportPlace("MD", placed);
            var mdBuilt = p.BuildMember(BambooTrussLayout.Def("MD")!);
            _out.WriteLine($"unscreened MD build: {mdBuilt} {p.Error} stand={p.LStake}");
            if (mdBuilt)
            {
                ReportKeys("unscreened MD", placed, "MD");
                var afterMd = placed.Append("MD").ToList();
                var t1Land = BambooTrussMotion.LandStep(p, "T1T2", _out.WriteLine);
                _out.WriteLine($"unscreened T1T2 after MD land: {t1Land.Ok} {t1Land.Note} stand={p.LStake}");
                ReportPlace("T1T2", afterMd);
                var t1Built = p.BuildMember(BambooTrussLayout.Def("T1T2")!);
                _out.WriteLine($"unscreened T1T2 after MD build: {t1Built} {p.Error} stand={p.LStake}");
                if (t1Built) ReportKeys("unscreened T1T2 after MD", placed, "T1T2", "MD");
            }
        }

        p.RollbackDeep(start);
        var cache = new BambooBuildSearch.StructuralPoseCache();
        p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, null, p, q, hold, limits, cache);
        var enteredAm = p.WalkStep("AT1", -0.06, null, "AM", -0.059, null, "probe-am");
        _out.WriteLine($"pose-screen enter AM: {enteredAm} {p.Error} stand={p.LStake}");
        if (enteredAm)
        {
            foreach (var (rCane, rOff, lCane, lOff) in new[]
            {
                ("AM", 0.0, "T1M", -0.09), ("AM", -0.04, "T1M", -0.09), ("AM", 0.0, "T1M", 0.0),
                ("AT1", -0.02, "T1M", -0.09), ("AT1", -0.08, "T1M", 0.0), ("T1M", 0.0, "AT1", 0.09),
                ("AM", 0.0, "AT1", 0.09), ("AT1", -0.08, "AT1", 0.09), ("T1M", -0.04, "AM", -0.059)
            })
            {
                var snap = p.SaveDeep();
                var ok = p.WalkStep(rCane, rOff, null, lCane, lOff, null, "probe-from-am");
                _out.WriteLine($"  pose-screen from AM walk R {rCane} {rOff:+0.000;-0.000} L {lCane} {lOff:+0.000;-0.000}: {ok} {p.Error} stand={p.LStake}");
                if (ok)
                {
                    ReportPlace("MD", placed);
                    ReportPlace("T1T2", placed);
                }
                p.RollbackDeep(snap);
            }
            cache = new BambooBuildSearch.StructuralPoseCache();
            p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, "MD", p, q, hold, limits, cache);
            var mdScreenLand = BambooTrussMotion.LandStep(p, "MD", _out.WriteLine);
            _out.WriteLine($"pose-screen MD land from AM: {mdScreenLand.Ok} {mdScreenLand.Note} {p.Error} stand={p.LStake}");
            if (mdScreenLand.Ok)
            {
                ReportPlace("MD", placed);
                var mdOk = p.BuildMember(BambooTrussLayout.Def("MD")!);
                _out.WriteLine($"pose-screen MD build from AM: {mdOk} {p.Error} stand={p.LStake}");
                if (mdOk)
                {
                    ReportKeys("pose-screen MD", placed, "MD");
                    var afterMd = placed.Append("MD").ToList();
                    cache = new BambooBuildSearch.StructuralPoseCache();
                    p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, afterMd, "T1T2", p, q, hold, limits, cache);
                    var t1Screen = BambooTrussMotion.LandStep(p, "T1T2", _out.WriteLine);
                    var t1Ok = t1Screen.Ok && p.BuildMember(BambooTrussLayout.Def("T1T2")!);
                    _out.WriteLine($"pose-screen T1T2 after MD: land={t1Screen.Ok} build={t1Ok} {t1Screen.Note} {p.Error} stand={p.LStake}");
                    if (t1Ok) ReportKeys("pose-screen T1T2 after MD", placed, "T1T2", "MD");
                }
            }
        }

        p.StructurePoseOk = null;
        p.RollbackDeep(start);
        cache = new BambooBuildSearch.StructuralPoseCache();
        p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, "MD", p, q, hold, limits, cache);
        var mdFromPrefix = BambooTrussMotion.LandStep(p, "MD", _out.WriteLine);
        _out.WriteLine($"pose-screen MD land from prefix: {mdFromPrefix.Ok} {mdFromPrefix.Note} {p.Error} stand={p.LStake}");
        Assert.True(placed.Count == 3);
    }

    [Fact]
    public void Probe_T1T2_ReachAndStressFromPrefix()
    {
        if (Environment.GetEnvironmentVariable("MOTUS_BAMBOO_PROBE") != "1") return;
        BambooTrussMotion.UseCell(Cell);
        var p = new BambooTrussPlanner(Cell);
        Assert.True(p.Start(), p.Error);
        var runner = new BambooMoveRunner(p);
        foreach (var task in BambooTaskModel.ToCore(BambooTrussMotion.ShippedTasks()))
        {
            if (CoreTasks.ObjectOf(task) == "T1T2") break;
            var step = runner.Run(task);
            Assert.True(step.Ok, step.Note ?? p.Error);
        }
        _out.WriteLine($"prefix stand L={p.LStake} placed={string.Join(",", p.PlacedIds)} clamp={p.ClampOn}");
        var member = BambooTrussLayout.Def("T1T2")!;
        var start = p.SaveDeep();
        var direct = p.BuildMember(member);
        _out.WriteLine($"direct T1T2 from {p.LStake}: {direct} {p.Error}");
        p.RollbackDeep(start);

        var supports = new[] { "M", "T1", "T2" }.Select(n => new BambooFrameStability.TemporaryJointSupport(n, 1e6)).ToArray();
        var demand = new BambooFrameStability.Settings { TemporarySupports = supports, MaxDeflectionM = 1.0, MaxStressPa = 1e12 };
        var graph = BambooStructureGraph.FromLayout();
        var placed = p.PlacedIds.ToList();
        var model = BambooFrameStability.Model(graph, placed.Select(graph.EdgeOf).ToArray(), demand);
        var (stages, before, _) = BambooFrameStability.BuildStages(placed, null, demand);
        var frame = StagedFrame.Prepare(model, stages).Stage(before);
        var body = new Motus.Geometry.TreeForwardKinematics(new Motus.Geometry.KinematicTree("body",
            new[] { new Motus.Geometry.KinematicLink("body") }, Array.Empty<Motus.Geometry.KinematicJoint>(), 0, Array.Empty<int>()));

        void ReportStand(string tag)
        {
            var store = member.Store; var d = member.Place; var u = d.Axis;
            var stock = BambooTrussLayout.StockGraspOffsetsFor(member.Length).Count(o =>
                Motus.Construction.BambooGripKinematics.SolveGrip(
                    p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R,
                    p.BaseWorldNow, Motus.Construction.BambooGripKinematics.OnStrut(store, o, "s"), new[] { p.JointsNow }, 8).Count > 0);
            var place = BambooTrussLayout.StockGraspOffsetsFor(member.Length).Count(o =>
                Motus.Construction.BambooGripKinematics.SolveGrip(
                    p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R,
                    p.BaseWorldNow, new Motus.Construction.BambooGripKinematics.GripTarget(d.X + o * u.X, d.Y + o * u.Y, d.Z + o * u.Z, u.X, u.Y, u.Z, "p"),
                    new[] { p.JointsNow }, 8).Count > 0);
            var on = p.ClampOn.StartsWith("placed-", StringComparison.Ordinal) ? p.ClampOn[7..] : p.ClampOn;
            var stress = "";
            if (frame.Model.Members.Any(m => m.Id == on))
            {
                var a = frame.EvaluateMember(frame.SelfWeight!, on, 0).ReferenceFrame;
                var b = frame.EvaluateMember(frame.SelfWeight!, on, 1).ReferenceFrame;
                double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
                var t = Math.Clamp(((p.ClampWorld[3] - a[3]) * dx + (p.ClampWorld[7] - a[7]) * dy + (p.ClampWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
                var root = p.ClampGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                var com = Motus.Construction.BambooGripKinematics.UniformCom(root, p.JointsNow);
                var masses = new List<LinkMass> { new("body", demand.RobotMassKg, com.X, com.Y, com.Z) };
                var reference = frame.EvaluateMember(frame.SelfWeight!, on, t).ReferenceFrame;
                var mount = new RobotAttachment(on, t, Motus.Construction.BambooGripKinematics.Mul(
                    Motus.Construction.BambooGripKinematics.Inv(reference), p.ClampWorld));
                var eval = StructureMountedRobot.Evaluate(frame, body, masses, Array.Empty<double>(), mount);
                stress = $" t={t:F3} stress={eval.Solution!.MaxStressPa / 1e6:F3} MPa u={eval.Solution.MaxTranslationM * 1000:F3} mm";
            }
            var snap = p.SaveDeep();
            var built = p.BuildMember(member);
            _out.WriteLine($"{tag}: stand={p.LStake} stockIK={stock} placeIK={place} build={built} {p.Error}{stress}");
            p.RollbackDeep(snap);
        }

        ReportStand("start");
        foreach (var f in new[] { 0.0, 0.5, 0.66, 0.75, 1.0, -0.5 })
        {
            p.RollbackDeep(start);
            if (!p.Brachiate("placed-AM", "AT1", f, cycle: "probe-brachiate"))
            { _out.WriteLine($"brachiate R AM → AT1 f={f:+0.00;-0.00}: FAIL {p.Error}"); continue; }
            ReportStand($"brachiate R AM → AT1 f={f:+0.00;-0.00}");
        }
        foreach (var relay in new[] { "T1T2>M/z+", "T1T2>A/z+", "T1T2>T1/z+" })
        {
            p.RollbackDeep(start);
            var park = BambooTrussLayout.Def(relay);
            if (park is null) { _out.WriteLine($"park {relay}: unknown"); continue; }
            var parked = p.BuildMember(park);
            _out.WriteLine($"park {relay} from anchor-A: {parked} {p.Error} stand={p.LStake}");
            if (!parked) continue;
            foreach (var f in new[] { 0.0, 0.5, 0.66, 0.75, 1.0 })
            {
                var afterPark = p.SaveDeep();
                if (!p.Brachiate("placed-AM", "AT1", f, cycle: "probe-brachiate"))
                { _out.WriteLine($"  after park brachiate AT1 f={f:+0.00;-0.00}: FAIL {p.Error}"); p.RollbackDeep(afterPark); continue; }
                ReportStand($"  after park {relay} brachiate AT1 f={f:+0.00;-0.00}");
                var placedNow = p.BuildMember(member);
                _out.WriteLine($"  after park {relay} brachiate AT1 f={f:+0.00;-0.00}: place={placedNow} {p.Error} stand={p.LStake}");
                p.RollbackDeep(afterPark);
            }
            foreach (var lOff in new[] { 0.0, 0.059, 0.09 })
            {
                var afterPark = p.SaveDeep();
                if (!p.WalkStep("AT1", -0.08, null, "AT1", lOff, null, "probe-park-walk"))
                { _out.WriteLine($"  after park walk L AT1 {lOff:+0.000;-0.000}: FAIL {p.Error}"); p.RollbackDeep(afterPark); continue; }
                var placedNow = p.BuildMember(member);
                _out.WriteLine($"  after park {relay} walk L AT1 {lOff:+0.000;-0.000}: place={placedNow} {p.Error} stand={p.LStake}");
                p.RollbackDeep(afterPark);
            }
        }
        p.RollbackDeep(start);
        var parkA = BambooTrussLayout.Def("T1T2>A/z+")!;
        Assert.True(p.BuildMember(parkA), p.Error);
        Assert.True(p.WalkStep("AT1", -0.08, null, "AT1", 0.09, null, "probe-success"), p.Error);
        var placedOk = p.BuildMember(member);
        _out.WriteLine($"replay park A/z+ then L AT1 +0.090 then place: {placedOk} {p.Error}");
        var keys = p.Keys;
        var limits = new BambooFrameStability.Settings { TemporarySupports = supports };
        var graph2 = BambooStructureGraph.FromLayout();
        double peakS = 0, peakU = 0; string peakLabel = "";
        for (var i = 0; i < keys.Count; i++)
        {
            var key = keys[i];
            var on = key.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true ? key.BaseOn[7..] : key.BaseOn;
            if (on != "AT1" || key.BaseWorld is null) continue;
            var after = keys.Take(i + 1).Any(k => k.ReleasedMember == "T1T2");
            var installed = after ? placed.Append("T1T2").ToList() : placed;
            var modelK = BambooFrameStability.Model(graph2, installed.Select(graph2.EdgeOf).ToArray(), limits);
            var (stagesK, beforeK, afterK) = BambooFrameStability.BuildStages(placed, after ? "T1T2" : null, limits);
            var frameK = StagedFrame.Prepare(modelK, stagesK).Stage(after ? afterK : Math.Max(0, beforeK));
            var a = frameK.EvaluateMember(frameK.SelfWeight!, "AT1", 0).ReferenceFrame;
            var b = frameK.EvaluateMember(frameK.SelfWeight!, "AT1", 1).ReferenceFrame;
            double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
            var t = Math.Clamp(((key.BaseWorld[3] - a[3]) * dx + (key.BaseWorld[7] - a[7]) * dy + (key.BaseWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
            var root = key.Base == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
            var com = Motus.Construction.BambooGripKinematics.UniformCom(root, key.Q);
            var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z) };
            if (key.Hold == 1 && key.PayloadInRight is { } held)
            {
                var jaw = Motus.Construction.BambooGripKinematics.Grippers(root, Motus.Construction.BambooGripKinematics.Identity(), key.Q).R;
                var center = Motus.Construction.BambooGripKinematics.Pos(Motus.Construction.BambooGripKinematics.Mul(jaw, Motus.Geometry.Transforms.FromFrame(held)));
                masses.Add(new LinkMass("body", limits.MassPerMetre * member.Length, center.X, center.Y, center.Z));
            }
            var reference = frameK.EvaluateMember(frameK.SelfWeight!, "AT1", t).ReferenceFrame;
            var mount = new RobotAttachment("AT1", t, Motus.Construction.BambooGripKinematics.Mul(
                Motus.Construction.BambooGripKinematics.Inv(reference), key.BaseWorld));
            var eval = StructureMountedRobot.Evaluate(frameK, body, masses, Array.Empty<double>(), mount);
            var sMPa = eval.Solution!.MaxStressPa / 1e6; var uMm = eval.Solution.MaxTranslationM * 1000;
            if (sMPa > peakS) { peakS = sMPa; peakLabel = $"k{i} {key.Label} t={t:F3} hold={key.Hold}"; }
            peakU = Math.Max(peakU, uMm);
            if (sMPa > 49.5 || uMm > 4.5)
                _out.WriteLine($"  key k{i} {key.Label} t={t:F3} hold={key.Hold} stress={sMPa:F3} MPa u={uMm:F3} mm");
        }
        _out.WriteLine($"replay peak {peakLabel} stress={peakS:F3} MPa u={peakU:F3} mm");
        p.RollbackDeep(start);
        Assert.True(p.WalkStep("AT1", -0.08, null, "AT1", 0.0, null, "probe-mid"), p.Error);
        var midOk = p.BuildMember(member);
        _out.WriteLine($"midspan stock place: {midOk} {p.Error}");
        peakS = 0; peakLabel = "";
        keys = p.Keys;
        for (var i = 0; i < keys.Count; i++)
        {
            var key = keys[i];
            var on = key.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true ? key.BaseOn[7..] : key.BaseOn;
            if (on != "AT1" || key.BaseWorld is null) continue;
            var after = keys.Take(i + 1).Any(k => k.ReleasedMember == "T1T2");
            var installed = after ? placed.Append("T1T2").ToList() : placed;
            var modelK = BambooFrameStability.Model(graph2, installed.Select(graph2.EdgeOf).ToArray(), limits);
            var (stagesK, beforeK, afterK) = BambooFrameStability.BuildStages(placed, after ? "T1T2" : null, limits);
            var frameK = StagedFrame.Prepare(modelK, stagesK).Stage(after ? afterK : Math.Max(0, beforeK));
            var a = frameK.EvaluateMember(frameK.SelfWeight!, "AT1", 0).ReferenceFrame;
            var b = frameK.EvaluateMember(frameK.SelfWeight!, "AT1", 1).ReferenceFrame;
            double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
            var t = Math.Clamp(((key.BaseWorld[3] - a[3]) * dx + (key.BaseWorld[7] - a[7]) * dy + (key.BaseWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
            var root = key.Base == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
            var com = Motus.Construction.BambooGripKinematics.UniformCom(root, key.Q);
            var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z) };
            if (key.Hold == 1 && key.PayloadInRight is { } held)
            {
                var jaw = Motus.Construction.BambooGripKinematics.Grippers(root, Motus.Construction.BambooGripKinematics.Identity(), key.Q).R;
                var center = Motus.Construction.BambooGripKinematics.Pos(Motus.Construction.BambooGripKinematics.Mul(jaw, Motus.Geometry.Transforms.FromFrame(held)));
                masses.Add(new LinkMass("body", limits.MassPerMetre * member.Length, center.X, center.Y, center.Z));
            }
            var reference = frameK.EvaluateMember(frameK.SelfWeight!, "AT1", t).ReferenceFrame;
            var mount = new RobotAttachment("AT1", t, Motus.Construction.BambooGripKinematics.Mul(
                Motus.Construction.BambooGripKinematics.Inv(reference), key.BaseWorld));
            var eval = StructureMountedRobot.Evaluate(frameK, body, masses, Array.Empty<double>(), mount);
            var sMPa = eval.Solution!.MaxStressPa / 1e6;
            if (sMPa > peakS) { peakS = sMPa; peakLabel = $"k{i} {key.Label} t={t:F3} hold={key.Hold}"; }
            if (sMPa > 49.5)
                _out.WriteLine($"  mid k{i} {key.Label} t={t:F3} hold={key.Hold} stress={sMPa:F3} MPa");
        }
        _out.WriteLine($"midspan peak {peakLabel} stress={peakS:F3} MPa");
        BambooTrussMotion.PlanCache? cached = null;
        using (var stream = typeof(BambooTrussMotion).Assembly.GetManifestResourceStream(BambooTrussMotion.DefaultPlanResource))
        {
            if (stream is not null)
                cached = System.Text.Json.JsonSerializer.Deserialize<BambooTrussMotion.PlanCache>(stream);
        }
        if (cached is { Keys.Count: > 0 })
        {
            var cycle = cached.Cycles.Single(c => c.MemberId == "T1T2");
            double cMax = 0, cFirst = 0; string cMaxLabel = "", cFirstLabel = "";
            var placedC = new List<string> { "AT1", "T1M", "AM" };
            for (var i = cycle.FirstKey; i <= cycle.LastKey; i++)
            {
                var key = cached.Keys[i];
                var on = key.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true ? key.BaseOn[7..] : key.BaseOn;
                if (on != "AT1" || key.BaseWorld is null) continue;
                var after = cached.Keys.Take(i + 1).Any(k => k.ReleasedMember == "T1T2");
                var installed = after ? placedC.Append("T1T2").ToList() : placedC;
                var modelK = BambooFrameStability.Model(graph2, installed.Select(graph2.EdgeOf).ToArray(), limits);
                var (stagesK, beforeK, afterK) = BambooFrameStability.BuildStages(placedC, after ? "T1T2" : null, limits);
                var frameK = StagedFrame.Prepare(modelK, stagesK).Stage(after ? afterK : Math.Max(0, beforeK));
                var a = frameK.EvaluateMember(frameK.SelfWeight!, "AT1", 0).ReferenceFrame;
                var b = frameK.EvaluateMember(frameK.SelfWeight!, "AT1", 1).ReferenceFrame;
                double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
                var t = Math.Clamp(((key.BaseWorld[3] - a[3]) * dx + (key.BaseWorld[7] - a[7]) * dy + (key.BaseWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
                var root = key.Base == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                var com = Motus.Construction.BambooGripKinematics.UniformCom(root, key.Q);
                var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z) };
                if (key.Hold == 1 && key.PayloadInRight is { } held)
                {
                    var jaw = Motus.Construction.BambooGripKinematics.Grippers(root, Motus.Construction.BambooGripKinematics.Identity(), key.Q).R;
                    var center = Motus.Construction.BambooGripKinematics.Pos(Motus.Construction.BambooGripKinematics.Mul(jaw, Motus.Geometry.Transforms.FromFrame(held)));
                    masses.Add(new LinkMass("body", limits.MassPerMetre * member.Length, center.X, center.Y, center.Z));
                }
                var reference = frameK.EvaluateMember(frameK.SelfWeight!, "AT1", t).ReferenceFrame;
                var mount = new RobotAttachment("AT1", t, Motus.Construction.BambooGripKinematics.Mul(
                    Motus.Construction.BambooGripKinematics.Inv(reference), key.BaseWorld));
                var eval = StructureMountedRobot.Evaluate(frameK, body, masses, Array.Empty<double>(), mount);
                var sMPa = eval.Solution!.MaxStressPa / 1e6;
                if (cFirst == 0 && sMPa > 50) { cFirst = sMPa; cFirstLabel = $"k{i} {key.Label} t={t:F3} hold={key.Hold}"; }
                if (sMPa > cMax) { cMax = sMPa; cMaxLabel = $"k{i} {key.Label} t={t:F3} hold={key.Hold}"; }
                if (sMPa > 49.5)
                    _out.WriteLine($"  cached k{i} {key.Label} t={t:F3} hold={key.Hold} stress={sMPa:F3} MPa");
            }
            _out.WriteLine($"cached first-over {cFirstLabel} {cFirst:F3} MPa; max {cMaxLabel} {cMax:F3} MPa");
        }
        else _out.WriteLine("cached plan unavailable");
        foreach (var lOff in new[] { 0.0, 0.03, 0.045, 0.059, 0.075, 0.09 })
        {
            p.RollbackDeep(start);
            if (!p.WalkStep("AT1", -0.08, null, "AT1", lOff, null, "probe-ik"))
            { _out.WriteLine($"ik-stand L AT1 {lOff:+0.000;-0.000}: walk FAIL {p.Error}"); continue; }
            var landed = p.SaveDeep();
            foreach (var lSol in new[] { -1, 0, 1, 2, 3 })
            {
            if (lSol >= 0)
            {
                p.RollbackDeep(landed);
                if (!p.HandOverHand("placed-AT1", "AT1", lOff / (member.Length / 2 - 0.03), lSol, "probe-roll"))
                { _out.WriteLine($"ik-stand L AT1 {lOff:+0.000;-0.000} roll {lSol}: FAIL {p.Error}"); continue; }
            }
            var d = member.Place; var u = d.Axis;
            var best = double.PositiveInfinity; var nOk = 0; var nSol = 0;
            foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(member.Length))
            {
                var target = new Motus.Construction.BambooGripKinematics.GripTarget(d.X + o * u.X, d.Y + o * u.Y, d.Z + o * u.Z, u.X, u.Y, u.Z, "p");
                foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(
                    Motus.Construction.BambooGripKinematics.Gripper.L, p.BaseWorldNow, target, new[] { p.JointsNow }, 48))
                {
                    nSol++;
                    var a = frame.EvaluateMember(frame.SelfWeight!, "AT1", 0).ReferenceFrame;
                    var b = frame.EvaluateMember(frame.SelfWeight!, "AT1", 1).ReferenceFrame;
                    double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
                    var t = Math.Clamp(((p.ClampWorld[3] - a[3]) * dx + (p.ClampWorld[7] - a[7]) * dy + (p.ClampWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
                    var com = Motus.Construction.BambooGripKinematics.UniformCom(Motus.Construction.BambooGripKinematics.Gripper.L, q);
                    var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z) };
                    masses.Add(new LinkMass("body", limits.MassPerMetre * member.Length, d.X, d.Y, d.Z));
                    var reference = frame.EvaluateMember(frame.SelfWeight!, "AT1", t).ReferenceFrame;
                    var mount = new RobotAttachment("AT1", t, Motus.Construction.BambooGripKinematics.Mul(
                        Motus.Construction.BambooGripKinematics.Inv(reference), p.ClampWorld));
                    var eval = StructureMountedRobot.Evaluate(frame, body, masses, Array.Empty<double>(), mount);
                    var sMPa = eval.Solution!.MaxStressPa / 1e6;
                    if (sMPa < best) best = sMPa;
                    if (sMPa <= 50) nOk++;
                }
            }
            _out.WriteLine($"ik-stand L AT1 {lOff:+0.000;-0.000} roll {lSol}: placeSol={nSol} under50={nOk} best={best:F3} MPa");
            }
        }
        foreach (var id in new[] { "MT2", "MD" })
        {
            p.RollbackDeep(start);
            var next = BambooTrussLayout.Def(id)!;
            var directNext = p.BuildMember(next);
            _out.WriteLine($"direct {id} from prefix: {directNext} {p.Error} stand={p.LStake}");
            if (directNext) continue;
            p.RollbackDeep(start);
            var land = BambooTrussMotion.LandStep(p, id, null);
            _out.WriteLine($"land {id} from prefix: {land.Ok} {land.Note}");
            if (!land.Ok) continue;
            var builtNext = p.BuildMember(next);
            _out.WriteLine($"build {id} after land: {builtNext} {p.Error} stand={p.LStake}");
            if (!builtNext) continue;
            var afterPlaced = p.PlacedIds.Where(x => !x.Contains('>')).ToList();
            var afterModel = BambooFrameStability.Model(graph, afterPlaced.Select(graph.EdgeOf).ToArray(), limits);
            var (afterStages, afterBefore, _) = BambooFrameStability.BuildStages(afterPlaced, null, limits);
            var afterFrame = StagedFrame.Prepare(afterModel, afterStages).Stage(afterBefore);
            var t1 = BambooTrussMotion.LandStep(p, "T1T2", null);
            _out.WriteLine($"  then land T1T2: {t1.Ok} {t1.Note} stand={p.LStake}");
            if (!t1.Ok && p.LStake.StartsWith("placed-", StringComparison.Ordinal))
            {
                foreach (var lOff in new[] { 0.0, 0.059, 0.09 })
                {
                    if (p.WalkStep("AT1", -0.08, null, "AT1", lOff, null, "probe-later") ||
                        p.WalkStep("T1M", 0.0, null, "AT1", lOff, null, "probe-later") ||
                        p.WalkStep("AM", 0.0, null, "AT1", lOff, null, "probe-later"))
                    { t1 = (true, true, $"walked to AT1 {lOff}"); break; }
                }
            }
            {
                var on = p.ClampOn.StartsWith("placed-", StringComparison.Ordinal) ? p.ClampOn[7..] : p.ClampOn;
                var d = member.Place; var u = d.Axis;
                var best = double.PositiveInfinity; var nOk = 0; var nSol = 0; string bestMember = "";
                foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(member.Length))
                {
                    var target = new Motus.Construction.BambooGripKinematics.GripTarget(d.X + o * u.X, d.Y + o * u.Y, d.Z + o * u.Z, u.X, u.Y, u.Z, "p");
                    foreach (var q in Motus.Construction.BambooGripKinematics.SolveGrip(
                        Motus.Construction.BambooGripKinematics.Gripper.L, p.BaseWorldNow, target, new[] { p.JointsNow }, 32))
                    {
                        nSol++;
                        var a = afterFrame.EvaluateMember(afterFrame.SelfWeight!, on, 0).ReferenceFrame;
                        var b = afterFrame.EvaluateMember(afterFrame.SelfWeight!, on, 1).ReferenceFrame;
                        double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
                        var t = Math.Clamp(((p.ClampWorld[3] - a[3]) * dx + (p.ClampWorld[7] - a[7]) * dy + (p.ClampWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
                        var com = Motus.Construction.BambooGripKinematics.UniformCom(Motus.Construction.BambooGripKinematics.Gripper.L, q);
                        var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z), new("body", limits.MassPerMetre * member.Length, d.X, d.Y, d.Z) };
                        var reference = afterFrame.EvaluateMember(afterFrame.SelfWeight!, on, t).ReferenceFrame;
                        var mount = new RobotAttachment(on, t, Motus.Construction.BambooGripKinematics.Mul(
                            Motus.Construction.BambooGripKinematics.Inv(reference), p.ClampWorld));
                        var eval = StructureMountedRobot.Evaluate(afterFrame, body, masses, Array.Empty<double>(), mount);
                        var sMPa = eval.Solution!.MaxStressPa / 1e6;
                        if (sMPa < best) { best = sMPa; bestMember = eval.Solution.MaxStressMember ?? ""; }
                        if (sMPa <= 50) nOk++;
                    }
                }
                _out.WriteLine($"  T1T2 after {id}: stand={p.LStake} placeSol={nSol} under50={nOk} best={best:F3} MPa member={bestMember}");
            }
            if (id == "MD")
            {
                var t1Built = p.BuildMember(member);
                _out.WriteLine($"  build T1T2 after MD: {t1Built} {p.Error} stand={p.LStake}");
                if (t1Built)
                {
                    var seqPlaced = new List<string> { "AT1", "T1M", "AM" };
                    double seqMax = 0, seqU = 0; string seqLabel = "";
                    foreach (var key in p.Keys)
                    {
                        var on = key.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true ? key.BaseOn[7..] : key.BaseOn;
                        if (on is null || key.BaseWorld is null || !seqPlaced.Concat(new[] { "MD", "T1T2" }).Contains(on)) continue;
                        if (key.ReleasedMember == "MD") seqPlaced.Add("MD");
                        if (key.ReleasedMember == "T1T2") seqPlaced.Add("T1T2");
                        if (!seqPlaced.Contains(on)) continue;
                        var modelK = BambooFrameStability.Model(graph, seqPlaced.Select(graph.EdgeOf).ToArray(), limits);
                        var frameK = PreparedFrame.Prepare(modelK);
                        var a = frameK.EvaluateMember(frameK.SelfWeight!, on, 0).ReferenceFrame;
                        var b = frameK.EvaluateMember(frameK.SelfWeight!, on, 1).ReferenceFrame;
                        double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
                        var t = Math.Clamp(((key.BaseWorld[3] - a[3]) * dx + (key.BaseWorld[7] - a[7]) * dy + (key.BaseWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
                        var root = key.Base == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                        var com = Motus.Construction.BambooGripKinematics.UniformCom(root, key.Q);
                        var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z) };
                        if (key.Hold == 1 && key.PayloadInRight is { } held)
                        {
                            var jaw = Motus.Construction.BambooGripKinematics.Grippers(root, Motus.Construction.BambooGripKinematics.Identity(), key.Q).R;
                            var center = Motus.Construction.BambooGripKinematics.Pos(Motus.Construction.BambooGripKinematics.Mul(jaw, Motus.Geometry.Transforms.FromFrame(held)));
                            var payloadLen = key.Label.StartsWith("MD", StringComparison.Ordinal) ? BambooTrussLayout.LengthOf("MD") : member.Length;
                            masses.Add(new LinkMass("body", limits.MassPerMetre * payloadLen, center.X, center.Y, center.Z));
                        }
                        var reference = frameK.EvaluateMember(frameK.SelfWeight!, on, t).ReferenceFrame;
                        var mount = new RobotAttachment(on, t, Motus.Construction.BambooGripKinematics.Mul(
                            Motus.Construction.BambooGripKinematics.Inv(reference), key.BaseWorld));
                        var eval = StructureMountedRobot.Evaluate(frameK, body, masses, Array.Empty<double>(), mount);
                        var sMPa = eval.Solution!.MaxStressPa / 1e6; var uMm = eval.Solution.MaxTranslationM * 1000;
                        if (sMPa > seqMax) { seqMax = sMPa; seqLabel = $"{key.Label} on {on} t={t:F3} hold={key.Hold} member={eval.Solution.MaxStressMember}"; }
                        seqU = Math.Max(seqU, uMm);
                        if (sMPa > 49.5 || uMm > 4.5)
                            _out.WriteLine($"  seq {key.Label} on {on} t={t:F3} hold={key.Hold} stress={sMPa:F3} MPa u={uMm:F3} mm member={eval.Solution.MaxStressMember}");
                    }
                    _out.WriteLine($"  MD-then-T1T2 peak {seqLabel} stress={seqMax:F3} MPa u={seqU:F3} mm");
                }
            }
        }
        p.RollbackDeep(start);
        var screenPlaced = placed.ToList();
        var screenCache = new BambooBuildSearch.StructuralPoseCache();
        p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, screenPlaced, "MD", p, q, hold, limits, screenCache);
        var mdLand = BambooTrussMotion.LandStep(p, "MD", _out.WriteLine);
        _out.WriteLine($"pose-screen MD land: {mdLand.Ok} {mdLand.Note} {p.Error}");
        var mdBuilt = mdLand.Ok && p.BuildMember(BambooTrussLayout.Def("MD")!);
        _out.WriteLine($"pose-screen MD build: {mdBuilt} {p.Error} stand={p.LStake}");
        if (mdBuilt) screenPlaced.Add("MD");
        screenCache = new BambooBuildSearch.StructuralPoseCache();
        p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, screenPlaced, "T1T2", p, q, hold, limits, screenCache);
        var t1Land = mdBuilt && BambooTrussMotion.LandStep(p, "T1T2", _out.WriteLine).Ok;
        _out.WriteLine($"pose-screen T1T2 land: {t1Land} {p.Error} stand={p.LStake}");
        var t1Place = t1Land && p.BuildMember(member);
        _out.WriteLine($"pose-screen T1T2 build: {t1Place} {p.Error} stand={p.LStake}");
        p.StructurePoseOk = null;
        p.RollbackDeep(start);
        screenCache = new BambooBuildSearch.StructuralPoseCache();
        p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, null, p, q, hold, limits, screenCache);
        foreach (var (rCane, rOff, lCane, lOff) in new[]
        {
            ("AT1", -0.08, "AT1", 0.0), ("AT1", -0.02, "T1M", -0.09), ("AT1", -0.06, "AM", -0.059),
            ("AM", -0.08, "AM", 0.0), ("AM", -0.04, "T1M", 0.0), ("AM", 0.0, "AT1", 0.09),
            ("T1M", -0.08, "T1M", 0.0), ("T1M", 0.0, "AM", 0.0), ("T1M", 0.04, "AT1", 0.09)
        })
        {
            p.RollbackDeep(start);
            var ok = p.WalkStep(rCane, rOff, null, lCane, lOff, null, "probe-screen-walk");
            _out.WriteLine($"pose-screen walk R {rCane} {rOff:+0.000;-0.000} L {lCane} {lOff:+0.000;-0.000}: {ok} {p.Error} stand={p.LStake}");
        }
        p.RollbackDeep(start);
        screenCache = new BambooBuildSearch.StructuralPoseCache();
        p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, null, p, q, hold, limits, screenCache);
        var amWalk = p.WalkStep("AT1", -0.06, null, "AM", -0.059, null, "probe-am");
        _out.WriteLine($"pose-screen enter AM: {amWalk} {p.Error} stand={p.LStake}");
        if (amWalk)
        {
            foreach (var id in new[] { "MD", "MT2", "T1T2" })
            {
                var snap = p.SaveDeep();
                screenCache = new BambooBuildSearch.StructuralPoseCache();
                p.StructurePoseOk = (q, hold) => BambooBuildSearch.PoseWithinStructuralLimits(graph, placed, id, p, q, hold, limits, screenCache);
                var built = p.BuildMember(BambooTrussLayout.Def(id)!);
                _out.WriteLine($"  from AM pose-screen build {id}: {built} {p.Error}");
                if (!built)
                {
                    p.RollbackDeep(snap);
                    var land = BambooTrussMotion.LandStep(p, id, _out.WriteLine);
                    built = land.Ok && p.BuildMember(BambooTrussLayout.Def(id)!);
                    _out.WriteLine($"  from AM pose-screen land+build {id}: {built} {land.Note} {p.Error} stand={p.LStake}");
                }
                p.RollbackDeep(snap);
            }
        }
        p.StructurePoseOk = null;
        p.RollbackDeep(start);
        p.RollbackDeep(start);
        foreach (var (rCane, rOff, lCane, lOff) in new[]
        {
            ("AT1", -0.08, "T1M", 0.0), ("AT1", -0.04, "T1M", 0.0), ("AM", -0.08, "T1M", 0.0),
            ("AT1", -0.08, "AM", 0.0), ("AT1", -0.08, "AM", 0.03), ("AT1", -0.08, "AM", 0.059),
            ("AM", -0.08, "AT1", 0.059), ("AM", -0.08, "AT1", 0.09), ("T1M", 0.0, "AT1", 0.059),
            ("AT1", -0.08, "AT1", 0.059), ("AT1", -0.08, "AT1", 0.09), ("AT1", 0.0, "AT1", 0.059),
            ("AT1", 0.04, "AT1", 0.059), ("AT1", 0.06, "AT1", 0.09)
        })
        {
            p.RollbackDeep(start);
            if (!p.WalkStep(rCane, rOff, null, lCane, lOff, null, "probe"))
            { _out.WriteLine($"walk R {rCane} {rOff:+0.000;-0.000} L {lCane} {lOff:+0.000;-0.000}: FAIL {p.Error}"); continue; }
            ReportStand($"walk R {rCane} {rOff:+0.000;-0.000} L {lCane} {lOff:+0.000;-0.000}");
            if (lCane != "AT1")
            {
                var mid = p.SaveDeep();
                foreach (var (r2, o2, l2, f2) in new[] { ("T1M", 0.0, "AT1", 0.059), ("T1M", 0.04, "AT1", 0.09), ("AM", 0.0, "AT1", 0.059), ("AT1", 0.06, "AT1", 0.09), ("AT1", -0.08, "AT1", 0.059) })
                {
                    p.RollbackDeep(mid);
                    if (!p.WalkStep(r2, o2, null, l2, f2, null, "probe2"))
                    { _out.WriteLine($"  hop R {r2} {o2:+0.000;-0.000} L {l2} {f2:+0.000;-0.000}: FAIL {p.Error}"); continue; }
                    ReportStand($"  hop R {r2} {o2:+0.000;-0.000} L {l2} {f2:+0.000;-0.000}");
                }
            }
        }
        Assert.True(placed.Count == 3);
    }

    [Fact]
    public void BuildSearch_WithTampStabilityAndSupportSearch_AddsBracesThenReportsTheAt1StressLimit()
    {
        BambooTrussMotion.UseCell(Cell);
        var r = BambooBuildSearch.Run(Cell, new BambooBuildSearch.Options
        {
            Tamp = new BambooBuildSearch.TampSettings(),
            Stability = new BambooFrameStability.Settings(),
            SearchTemporarySupports = true
        }, _out.WriteLine);
        Assert.False(r.Complete, string.Join("\n", r.Log));
        Assert.Contains(r.Log, l => l.Contains("adding temporary supports", StringComparison.Ordinal));
        Assert.Contains(r.Log, l => l.Contains("braced path failed the stability check", StringComparison.Ordinal)
            && l.Contains("AT1", StringComparison.Ordinal) && l.Contains("MPa", StringComparison.Ordinal));
        Assert.DoesNotContain(r.StructuralPeaks, p => p.TranslationM > 0.005);
        _out.WriteLine($"15 kg TAMP+supports: complete={r.Complete}, confirmed={r.Confirmed}, rejected={r.Rejected}, stop={r.StopReason}");
    }

    /// <summary>Temporary probe: repair the near-50 AT1 land and T1M transfer that can place parked T1T2.</summary>
    [Fact]
    public void Probe_Near50ViaRepair()
    {
        if (Environment.GetEnvironmentVariable("MOTUS_BAMBOO_PROBE") != "1") return;
        BambooTrussMotion.UseCell(Cell);
        var p = new BambooTrussPlanner(Cell);
        Assert.True(p.Start(), p.Error);
        var runner = new BambooMoveRunner(p);
        foreach (var task in BambooTaskModel.ToCore(BambooTrussMotion.ShippedTasks()))
        {
            if (CoreTasks.ObjectOf(task) == "T1T2") break;
            Assert.True(runner.Run(task).Ok, p.Error);
        }
        var graph = BambooStructureGraph.FromLayout();
        var placed = new List<string> { "AT1", "T1M", "AM" };
        var limits = new BambooFrameStability.Settings
        {
            TemporarySupports = new[] { "M", "T1", "T2" }.Select(n => new BambooFrameStability.TemporaryJointSupport(n, 1e6)).ToArray()
        };
        var model = BambooFrameStability.Model(graph, placed.Select(graph.EdgeOf).ToArray(), limits);
        var (stages, before, _) = BambooFrameStability.BuildStages(placed, null, limits);
        var frame = StagedFrame.Prepare(model, stages).Stage(Math.Max(0, before));
        var body = new Motus.Geometry.TreeForwardKinematics(new Motus.Geometry.KinematicTree("body",
            new[] { new Motus.Geometry.KinematicLink("body") }, Array.Empty<Motus.Geometry.KinematicJoint>(), 0, Array.Empty<int>()));
        var park = BambooTrussLayout.Def("T1T2>A/z+")!;
        var t1 = BambooTrussLayout.Def("T1T2")!;
        var prefix = p.SaveDeep();
        Assert.True(p.BuildMember(park), p.Error);
        var afterPark = p.SaveDeep();
        var at1Place = BambooTrussLayout.Def("AT1")!.Place;
        double StressKey(BambooIcdMotion.MotionKey key, BambooTrussLayout.MemberDef heldDef, double[] q)
        {
            var onK = key.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true ? key.BaseOn[7..] : key.BaseOn;
            if (onK is null || key.BaseWorld is null || !frame.Model.Members.Any(m => m.Id == onK)) return double.NaN;
            var aa = frame.EvaluateMember(frame.SelfWeight!, onK, 0).ReferenceFrame;
            var bb = frame.EvaluateMember(frame.SelfWeight!, onK, 1).ReferenceFrame;
            double ddx = bb[3] - aa[3], ddy = bb[7] - aa[7], ddz = bb[11] - aa[11];
            var tk = Math.Clamp(((key.BaseWorld[3] - aa[3]) * ddx + (key.BaseWorld[7] - aa[7]) * ddy + (key.BaseWorld[11] - aa[11]) * ddz) / (ddx * ddx + ddy * ddy + ddz * ddz), 0, 1);
            var rk = key.Base == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
            var com = Motus.Construction.BambooGripKinematics.UniformCom(rk, q);
            var masses = new List<LinkMass> { new("body", limits.RobotMassKg, com.X, com.Y, com.Z) };
            if (key.Hold == 1 && key.PayloadInRight is { } held)
            {
                var jaw = Motus.Construction.BambooGripKinematics.Grippers(rk, Motus.Construction.BambooGripKinematics.Identity(), q).R;
                var center = Motus.Construction.BambooGripKinematics.Pos(Motus.Construction.BambooGripKinematics.Mul(jaw, Motus.Geometry.Transforms.FromFrame(held)));
                masses.Add(new("body", limits.MassPerMetre * heldDef.Length, center.X, center.Y, center.Z));
            }
            var referenceK = frame.EvaluateMember(frame.SelfWeight!, onK, tk).ReferenceFrame;
            var mountK = new RobotAttachment(onK, tk, Motus.Construction.BambooGripKinematics.Mul(
                Motus.Construction.BambooGripKinematics.Inv(referenceK), key.BaseWorld));
            return StructureMountedRobot.Evaluate(frame, body, masses, Array.Empty<double>(), mountK).Solution!.MaxStressPa / 1e6;
        }

        (int Over, double Peak, int Repaired) RepairFrom(string tag, int from, BambooTrussLayout.MemberDef heldDef)
        {
            var keys = p.Keys.ToList();
            var cycles = BambooTrussMotion.CyclesOf(p);
            var placedNow = p.SaveDeep().Placed;
            var over = 0; var repaired = 0; double peak = 0;
            for (var i = Math.Max(1, from); i < keys.Count; i++)
            {
                var key = keys[i];
                var s0 = StressKey(key, heldDef, key.Q);
                if (!double.IsFinite(s0)) continue;
                peak = Math.Max(peak, s0);
                _out.WriteLine($"  {tag} k{i} {key.Label} hold={key.Hold} stress={s0:F3}");
                if (s0 <= 50) continue;
                over++;
                if (key.Hold != 0)
                {
                    _out.WriteLine($"  {tag} repair k{i} {key.Label}: start={s0:F3} skip hold={key.Hold}");
                    continue;
                }
                p.ResumeAt(keys, cycles, i, placedNow, "near50-repair");
                var bestQ = key.Q.ToArray(); var bestS = s0;
                var needHold = key.Label.Contains("Grasp", StringComparison.Ordinal) || key.Label.Contains("Close", StringComparison.Ordinal)
                    || key.Label.Contains("to placed-", StringComparison.Ordinal);
                if (!needHold)
                {
                    for (var pass = 0; pass < 8; pass++)
                    {
                        var improved = false;
                        for (var j = 0; j < bestQ.Length; j++)
                        foreach (var step in new[] { 2.0, 4.0, 8.0, 16.0 })
                        foreach (var sign in new[] { -1.0, 1.0 })
                        {
                            var q = bestQ.ToArray(); q[j] += sign * step;
                            if (!Motus.Construction.BambooGripKinematics.WithinLimits(q)) continue;
                            if (p.ContactsNow(q, key.GR, key.GL, key.Hold, key.LOn, key.ROn).Count != 0) continue;
                            var sMPa = StressKey(key, heldDef, q);
                            if (sMPa + 1e-6 < bestS) { bestS = sMPa; bestQ = q; improved = true; }
                        }
                        if (!improved) break;
                    }
                }
                else
                {
                    var rk = key.Base == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                    var free0 = Motus.Construction.BambooGripKinematics.Free(rk, key.BaseWorld!, key.Q);
                    var holdTarget = new Motus.Construction.BambooGripKinematics.GripTarget(free0[3], free0[7], free0[11], free0[2], free0[6], free0[10], "p");
                    var reIk = Motus.Construction.BambooGripKinematics.SolveGrip(rk, key.BaseWorld!, holdTarget, new[] { key.Q }, 24)
                        .Where(q => p.ContactsNow(q, key.GR, key.GL, key.Hold, key.LOn, key.ROn).Count == 0)
                        .Select(q => (q, s: StressKey(key, heldDef, q))).OrderBy(x => x.s).FirstOrDefault();
                    if (reIk.q is not null) { bestQ = reIk.q; bestS = reIk.s; }
                }
                if (bestS <= 50) repaired++;
                _out.WriteLine($"  {tag} repair k{i} {key.Label}: start={s0:F3} best={bestS:F3}");
            }
            return (over, peak, repaired);
        }

        foreach (var lA in new[] { 0.03, 0.06, 0.09 })
        {
        p.RollbackDeep(afterPark);
        double[]? bestRPref = null; double[]? bestLPref = null; var bestLand = double.PositiveInfinity; var bestRA = -0.06;
        foreach (var rA in new[] { -0.09, -0.08, -0.06, -0.04, -0.02, 0.0, 0.02, 0.04, 0.06, 0.08, 0.09 })
        foreach (var qR in Motus.Construction.BambooGripKinematics.SolveGrip(
            Motus.Construction.BambooGripKinematics.Gripper.L, p.ClampWorld,
            Motus.Construction.BambooGripKinematics.OnStrut(at1Place, rA, "placed-AT1"), new[] { p.JointsNow }, 32))
        {
            var rWorld = Motus.Construction.BambooGripKinematics.Free(Motus.Construction.BambooGripKinematics.Gripper.L, p.ClampWorld, qR);
            foreach (var qL in Motus.Construction.BambooGripKinematics.SolveGrip(
                Motus.Construction.BambooGripKinematics.Gripper.R, rWorld,
                Motus.Construction.BambooGripKinematics.OnStrut(at1Place, lA, "placed-AT1"), new[] { qR }, 12))
            {
                var lWorld = Motus.Construction.BambooGripKinematics.Free(Motus.Construction.BambooGripKinematics.Gripper.R, rWorld, qL);
                var aS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 0).ReferenceFrame;
                var bS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 1).ReferenceFrame;
                double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                double Dual(double[] world, Motus.Construction.BambooGripKinematics.Gripper g, double[] q)
                {
                    var tS = Math.Clamp(((world[3] - aS[3]) * dxS + (world[7] - aS[7]) * dyS + (world[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                    var comS = Motus.Construction.BambooGripKinematics.UniformCom(g, q);
                    var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z) };
                    var referenceS = frame.EvaluateMember(frame.SelfWeight!, "AT1", tS).ReferenceFrame;
                    var mountS = new RobotAttachment("AT1", tS, Motus.Construction.BambooGripKinematics.Mul(
                        Motus.Construction.BambooGripKinematics.Inv(referenceS), world));
                    return StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                }
                var sMPa = Math.Max(Dual(lWorld, Motus.Construction.BambooGripKinematics.Gripper.L, qL),
                    Dual(rWorld, Motus.Construction.BambooGripKinematics.Gripper.R, qL));
                if (sMPa < bestLand) { bestLand = sMPa; bestRPref = rWorld; bestLPref = lWorld; bestRA = rA; }
            }
        }
        _out.WriteLine($"near50 AT1 land IK l={lA:F2}: best={(double.IsFinite(bestLand) ? bestLand.ToString("F3") : "n/a")}");
        if (bestRPref is null || bestLPref is null) continue;
        var beforeA = p.Keys.Count;
        if (!p.WalkStep("AT1", bestRA, bestRPref, "AT1", lA, bestLPref, $"near50-at1-{lA}"))
        { _out.WriteLine($"near50 AT1 land l={lA:F2}: walk fail {p.Error}"); continue; }
        var afterAt1 = p.SaveDeep();

        var landRepair = RepairFrom($"near50-at1-{lA:F2}", beforeA, park);
        _out.WriteLine($"near50 AT1 land l={lA:F2}: peak={landRepair.Peak:F3} over={landRepair.Over} repaired={landRepair.Repaired}");
        p.RollbackDeep(afterAt1);

        var t1mPlace = BambooTrussLayout.Def("T1M")!.Place;
        foreach (var rT in new[] { -0.09, -0.08, -0.06, -0.04, -0.02, 0.0, 0.02 })
        {
            var nG = 0; var nClear = 0; var nUnder = 0; double bestG = double.PositiveInfinity;
            foreach (var qR in Motus.Construction.BambooGripKinematics.SolveGrip(
                Motus.Construction.BambooGripKinematics.Gripper.L, p.ClampWorld,
                Motus.Construction.BambooGripKinematics.OnStrut(t1mPlace, rT, "placed-T1M"), new[] { p.JointsNow }, 32))
            {
                nG++;
                if (p.ContactsNow(qR, BambooTrussLayout.JawClosedMm, p.GLNow, 0, p.LOn, "placed-T1M").Count != 0) continue;
                nClear++;
                var rWorld = Motus.Construction.BambooGripKinematics.Free(Motus.Construction.BambooGripKinematics.Gripper.L, p.ClampWorld, qR);
                var aS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 0).ReferenceFrame;
                var bS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 1).ReferenceFrame;
                double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                var comS = Motus.Construction.BambooGripKinematics.UniformCom(Motus.Construction.BambooGripKinematics.Gripper.L, qR);
                var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z) };
                var referenceS = frame.EvaluateMember(frame.SelfWeight!, "AT1", tS).ReferenceFrame;
                var mountS = new RobotAttachment("AT1", tS, Motus.Construction.BambooGripKinematics.Mul(
                    Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                var sL = StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                var aT = frame.EvaluateMember(frame.SelfWeight!, "T1M", 0).ReferenceFrame;
                var bT = frame.EvaluateMember(frame.SelfWeight!, "T1M", 1).ReferenceFrame;
                double dxT = bT[3] - aT[3], dyT = bT[7] - aT[7], dzT = bT[11] - aT[11];
                var tT = Math.Clamp(((rWorld[3] - aT[3]) * dxT + (rWorld[7] - aT[7]) * dyT + (rWorld[11] - aT[11]) * dzT) / (dxT * dxT + dyT * dyT + dzT * dzT), 0, 1);
                var comR = Motus.Construction.BambooGripKinematics.UniformCom(Motus.Construction.BambooGripKinematics.Gripper.R, qR);
                var massesR = new List<LinkMass> { new("body", limits.RobotMassKg, comR.X, comR.Y, comR.Z) };
                var referenceT = frame.EvaluateMember(frame.SelfWeight!, "T1M", tT).ReferenceFrame;
                var mountT = new RobotAttachment("T1M", tT, Motus.Construction.BambooGripKinematics.Mul(
                    Motus.Construction.BambooGripKinematics.Inv(referenceT), rWorld));
                var sR = StructureMountedRobot.Evaluate(frame, body, massesR, Array.Empty<double>(), mountT).Solution!.MaxStressPa / 1e6;
                var sMPa = Math.Max(sL, sR);
                if (sMPa < bestG) bestG = sMPa;
                if (sMPa <= 50) nUnder++;
            }
            _out.WriteLine($"near50 AT1 l={lA:F2} T1M grasp r={rT:F2}: ik={nG} clear={nClear} under50={nUnder} best={(double.IsFinite(bestG) ? bestG.ToString("F3") : "n/a")}");
        }

        foreach (var (rT, lT) in new[] { (-0.04, 0.06), (-0.04, 0.09), (-0.06, 0.09), (-0.08, 0.09), (-0.02, 0.06), (-0.02, 0.09), (0.0, 0.09) })
        {
            p.RollbackDeep(afterAt1);
            var beforeT = p.Keys.Count;
            if (!p.WalkStep("T1M", rT, null, "T1M", lT, null, $"near50-t1m-{rT}-{lT}"))
            { _out.WriteLine($"near50 AT1 l={lA:F2} T1M r={rT:F2} l={lT:F2}: walk fail {p.Error}"); continue; }
            var afterT = p.SaveDeep();
            var walkRepair = RepairFrom($"near50-t1m-{rT:F2}-{lT:F2}", beforeT, park);
            p.RollbackDeep(afterT);
            var beforeP = p.Keys.Count;
            var placedT = p.BuildMember(t1);
            _out.WriteLine($"near50 AT1 l={lA:F2} T1M r={rT:F2} l={lT:F2}: walkPeak={walkRepair.Peak:F3} over={walkRepair.Over} repaired={walkRepair.Repaired} place={placedT} {p.Error}");
            if (!placedT)
            {
                foreach (var line in p.Diag.TakeLast(6)) _out.WriteLine($"  diag {line}");
                var oldGrasp = BambooTrussPlanner.GraspSolutionsPerOffset;
                BambooTrussPlanner.GraspSolutionsPerOffset = 8;
                p.RollbackDeep(afterT);
                beforeP = p.Keys.Count;
                placedT = p.BuildMember(t1);
                _out.WriteLine($"near50 AT1 l={lA:F2} place retry grasps=8 r={rT:F2} l={lT:F2}: {placedT} {p.Error}");
                BambooTrussPlanner.GraspSolutionsPerOffset = oldGrasp;
                if (!placedT && lA == 0.09 && rT == -0.02)
                {
                    p.RollbackDeep(afterT);
                    var rootPull = p.BaseGripper == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                    var pd = BambooTrussLayout.RelayDir("T1T2>A/z+");
                    var nGrasp = 0; var nPull = 0;
                    foreach (var o in BambooTrussLayout.StockGraspOffsetsFor(park.Length))
                    foreach (var qG in Motus.Construction.BambooGripKinematics.SolveGrip(rootPull, p.ClampWorld,
                        Motus.Construction.BambooGripKinematics.OnStrut(park.Place, o, "park"), new[] { p.JointsNow }, 16))
                    {
                        p.RollbackDeep(afterT);
                        if (p.ContactsNow(qG, BambooTrussLayout.JawOpenMm, p.GLNow, 0, p.LOn, p.ROn).Count != 0) continue;
                        if (!p.ProbeMove(qG, BambooTrussLayout.JawOpenMm, p.GLNow)) continue;
                        if (!p.ProbeMove(qG, BambooTrussLayout.JawClosedMm, p.GLNow))
                        { _out.WriteLine($"near50 pull diag l={lT:F2} o={o:F3}: close fail"); continue; }
                        nGrasp++;
                        var pick = Motus.Construction.BambooGripKinematics.OnStrut(park.Place, o, "park");
                        foreach (var distM in new[] { 0.01, 0.02, 0.03 })
                        {
                            var pt = pick.Offset(distM * pd.X, distM * pd.Y, distM * pd.Z);
                            var qo = Motus.Construction.BambooGripKinematics.SolveGrip(rootPull, p.ClampWorld, pt, new[] { p.JointsNow }, 8)
                                .OrderBy(x => Motus.Construction.BambooGripKinematics.JointDist(x, p.JointsNow)).FirstOrDefault();
                            var jd = qo is null ? double.PositiveInfinity : Motus.Construction.BambooGripKinematics.JointDist(qo, p.JointsNow);
                            var pulledOk = qo is not null && jd < 30 && p.ProbeMove(qo, BambooTrussLayout.JawClosedMm, p.GLNow);
                            if (pulledOk) nPull++;
                            _out.WriteLine($"near50 pull diag l={lT:F2} o={o:F3} d={distM:F2}: ik={(qo is null ? 0 : 1)} jd={(double.IsFinite(jd) ? jd.ToString("F1") : "n/a")} moved={pulledOk}");
                            p.RollbackDeep(afterT);
                            if (!p.ProbeMove(qG, BambooTrussLayout.JawOpenMm, p.GLNow) || !p.ProbeMove(qG, BambooTrussLayout.JawClosedMm, p.GLNow))
                            { _out.WriteLine($"near50 pull diag l={lT:F2} o={o:F3}: regrasp fail"); break; }
                        }
                    }
                    _out.WriteLine($"near50 pull diag l={lT:F2}: grasps={nGrasp} pulls={nPull}");
                    p.RollbackDeep(afterT);
                    var compactQ = p.JointsNow.ToArray();
                    double StressT1M(double[] q)
                    {
                        var aS = frame.EvaluateMember(frame.SelfWeight!, "T1M", 0).ReferenceFrame;
                        var bS = frame.EvaluateMember(frame.SelfWeight!, "T1M", 1).ReferenceFrame;
                        double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                        var tS = Math.Clamp(((p.ClampWorld[3] - aS[3]) * dxS + (p.ClampWorld[7] - aS[7]) * dyS + (p.ClampWorld[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                        var comS = Motus.Construction.BambooGripKinematics.UniformCom(Motus.Construction.BambooGripKinematics.Gripper.L, q);
                        var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z) };
                        var referenceS = frame.EvaluateMember(frame.SelfWeight!, "T1M", tS).ReferenceFrame;
                        var mountS = new RobotAttachment("T1M", tS, Motus.Construction.BambooGripKinematics.Mul(
                            Motus.Construction.BambooGripKinematics.Inv(referenceS), p.ClampWorld));
                        return StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                    }
                    var compactS = StressT1M(compactQ);
                    for (var pass = 0; pass < 8; pass++)
                    {
                        var improved = false;
                        for (var j = 0; j < compactQ.Length; j++)
                        foreach (var step in new[] { 2.0, 4.0, 8.0, 16.0 })
                        foreach (var sign in new[] { -1.0, 1.0 })
                        {
                            var q = compactQ.ToArray(); q[j] += sign * step;
                            if (!Motus.Construction.BambooGripKinematics.WithinLimits(q)) continue;
                            if (p.ContactsNow(q, p.GRNow, p.GLNow, 0, p.LOn, p.ROn).Count != 0) continue;
                            var sMPa = StressT1M(q);
                            if (sMPa + 1e-6 < compactS) { compactS = sMPa; compactQ = q; improved = true; }
                        }
                        if (!improved) break;
                    }
                    var movedC = p.ProbeMove(compactQ, p.GRNow, p.GLNow);
                    _out.WriteLine($"near50 compact T1M l={lT:F2}: start={StressT1M(p.JointsNow):F3} best={compactS:F3} moved={movedC}");
                    if (movedC)
                    {
                        beforeP = p.Keys.Count;
                        placedT = p.BuildMember(t1);
                        _out.WriteLine($"near50 compact place l={lT:F2}: {placedT} {p.Error}");
                        if (placedT)
                        {
                            var placeRepair = RepairFrom($"near50-compact-place-{lT:F2}", beforeP, t1);
                            _out.WriteLine($"near50 compact place l={lT:F2}: peak={placeRepair.Peak:F3} over={placeRepair.Over} repaired={placeRepair.Repaired}");
                        }
                    }
                    p.RollbackDeep(afterT);
                }
            }
            if (placedT)
            {
                var placeRepair = RepairFrom($"near50-place-{lA:F2}-{rT:F2}-{lT:F2}", beforeP, t1);
                _out.WriteLine($"near50 place AT1 l={lA:F2} r={rT:F2} l={lT:F2}: peak={placeRepair.Peak:F3} over={placeRepair.Over} repaired={placeRepair.Repaired}");
            }
            p.RollbackDeep(afterT);
        }
        }

        foreach (var relay in new[] { "T1T2>A/z-", "T1T2>A/90", "T1T2>A/270", "T1T2>M/z+", "T1T2>M/z-", "T1T2>T1/z+", "T1T2>D/z+" })
        {
            p.RollbackDeep(prefix);
            var parkR = BambooTrussLayout.Def(relay);
            if (parkR is null || !p.BuildMember(parkR))
            { _out.WriteLine($"near50 park {relay}: False {p.Error}"); continue; }
            var afterParkR = p.SaveDeep();
            double[]? rPref = null; double[]? lPref = null; var bestS = double.PositiveInfinity; var rBest = -0.06;
            foreach (var rA in new[] { -0.09, -0.08, -0.06, -0.04, -0.02, 0.0 })
            foreach (var qR in Motus.Construction.BambooGripKinematics.SolveGrip(
                Motus.Construction.BambooGripKinematics.Gripper.L, p.ClampWorld,
                Motus.Construction.BambooGripKinematics.OnStrut(at1Place, rA, "placed-AT1"), new[] { p.JointsNow }, 32))
            {
                var rWorld = Motus.Construction.BambooGripKinematics.Free(Motus.Construction.BambooGripKinematics.Gripper.L, p.ClampWorld, qR);
                foreach (var qL in Motus.Construction.BambooGripKinematics.SolveGrip(
                    Motus.Construction.BambooGripKinematics.Gripper.R, rWorld,
                    Motus.Construction.BambooGripKinematics.OnStrut(at1Place, 0.09, "placed-AT1"), new[] { qR }, 12))
                {
                    var lWorld = Motus.Construction.BambooGripKinematics.Free(Motus.Construction.BambooGripKinematics.Gripper.R, rWorld, qL);
                    var aS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 0).ReferenceFrame;
                    var bS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 1).ReferenceFrame;
                    double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                    double Dual(double[] world, Motus.Construction.BambooGripKinematics.Gripper g, double[] q)
                    {
                        var tS = Math.Clamp(((world[3] - aS[3]) * dxS + (world[7] - aS[7]) * dyS + (world[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                        var comS = Motus.Construction.BambooGripKinematics.UniformCom(g, q);
                        var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z) };
                        var referenceS = frame.EvaluateMember(frame.SelfWeight!, "AT1", tS).ReferenceFrame;
                        var mountS = new RobotAttachment("AT1", tS, Motus.Construction.BambooGripKinematics.Mul(
                            Motus.Construction.BambooGripKinematics.Inv(referenceS), world));
                        return StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                    }
                    var sMPa = Math.Max(Dual(lWorld, Motus.Construction.BambooGripKinematics.Gripper.L, qL),
                        Dual(rWorld, Motus.Construction.BambooGripKinematics.Gripper.R, qL));
                    if (sMPa < bestS) { bestS = sMPa; rPref = rWorld; lPref = lWorld; rBest = rA; }
                }
            }
            if (rPref is null || lPref is null || !p.WalkStep("AT1", rBest, rPref, "AT1", 0.09, lPref, $"near50-park-at1-{relay}"))
            { _out.WriteLine($"near50 park {relay}: AT1 land fail {p.Error}"); continue; }
            var afterAt1R = p.SaveDeep();
            var placedAt1 = p.BuildMember(BambooTrussLayout.Def(BambooTrussLayout.RelayMember(relay))!);
            _out.WriteLine($"near50 park {relay}: AT1 place={placedAt1} {p.Error}");
            p.RollbackDeep(afterAt1R);
            if (!p.WalkStep("T1M", -0.02, null, "T1M", 0.06, null, $"near50-park-t1m-{relay}"))
            { _out.WriteLine($"near50 park {relay}: T1M walk fail {p.Error}"); continue; }
            var beforePlaceR = p.Keys.Count;
            var placedR = p.BuildMember(BambooTrussLayout.Def(BambooTrussLayout.RelayMember(relay))!);
            _out.WriteLine($"near50 park {relay}: T1M place={placedR} {p.Error}");
            if (placedR)
            {
                var placeRepair = RepairFrom($"near50-park-place-{relay}", beforePlaceR, BambooTrussLayout.Def(BambooTrussLayout.RelayMember(relay))!);
                _out.WriteLine($"near50 park {relay}: placePeak={placeRepair.Peak:F3} over={placeRepair.Over} repaired={placeRepair.Repaired}");
            }
            if (relay == "T1T2>M/z+")
            {
                var afterT1R = p.SaveDeep();
                var oldGraspR = BambooTrussPlanner.GraspSolutionsPerOffset;
                for (var gi = 0; gi < 8; gi++)
                {
                    BambooTrussPlanner.GraspSolutionsPerOffset = gi + 1;
                    p.RollbackDeep(afterT1R);
                    var beforeGi = p.Keys.Count;
                    var placedGi = p.BuildMember(t1);
                    var peakGi = placedGi ? RepairFrom($"near50-mz-g{gi}", beforeGi, t1).Peak : double.PositiveInfinity;
                    _out.WriteLine($"near50 M/z+ grasp {gi}: place={placedGi} peak={(double.IsFinite(peakGi) ? peakGi.ToString("F3") : "n/a")} {p.Error}");
                }
                BambooTrussPlanner.GraspSolutionsPerOffset = oldGraspR;
                p.RollbackDeep(afterAt1R);
                var beforeAt1Place = p.Keys.Count;
                var placedAt1b = p.BuildMember(t1);
                _out.WriteLine($"near50 M/z+ AT1 place={placedAt1b} {p.Error}");
                if (placedAt1b)
                {
                    var at1Repair = RepairFrom("near50-mz-at1-place", beforeAt1Place, t1);
                    _out.WriteLine($"near50 M/z+ AT1 placePeak={at1Repair.Peak:F3} over={at1Repair.Over} repaired={at1Repair.Repaired}");
                }
            }
            p.RollbackDeep(afterParkR);
        }

        p.RollbackDeep(prefix);
        Assert.True(p.BuildMember(park), p.Error);
        double[]? rPrefA = null; double[]? lPrefA = null; var bestSA = double.PositiveInfinity; var rBestA = -0.06;
        foreach (var rA in new[] { -0.09, -0.08, -0.06, -0.04, -0.02, 0.0 })
        foreach (var qR in Motus.Construction.BambooGripKinematics.SolveGrip(
            Motus.Construction.BambooGripKinematics.Gripper.L, p.ClampWorld,
            Motus.Construction.BambooGripKinematics.OnStrut(at1Place, rA, "placed-AT1"), new[] { p.JointsNow }, 32))
        {
            var rWorld = Motus.Construction.BambooGripKinematics.Free(Motus.Construction.BambooGripKinematics.Gripper.L, p.ClampWorld, qR);
            foreach (var qL in Motus.Construction.BambooGripKinematics.SolveGrip(
                Motus.Construction.BambooGripKinematics.Gripper.R, rWorld,
                Motus.Construction.BambooGripKinematics.OnStrut(at1Place, 0.09, "placed-AT1"), new[] { qR }, 12))
            {
                var lWorld = Motus.Construction.BambooGripKinematics.Free(Motus.Construction.BambooGripKinematics.Gripper.R, rWorld, qL);
                var aS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 0).ReferenceFrame;
                var bS = frame.EvaluateMember(frame.SelfWeight!, "AT1", 1).ReferenceFrame;
                double dxS = bS[3] - aS[3], dyS = bS[7] - aS[7], dzS = bS[11] - aS[11];
                double DualA(double[] world, Motus.Construction.BambooGripKinematics.Gripper g, double[] q)
                {
                    var tS = Math.Clamp(((world[3] - aS[3]) * dxS + (world[7] - aS[7]) * dyS + (world[11] - aS[11]) * dzS) / (dxS * dxS + dyS * dyS + dzS * dzS), 0, 1);
                    var comS = Motus.Construction.BambooGripKinematics.UniformCom(g, q);
                    var massesS = new List<LinkMass> { new("body", limits.RobotMassKg, comS.X, comS.Y, comS.Z) };
                    var referenceS = frame.EvaluateMember(frame.SelfWeight!, "AT1", tS).ReferenceFrame;
                    var mountS = new RobotAttachment("AT1", tS, Motus.Construction.BambooGripKinematics.Mul(
                        Motus.Construction.BambooGripKinematics.Inv(referenceS), world));
                    return StructureMountedRobot.Evaluate(frame, body, massesS, Array.Empty<double>(), mountS).Solution!.MaxStressPa / 1e6;
                }
                var sMPa = Math.Max(DualA(lWorld, Motus.Construction.BambooGripKinematics.Gripper.L, qL),
                    DualA(rWorld, Motus.Construction.BambooGripKinematics.Gripper.R, qL));
                if (sMPa < bestSA) { bestSA = sMPa; rPrefA = rWorld; lPrefA = lWorld; rBestA = rA; }
            }
        }
        if (rPrefA is not null && lPrefA is not null && p.WalkStep("AT1", rBestA, rPrefA, "AT1", 0.09, lPrefA, "near50-az-at1"))
        {
            var beforeAz = p.Keys.Count;
            var placedAz = p.BuildMember(t1);
            _out.WriteLine($"near50 A/z+ AT1 place={placedAz} {p.Error}");
            if (placedAz)
            {
                var azRepair = RepairFrom("near50-az-at1-place", beforeAz, t1);
                _out.WriteLine($"near50 A/z+ AT1 placePeak={azRepair.Peak:F3} over={azRepair.Over} repaired={azRepair.Repaired}");
            }
        }
        else _out.WriteLine($"near50 A/z+ AT1 land fail {p.Error}");
    }

    /// <summary>Temporary probe: coupled 15 kg demand on the live Warren path, with thicker members and a same-scale second layer.</summary>
    [Fact]
    public void Probe_TwoLayerWarrenDemand()
    {
        if (Environment.GetEnvironmentVariable("MOTUS_BAMBOO_PROBE") != "1") return;
        BambooTrussMotion.UseCell(Cell);
        var build = BambooTrussMotion.Build();
        Assert.True(string.IsNullOrEmpty(build.Error), build.Error);
        _out.WriteLine($"live keys {build.Keys.Count} built {string.Join(",", build.Built)}");

        var p = BambooTrussLayout.Panel;
        var y = SiteDefaults.Chosen.NodeY;
        var h = BambooTrussLayout.Height;
        var z1 = BambooTrussLayout.PlaneZ;
        var z2 = z1 + p;
        var gap = SiteDefaults.Chosen.Gap;
        BambooStructureGraph.Node N(string name, double x, double yy, double z, bool anchor) =>
            new(name, x, yy, z, anchor, anchor ? "anchor-" + name : null);
        var nodes = new[]
        {
            N("A", -p, y, z1, true), N("M", 0, y, z1, false), N("D", p, y, z1, true),
            N("T1", -p / 2, y + h, z1, false), N("T2", p / 2, y + h, z1, false),
            N("A2", -p, y, z2, true), N("M2", 0, y, z2, false), N("D2", p, y, z2, true),
            N("T1b", -p / 2, y + h, z2, false), N("T2b", p / 2, y + h, z2, false)
        };
        var at = nodes.ToDictionary(n => n.Name);
        BambooStructureGraph.Edge E(string id, string a, string b)
        {
            var na = at[a]; var nb = at[b];
            var span = Math.Sqrt((nb.X - na.X) * (nb.X - na.X) + (nb.Y - na.Y) * (nb.Y - na.Y) + (nb.Z - na.Z) * (nb.Z - na.Z));
            return new(id, a, b) { PhysicalLengthM = span - 2 * gap };
        }

        var single = BambooStructureGraph.FromLayout();
        var ties = new BambooStructureGraph(nodes,
        [
            E("AM", "A", "M"), E("AT1", "A", "T1"), E("T1M", "T1", "M"), E("MT2", "M", "T2"),
            E("T1T2", "T1", "T2"), E("MD", "M", "D"), E("T2D", "T2", "D"),
            E("AM2", "A2", "M2"), E("AT1b", "A2", "T1b"), E("T1bM2", "T1b", "M2"), E("MT2b", "M2", "T2b"),
            E("T1bT2b", "T1b", "T2b"), E("M2D2", "M2", "D2"), E("T2bD2", "T2b", "D2"),
            E("AA2", "A", "A2"), E("MM2", "M", "M2"), E("DD2", "D", "D2"), E("T1T1b", "T1", "T1b"), E("T2T2b", "T2", "T2b")
        ]);
        var braced = new BambooStructureGraph(nodes, ties.Edges.Concat(
        [
            E("AM2d", "A", "M2"), E("MD2d", "M", "D2"), E("T1T2bd", "T1", "T2b"),
            E("AT1bd", "A", "T1b"), E("DT2bd", "D", "T2b")
        ]));

        var body = new Motus.Geometry.TreeForwardKinematics(new Motus.Geometry.KinematicTree("body",
            new[] { new Motus.Geometry.KinematicLink("body") }, Array.Empty<Motus.Geometry.KinematicJoint>(), 0, Array.Empty<int>()));

        (double U, double S, string Where) Demand(BambooStructureGraph graph, IReadOnlyList<string> always, bool staged, BambooFrameStability.Settings settings)
        {
            var placed = always.ToList();
            PreparedFrame? frame = placed.Count == 0 ? null : BambooFrameStability.Prepare(graph, placed.Select(graph.EdgeOf).ToArray(), settings);
            double peakU = 0, peakS = 0;
            var where = "none";
            void Consider(PreparedFrame? f, BambooIcdMotion.MotionKey key, BambooIcdMotion.MotionKey previous, double u, int hold, string? payloadId)
            {
                if (f is null || f.Status != FrameStatus.Success) return;
                var on = key.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true ? key.BaseOn[7..] : key.BaseOn;
                FrameSolution? sol = f.SelfWeight;
                if (on is not null && key.BaseWorld is not null && key.Base is "L" or "R" && f.Model.Members.Any(m => m.Id == on))
                {
                    var a = f.EvaluateMember(f.SelfWeight!, on, 0).ReferenceFrame;
                    var b = f.EvaluateMember(f.SelfWeight!, on, 1).ReferenceFrame;
                    double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
                    var t = Math.Clamp(((key.BaseWorld[3] - a[3]) * dx + (key.BaseWorld[7] - a[7]) * dy + (key.BaseWorld[11] - a[11]) * dz) / (dx * dx + dy * dy + dz * dz), 0, 1);
                    var root = key.Base == "L" ? Motus.Construction.BambooGripKinematics.Gripper.L : Motus.Construction.BambooGripKinematics.Gripper.R;
                    var q = previous.Q.Select((v, j) => v + (key.Q[j] - v) * u).ToArray();
                    var com = Motus.Construction.BambooGripKinematics.UniformCom(root, q);
                    var masses = new List<LinkMass> { new("body", settings.RobotMassKg, com.X, com.Y, com.Z) };
                    var state = hold != key.Hold ? previous : key;
                    if (hold == 1 && payloadId is not null && state.PayloadInRight is { } held)
                    {
                        var jaw = Motus.Construction.BambooGripKinematics.Grippers(root, Motus.Construction.BambooGripKinematics.Identity(), q).R;
                        var center = Motus.Construction.BambooGripKinematics.Pos(Motus.Construction.BambooGripKinematics.Mul(jaw, Motus.Geometry.Transforms.FromFrame(held)));
                        masses.Add(new LinkMass("body", settings.MassPerMetre * BambooTrussLayout.LengthOf(payloadId), center.X, center.Y, center.Z));
                    }
                    var mount = new RobotAttachment(on, t, Motus.Construction.BambooGripKinematics.Mul(
                        Motus.Construction.BambooGripKinematics.Inv(f.EvaluateMember(f.SelfWeight!, on, t).ReferenceFrame), key.BaseWorld));
                    sol = StructureMountedRobot.Evaluate(f, body, masses, Array.Empty<double>(), mount).Solution;
                }
                if (sol is null) return;
                if (sol.MaxTranslationM > peakU || (sol.MaxTranslationM == peakU && sol.MaxStressPa > peakS))
                {
                    peakU = sol.MaxTranslationM; peakS = sol.MaxStressPa;
                    where = $"{key.Label} on {on} hold={hold} u={sol.MaxTranslationM * 1000:F3} mm s={sol.MaxStressPa / 1e6:F3} MPa {sol.MaxStressMember}";
                }
                else if (sol.MaxStressPa > peakS) peakS = sol.MaxStressPa;
            }

            string? placing = null;
            for (var i = 1; i < build.Keys.Count; i++)
            {
                var key = build.Keys[i];
                var previous = build.Keys[i - 1];
                if (staged && key.ReleasedMember is { } release && !BambooTrussLayout.IsRelay(release) && graph.Edges.Any(e => e.Id == release))
                {
                    placing = release;
                    placed.Add(release);
                    frame = BambooFrameStability.Prepare(graph, placed.Select(graph.EdgeOf).ToArray(), settings);
                }
                var samples = BambooTrussPlanner.SegmentSamples(previous.Q, key.Q, previous.GR, key.GR,
                    previous.GL, key.GL, previous.Hold, key.Hold, MotionConstraints.Current.VerifyStepDeg, MotionConstraints.Current);
                samples.Insert(0, (0, previous.Hold));
                foreach (var (u, hold) in samples)
                    Consider(frame, key, previous, u, hold, placing);
            }
            return (peakU, peakS, where);
        }

        foreach (var (radius, wall, runWarren, runTies, runBraced) in new[]
        {
            (0.007, 0.002, false, false, true),
            (0.012, 0.003, true, false, false)
        })
        {
            var settings = new BambooFrameStability.Settings { RobotMassKg = 15, OuterRadiusM = radius, WallM = wall, MaxDeflectionM = 1.0, MaxStressPa = 1e12 };
            var tag = $"r={radius * 1000:F0} t={wall * 1000:F0}";
            if (runWarren)
            {
                var warren = Demand(single, Array.Empty<string>(), staged: true, settings);
                _out.WriteLine($"warren staged {tag}: pass={warren.U <= 0.005 && warren.S <= 50e6} sag={warren.U * 1000:F3} mm stress={warren.S / 1e6:F3} MPa {warren.Where}");
            }
            if (runTies)
            {
                var extraTies = ties.Edges.Select(e => e.Id).Where(id => single.Edges.All(w => w.Id != id)).ToArray();
                var tiesDone = Demand(ties, extraTies, staged: true, settings);
                _out.WriteLine($"ties prebuilt {tag}: pass={tiesDone.U <= 0.005 && tiesDone.S <= 50e6} sag={tiesDone.U * 1000:F3} mm stress={tiesDone.S / 1e6:F3} MPa {tiesDone.Where}");
            }
            if (runBraced)
            {
                var extraBraced = braced.Edges.Select(e => e.Id).Where(id => single.Edges.All(w => w.Id != id)).ToArray();
                var bracedDone = Demand(braced, extraBraced, staged: true, settings);
                _out.WriteLine($"braced prebuilt {tag}: pass={bracedDone.U <= 0.005 && bracedDone.S <= 50e6} sag={bracedDone.U * 1000:F3} mm stress={bracedDone.S / 1e6:F3} MPa {bracedDone.Where}");
            }
        }
    }

    /// <summary>Temporary probe: scene check and a bounded build search for the same-scale two-layer Warren.</summary>
    [Fact]
    public void Probe_TwoLayerWarrenBuild()
    {
        if (Environment.GetEnvironmentVariable("MOTUS_BAMBOO_PROBE") != "1") return;
        var old = BambooTrussLayout.Current;
        try
        {
            var p = BambooTrussLayout.Panel;
            var y = SiteDefaults.Chosen.NodeY;
            var h = BambooTrussLayout.Height;
            var z1 = BambooTrussLayout.PlaneZ;
            var z2 = z1 + p;
            var gap = SiteDefaults.Chosen.Gap;
            double Len(double x0, double y0, double z0, double x1, double y1, double z1b) =>
                Math.Round(Math.Sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0) + (z1b - z0) * (z1b - z0)) - 2 * gap, 4);
            var dFeed = new BambooTrussLayout.FeedSpot(p + 0.06, 0.32, 0);
            BambooTrussLayout.StructureMember M(string id, string a, string b, double? length = null, BambooTrussLayout.FeedSpot? feed = null) =>
                new(id, id, "-", a, b, length, feed);
            var nodes = new BambooTrussLayout.StructureNode[]
            {
                new("A", -p, y, z1), new("M", 0, y, z1), new("D", p, y, z1),
                new("T1", -p / 2, y + h, z1), new("T2", p / 2, y + h, z1),
                new("A2", -p, y, z2), new("M2", 0, y, z2), new("D2", p, y, z2),
                new("T1b", -p / 2, y + h, z2), new("T2b", p / 2, y + h, z2)
            };
            var members = new[]
            {
                M("AT1", "A", "T1"), M("T1M", "T1", "M"), M("AM", "A", "M"),
                M("AA2", "A", "A2"), M("AT1bd", "A", "T1b", Len(-p, y, z1, -p / 2, y + h, z2)),
                M("AT1b", "A2", "T1b"), M("T1bM2", "T1b", "M2"), M("AM2", "A2", "M2"),
                M("MM2", "M", "M2"), M("T1T1b", "T1", "T1b"),
                M("AM2d", "A", "M2", Len(-p, y, z1, 0, y, z2)),
                M("T1T2", "T1", "T2"), M("MT2", "M", "T2"), M("MD", "M", "D"), M("T2D", "T2", "D"),
                M("T2T2b", "T2", "T2b"), M("T1T2bd", "T1", "T2b", Len(-p / 2, y + h, z1, p / 2, y + h, z2)),
                M("DD2", "D", "D2", feed: dFeed), M("MD2d", "M", "D2", Len(0, y, z1, p, y, z2)),
                M("T1bT2b", "T1b", "T2b"), M("MT2b", "M2", "T2b"), M("M2D2", "M2", "D2"),
                M("DT2bd", "D", "T2b", Len(p, y, z1, p / 2, y + h, z2), dFeed), M("T2bD2", "T2b", "D2", feed: dFeed)
            };
            var stakes4 = new BambooTrussLayout.Stake[]
            {
                SiteDefaults.Anchor("anchor-A", -p, y, 0.09, 60),
                SiteDefaults.Anchor("anchor-D", p, y, 0.09, 120),
                new("anchor-A2", -p, z2, 0.09, y - BambooTrussLayout.HubHalf, 60),
                new("anchor-D2", p, z2, 0.09, y - BambooTrussLayout.HubHalf, 120)
            };
            var frontMembers = members.Where(m => m.Id is "AT1" or "T1M" or "AM" or "T1T2" or "MT2" or "MD" or "T2D").ToArray();
            var frontNodes = nodes.Where(n => n.Name is "A" or "M" or "D" or "T1" or "T2").ToArray();
            BambooTrussLayout.Site TwoLayer(BambooTrussLayout.StructureNode[] ns, BambooTrussLayout.StructureMember[] ms) =>
                SiteDefaults.Chosen with
                {
                    Structure = new BambooTrussLayout.StructureDefinition(ns, ms),
                    Stakes = stakes4,
                    FeedX = SiteDefaults.Chosen.FeedX,
                    FeedZ = SiteDefaults.Chosen.FeedZ,
                    WalkRAnchor = "placed-AM"
                };
            void Log(string s) { _out.WriteLine(s); Console.WriteLine(s); }
            bool Place(BambooTrussPlanner planner, string id)
            {
                if (planner.BuildMember(BambooTrussLayout.Def(id)!))
                {
                    Log($"  build {id}: ok stand={planner.LStake} placed={string.Join(",", planner.PlacedIds)}");
                    return true;
                }
                Log($"  build {id}: fail {planner.Error} stand={planner.LStake}");
                foreach (var d in planner.Diag.TakeLast(6)) Log("    diag " + d);
                var land = BambooTrussMotion.LandStep(planner, id, Log);
                Log($"  land {id}: {land.Ok} walked={land.Walked} {land.Note} stand={planner.LStake}");
                if (!land.Ok) return false;
                if (planner.BuildMember(BambooTrussLayout.Def(id)!))
                {
                    Log($"  build {id}: ok stand={planner.LStake} placed={string.Join(",", planner.PlacedIds)}");
                    return true;
                }
                Log($"  build {id} after land: fail {planner.Error} stand={planner.LStake}");
                return false;
            }
            void LandCase(string tag, BambooTrussLayout.Site site, string[] order)
            {
                BambooTrussLayout.Use(site);
                BambooTrussMotion.UseCell(Cell);
                Log($"case {tag}: members={BambooTrussLayout.Members.Count} supports={string.Join(",", BambooTrussLayout.SupportNodes)} feeds={BambooTrussLayout.UsesFeedSpots}");
                var planner = new BambooTrussPlanner(Cell, MotionConstraints.Current with { FixedMemberRule = false });
                Log($"  start {planner.Start()} {planner.Error} stand={planner.LStake}");
                var built = new List<string>();
                foreach (var id in order)
                    if (Place(planner, id)) built.Add(id);
                    else break;
                Log($"  placed {built.Count}/{order.Length}: {string.Join(" → ", built)} stand={planner.LStake}");
            }
            bool RelayMember(BambooTrussPlanner planner, string id, (string Node, string Dir)[] parks)
            {
                if (Place(planner, id)) return true;
                foreach (var (node, dir) in parks)
                {
                    var relay = BambooTrussLayout.RelayId(id, node, dir);
                    if (BambooTrussLayout.Def(relay) is null) continue;
                    var snap = planner.SaveDeep();
                    if (!Place(planner, relay)) { planner.RollbackDeep(snap); continue; }
                    if (Place(planner, id)) { Log($"  relay {id} via {relay}: ok stand={planner.LStake}"); return true; }
                    planner.RollbackDeep(snap);
                }
                Log($"  relay {id}: fail stand={planner.LStake}");
                return false;
            }
            bool RelayT2D(BambooTrussPlanner planner) =>
                RelayMember(planner, "T2D", new[] { ("A", "z+"), ("A", "z-"), ("M", "z+"), ("T1", "z+"), ("A2", "z+") });
            BambooTrussLayout.Use(TwoLayer(nodes, members));
            BambooTrussMotion.UseCell(Cell);
            var check = BambooSceneCheck.Run(Cell, null, new BambooSceneCheck.Options { Collision = true });
            Log(check.Summary);
            foreach (var d in check.Details) Log("  " + d);
            Log($"case full 24: members={BambooTrussLayout.Members.Count} supports={string.Join(",", BambooTrussLayout.SupportNodes)} feeds={BambooTrussLayout.UsesFeedSpots}");
            var build = new BambooTrussPlanner(Cell, MotionConstraints.Current with { FixedMemberRule = false });
            Log($"  start {build.Start()} {build.Error} stand={build.LStake}");
            var built = new List<string>();
            foreach (var id in new[] { "AT1", "T1M", "AM", "T1T2", "MT2", "MD" })
                if (Place(build, id)) built.Add(id);
                else { Log($"  stall {id}"); Log($"scripted placed {built.Count}/24: {string.Join(" → ", built)}"); return; }
            if (RelayT2D(build)) built.Add("T2D");
            else { Log($"scripted placed {built.Count}/24: {string.Join(" → ", built)}"); return; }
            var farRight = new[] { "DD2", "DT2bd", "T2bD2" };
            var rightOrder = new[] { "T1T2bd", "T1bT2b", "MT2b", "M2D2", "DD2", "DT2bd", "T2bD2" };
            var leftOrder = new[] { "AA2", "AT1b", "T1bM2", "AM2", "MM2", "T1T1b" };
            var restOrder = new[] { "T2T2b", "MD2d" }.Concat(leftOrder).Concat(rightOrder).Concat(new[] { "AM2d", "AT1bd" }).ToArray();
            var farParks = new[] { ("A", "z+"), ("A", "z-"), ("M", "z+"), ("M", "z-"), ("T1", "z+"), ("T2", "z+"), ("T2", "z-"), ("D", "z+"), ("D", "z-"), ("T2b", "z+"), ("D2", "z+"), ("M2", "z+"), ("T2", "90"), ("D", "90") };
            void Greedy(string tag, string[] order)
            {
                foreach (var id in order.Where(id => !built.Contains(id)))
                    if (Place(build, id)) built.Add(id);
                Log($"  {tag}: {built.Count}/24 stand={build.LStake} placed={string.Join(",", built)}");
            }
            bool StepOff(string stake)
            {
                if (build.LStake == stake) return true;
                if (build.LStake.StartsWith("placed-", StringComparison.Ordinal))
                {
                    foreach (var cane in build.Clampable(build.PlacedIds))
                    {
                        var snap = build.SaveDeep();
                        if (build.StepToStake("placed-" + cane, stake))
                        {
                            Log($"  step {cane} → {stake}: ok stand={build.LStake}");
                            return true;
                        }
                        build.RollbackDeep(snap);
                    }
                    Log($"  step → {stake}: fail {build.Error} stand={build.LStake}");
                    foreach (var d in build.Diag.TakeLast(6)) Log("    diag " + d);
                    return false;
                }
                if (!build.LStake.StartsWith("anchor-", StringComparison.Ordinal)) return false;
                var walkSnap = build.SaveDeep();
                var walked = build.WalkToAnchor(stake);
                Log($"  walk {stake}: {walked} {build.Error} stand={build.LStake}");
                if (!walked) build.RollbackDeep(walkSnap);
                return walked;
            }
            bool WalkOnto(string cane)
            {
                if (build.LStake == "placed-" + cane) return true;
                string last = "";
                foreach (var r in build.Clampable(build.PlacedIds))
                foreach (var ro in new[] { -0.06, 0.0, 0.06 })
                foreach (var lo in new[] { -0.06, 0.0, 0.06 })
                {
                    if (r == cane && Math.Abs(ro - lo) < 1e-9) continue;
                    var snap = build.SaveDeep();
                    if (build.WalkStep(r, ro, null, cane, lo, null, "walk → " + cane))
                    {
                        Log($"  walk onto {cane}: R {r} {ro:F2} L {lo:F2} stand={build.LStake}");
                        return true;
                    }
                    last = build.Error;
                    build.RollbackDeep(snap);
                }
                Log($"  walk onto {cane}: fail {last} stand={build.LStake}");
                return false;
            }
            bool WalkLeft()
            {
                foreach (var cane in new[] { "AT1", "AM", "T1M" })
                    if (WalkOnto(cane)) return true;
                if (WalkOnto("DD2") && (WalkOnto("AT1") || WalkOnto("AM") || WalkOnto("T1M"))) return true;
                if (WalkOnto("MT2") && WalkOnto("T1T2") && (WalkOnto("AT1") || WalkOnto("AM") || WalkOnto("T1M"))) return true;
                if (WalkOnto("T2D") && WalkOnto("MT2") && WalkOnto("T1T2") && (WalkOnto("AT1") || WalkOnto("AM") || WalkOnto("T1M"))) return true;
                return false;
            }
            WalkLeft();
            if (!built.Contains("T2T2b") && (WalkOnto("AT1") || WalkLeft()) && (Place(build, "T2T2b") || RelayMember(build, "T2T2b", farParks)))
                built.Add("T2T2b");
            Log($"  early ties: {built.Count}/24 stand={build.LStake} placed={string.Join(",", built)}");
            Greedy("right bay", rightOrder);
            foreach (var id in farRight.Where(id => !built.Contains(id)))
                if (RelayMember(build, id, farParks)) built.Add(id);
            WalkLeft();
            if (!built.Contains("MD2d") && (WalkOnto("AT1") || WalkLeft()) && Place(build, "MD2d"))
                built.Add("MD2d");
            Log($"  mid ties: {built.Count}/24 stand={build.LStake} placed={string.Join(",", built)}");
            WalkLeft();
            WalkOnto("AM");
            Greedy("left bay", leftOrder);
            if (!built.Contains("T1T1b") && WalkOnto("AM2") && Place(build, "T1T1b")) built.Add("T1T1b");
            if (!built.Contains("AM2d") && (WalkOnto("T1bM2") || WalkOnto("AA2") || WalkOnto("AT1")) && Place(build, "AM2d"))
                built.Add("AM2d");
            Greedy("late left", new[] { "AM2d", "AT1bd" });
            foreach (var cane in new[] { "T2D", "MD", "M2D2", "T2T2b" })
            {
                if (farRight.All(built.Contains)) break;
                if (!built.Contains(cane) || !WalkOnto(cane)) continue;
                Greedy($"far right on {cane}", farRight);
            }
            foreach (var anchor in new[] { "anchor-D", "anchor-D2" })
            {
                if (farRight.All(built.Contains)) break;
                if (!StepOff(anchor)) continue;
                Greedy($"far right from {anchor}", farRight);
            }
            foreach (var id in farRight.Where(id => !built.Contains(id)))
                if (RelayMember(build, id, farParks)) built.Add(id);
            Greedy("retry", restOrder);
            foreach (var cane in new[] { "T1bM2", "AM2", "AM", "AT1", "AA2", "T2D", "MD", "MT2", "T1T2", "DD2", "T2T2b", "T2bD2", "M2D2", "MM2", "MT2b", "T1T1b", "T1bT2b" })
            {
                if (built.Count == 24) break;
                if (!built.Contains(cane) || !WalkOnto(cane)) continue;
                Greedy($"on {cane}", restOrder);
            }
            foreach (var anchor in new[] { "anchor-D", "anchor-D2", "anchor-A2", "anchor-A" })
            {
                if (built.Count == 24) break;
                if (!StepOff(anchor)) continue;
                Greedy($"from {anchor}", restOrder);
            }
            Log($"scripted placed {built.Count}/24: {string.Join(" → ", built)} stand={build.LStake}");
        }
        finally
        {
            BambooTrussLayout.Use(old);
            BambooTrussMotion.UseCell(Cell);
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
