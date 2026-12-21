using System.Text.Json;
using Motus.Construction;
using Motus.Construction.Structures;
using Xunit.Abstractions;

namespace Motus.Core.Tests;

public class TemporarySupportOptimisationReferenceTests(ITestOutputHelper output)
{
    // Exact key indices and sample counts target the Linux x64 reference plan; see BambooTrussTests.IsPlanReferencePlatform.
    private static bool IsPlanReferencePlatform =>
        OperatingSystem.IsLinux() &&
        System.Runtime.InteropServices.RuntimeInformation.ProcessArchitecture == System.Runtime.InteropServices.Architecture.X64;

    static readonly Lazy<BambooIcdCell> LazyCell = new(() =>
    {
        var urdfPath = Path.GetFullPath(Path.Combine(
            AppContext.BaseDirectory, "..", "..", "..", "..", "..", "tests", "fixtures", "bamboo_icd", "bamboo_icd.urdf"));
        var cell = BambooIcdCell.LoadFile(urdfPath, BambooTrussLayout.StrutLength);
        BambooTrussLayout.Configure(cell);
        return cell;
    });

    static readonly Lazy<BambooTrussMotion.TrussBuild> LazyBuild = new(() =>
    {
        BambooTrussLayout.Use(BambooTrussLayout.Default);
        BambooTrussMotion.UseCell(LazyCell.Value);
        return BambooTrussMotion.Build();
    });

    static (BambooStructureGraph Graph, BambooTrussMotion.TrussBuild Build, BambooFrameStability.Settings Limits) LoadWarren()
    {
        var build = LazyBuild.Value;
        Assert.True(string.IsNullOrEmpty(build.Error), build.Error);
        var graph = BambooStructureGraph.FromLayout();
        var limits = new BambooFrameStability.Settings();
        Assert.Equal(15.0, limits.RobotMassKg);
        Assert.Equal(0.005, limits.MaxDeflectionM);
        Assert.Equal(50e6, limits.MaxStressPa);
        return (graph, build, limits);
    }

    [Fact]
    public void StagedFrame_EarlierPropRelease_PreservesHistoryAndEquilibriumWithoutReactivation()
    {
        var nodes = new[]
        {
            new FrameNode("A", 0, 0, 0),
            new FrameNode("B", 1, 0, 0),
            new FrameNode("C", 2, 0, 0),
        };
        var secHeavy = SectionProfile.Tube(0.015, 0.002).WithMaterial(ElasticMaterial.Bamboo(15e9, 700));
        var secLight = SectionProfile.Tube(0.015, 0.002).WithMaterial(ElasticMaterial.Bamboo(15e9, 0));
        var model = new FrameModel(
            nodes,
            new[]
            {
                new FrameMember("M1", "A", "B", secHeavy),
                new FrameMember("M2", "A", "B", secLight),
                new FrameMember("M3", "B", "C", secHeavy),
            },
            new[]
            {
                new FrameSupport("A"),
                new FrameSupport("B", FrameDofs.None, new[] { 1e5, 1e5, 1e5, 0d, 0d, 0d }),
            },
            (0, -9.81, 0), 4);

        var stages = new[]
        {
            new AssemblyStage("install-M1", new[] { "M1" }),
            new AssemblyStage("install-M2", new[] { "M2" }),
            new AssemblyStage("release-B", Array.Empty<string>()) { ReleasedSupports = new[] { "B" } },
            new AssemblyStage("install-M3", new[] { "M3" }),
        };

        var staged = StagedFrame.Prepare(model, stages);
        Assert.Equal(FrameStatus.Success, staged.Status);

        Assert.Contains(staged.Stage(1).Model.Supports, s => s.NodeId == "B");
        Assert.DoesNotContain(staged.Stage(2).Model.Supports, s => s.NodeId == "B");
        Assert.DoesNotContain(staged.Stage(3).Model.Supports, s => s.NodeId == "B");

        for (var k = 0; k < stages.Length; k++)
        {
            var eq = staged.Stage(k).CheckGlobalEquilibrium(staged.StateAfter(k));
            Assert.InRange(eq.ForceResidualNormN, 0, 1e-9);
            Assert.InRange(eq.MomentResidualNormNm, 0, 1e-9);
        }

        // Installation history is preserved vs bare reconstruct.
        var s3 = staged.StateAfter(3);
        var bareReconstruct = StagedFrame.Prepare(
            model with { Supports = new[] { new FrameSupport("A") } },
            new[] { new AssemblyStage("all", new[] { "M1", "M2", "M3" }) },
            StagingMode.Reconstruct);
        Assert.NotEqual(s3.MaxTranslationM, bareReconstruct.StateAfter(0).MaxTranslationM);

        // Verify public TemporarySpring + SolveWithTemporarySupports + ReleaseProps API surface.
        var bareFrame = PreparedFrame.Prepare(model with { Supports = new[] { new FrameSupport("A") } });
        var spring = TemporarySpring.Install(bareFrame.SelfWeight!, "B", FrameDofs.Uy, 1e5);
        var withProp = PreparedFrame.SolveWithTemporarySupports(bareFrame.Model, Array.Empty<MemberWrench>(), spring);
        Assert.Equal(0, spring.Reaction(withProp), 9);
    }

    [Fact]
    public void TemporarySupportOptimisation_SubsetsReactionsReleasesAndExports()
    {
        var (graph, build, limits) = LoadWarren();
        var motion = TemporarySupportOptimiser.PreparedMotion.Prepare(build, limits);

        // 1. Enumerate all 8 subsets at 1 MN/m bilateral (includes unbraced and 3-joint reference).
        var enumRes = TemporarySupportOptimiser.EnumerateSubsets(graph, motion, limits, 1e6);
        Assert.Empty(enumRes.Unresolved);
        Assert.Single(enumRes.RankedFeasible);
        Assert.Equal(7, enumRes.Infeasible.Count);

        var braced3 = enumRes.RankedFeasible[0];
        var unbraced = enumRes.AllCandidates.Single(c => c.SupportedNodes.Count == 0);
        var t1t2 = enumRes.AllCandidates.Single(c => c.SubsetKey == "T1+T2");
        var mOnly = enumRes.AllCandidates.Single(c => c.SubsetKey == "M");

        // Baseline reproduction assertions.
        Assert.False(unbraced.PassesDisplacementScreen);
        Assert.Equal("MD", unbraced.GoverningPeak!.Placement);
        Assert.Equal("MD:PTP via", unbraced.GoverningPeak.Label);
        if (IsPlanReferencePlatform) Assert.Equal(85, unbraced.GoverningPeak.KeyIndex);
        Assert.Equal(0, unbraced.GoverningPeak.LoadState);
        Assert.Equal("AM", unbraced.GoverningPeak.Clamp);
        Assert.InRange(unbraced.WorstTranslationM, 0.03457, 0.03459);

        Assert.Equal("M+T1+T2", braced3.SubsetKey);
        Assert.True(braced3.PassesDisplacementScreen);
        Assert.Equal("T2D", braced3.GoverningPeak!.Placement);
        Assert.Equal("T2D:PTP Place", braced3.GoverningPeak.Label);
        if (IsPlanReferencePlatform) Assert.Equal(137, braced3.GoverningPeak.KeyIndex);
        Assert.Equal(1, braced3.GoverningPeak.LoadState);
        Assert.Equal("MT2", braced3.GoverningPeak.Clamp);
        Assert.InRange(braced3.WorstTranslationM, 0.00317, 0.00318);
        Assert.InRange(braced3.FinalBracedSelfWeightM, 0.00000137, 0.00000139);
        Assert.InRange(braced3.FinalReleasedSelfWeightM, 0.00000146, 0.00000147);
        Assert.InRange(braced3.MaxForceBalanceResidualN, 0, 1e-9);
        Assert.InRange(braced3.MaxMomentBalanceResidualNm, 0, 1e-9);
        Assert.InRange(braced3.FinalReleaseForceBalanceResidualN, 0, 1e-12);
        Assert.InRange(braced3.FinalReleaseMomentBalanceResidualNm, 0, 1e-12);

        // Engineering limit reported separately from displacement screen (AT1 stress 50.027 MPa > 50.000 MPa).
        Assert.False(braced3.PassesEngineeringLimits);
        Assert.Contains("50.000 MPa", braced3.OtherLimitFailureNote);

        // Insufficient schemes rejected.
        Assert.False(t1t2.PassesDisplacementScreen);
        Assert.InRange(t1t2.WorstTranslationM, 0.00849, 0.00850);
        Assert.True(mOnly.WorstTranslationM > unbraced.WorstTranslationM);

        // 2. Stiffness sweep on M+T1+T2 (compact grid including verified bisection bracket) + revisit T1+T2 at 1e10 N/m.
        var sweepGrid = new[] { 1e3, 3e3, 1e4, 20246.7, 20257.6, 3e4, 1e5, 1e6, 1e10 };
        var sweep3 = TemporarySupportOptimiser.SweepStiffness(graph, motion, limits, new[] { "M", "T1", "T2" },
            sweepGrid, bisectionRelativeTolerance: 1e-3, maxBisectionIterations: 0);
        Assert.True(sweep3.GoverningSampleShifted);
        Assert.True(sweep3.NonMonotoneDetected);
        Assert.Equal(20257.6, sweep3.LowestPassingStiffnessNPerM);
        Assert.Equal(20246.7, sweep3.AdjacentFailingStiffnessNPerM);
        Assert.True(sweep3.LowestPassingPoint!.WorstTranslationM <= 0.005);
        Assert.True(sweep3.AdjacentFailingPoint!.WorstTranslationM > 0.005);

        // 3. Compression-only comparison, high-stiffness T1+T2 revisit, and release sequences in parallel.
        var sups3 = new[] { "M", "T1", "T2" }.Select(n => new BambooFrameStability.TemporaryJointSupport(n, 1e6)).ToArray();
        var s3 = limits with { TemporarySupports = sups3, JointBraceNPerM = 0 };
        var sRelM_MD = limits with
        {
            TemporarySupports = new[]
            {
                new BambooFrameStability.TemporaryJointSupport("M", 1e6, ReleaseAfterPlacement: "MD"),
                new BambooFrameStability.TemporaryJointSupport("T1", 1e6),
                new BambooFrameStability.TemporaryJointSupport("T2", 1e6),
            },
            JointBraceNPerM = 0
        };
        var sRelM_MT2 = limits with
        {
            TemporarySupports = new[]
            {
                new BambooFrameStability.TemporaryJointSupport("M", 1e6, ReleaseAfterPlacement: "MT2"),
                new BambooFrameStability.TemporaryJointSupport("T1", 1e6),
                new BambooFrameStability.TemporaryJointSupport("T2", 1e6),
            },
            JointBraceNPerM = 0
        };
        var sRelT1_MD = limits with
        {
            TemporarySupports = new[]
            {
                new BambooFrameStability.TemporaryJointSupport("M", 1e6),
                new BambooFrameStability.TemporaryJointSupport("T1", 1e6, ReleaseAfterPlacement: "MD"),
                new BambooFrameStability.TemporaryJointSupport("T2", 1e6),
            },
            JointBraceNPerM = 0
        };
        var sT1T2High = limits with
        {
            TemporarySupports = new[]
            {
                new BambooFrameStability.TemporaryJointSupport("T1", 1e10),
                new BambooFrameStability.TemporaryJointSupport("T2", 1e10),
            },
            JointBraceNPerM = 0
        };

        var batchTasks = new (BambooFrameStability.Settings Settings, TemporarySupportOptimiser.CompressionModel Model)[]
        {
            (s3, TemporarySupportOptimiser.CompressionModel.VerticalCompressionOnly),
            (s3, TemporarySupportOptimiser.CompressionModel.UnilateralYWithLateralGuides),
            (sT1T2High, TemporarySupportOptimiser.CompressionModel.BilateralAllAxes),
            (sRelM_MD, TemporarySupportOptimiser.CompressionModel.BilateralAllAxes),
            (sRelM_MD, TemporarySupportOptimiser.CompressionModel.BilateralAllAxes), // deterministic rerun
            (sRelM_MT2, TemporarySupportOptimiser.CompressionModel.BilateralAllAxes),
            (sRelT1_MD, TemporarySupportOptimiser.CompressionModel.BilateralAllAxes),
        };
        var batchOut = new TemporarySupportOptimiser.MotionEvaluation[batchTasks.Length];
        Parallel.For(0, batchTasks.Length, i =>
        {
            batchOut[i] = TemporarySupportOptimiser.EvaluateMotion(graph, motion, batchTasks[i].Settings, batchTasks[i].Model);
        });

        var vertOnly = batchOut[0];
        var uniYLat = batchOut[1];
        var t1t2High = batchOut[2];
        var relM_MD = batchOut[3];
        var relM_MD_rerun = batchOut[4];
        var relM_MT2 = batchOut[5];
        var relT1_MD = batchOut[6];

        // Bilateral reaction assertions (sign convention: force by support on structure, +Y up).
        var rM = braced3.PropReactions.Single(r => r.NodeId == "M");
        var rT1 = braced3.PropReactions.Single(r => r.NodeId == "T1");
        var rT2 = braced3.PropReactions.Single(r => r.NodeId == "T2");
        if (IsPlanReferencePlatform)
        {
            Assert.Equal(55, rM.TensionYSamples);
            Assert.Equal(2007, rT2.TensionYSamples);
        }
        else
        {
            Assert.True(rM.TensionYSamples > 0);
            Assert.True(rT2.TensionYSamples > 0);
        }
        Assert.Equal(0, rT1.TensionYSamples);
        Assert.True(rT2.ReversalX && rT2.ReversalY && rT2.ReversalZ);
        Assert.InRange(rT1.PeakResultantN, 153.9, 154.1);

        // Compression-only assertions.
        Assert.False(vertOnly.PassesDisplacementScreen);
        Assert.InRange(vertOnly.WorstTranslationM, 0.0334, 0.0335);
        Assert.True(uniYLat.PassesDisplacementScreen);
        Assert.InRange(uniYLat.WorstTranslationM, 0.00404, 0.00405);
        Assert.Equal(rT2.TensionYSamples, uniYLat.PropReactions.Single(r => r.NodeId == "T2").LiftedOffSamples);

        // T1+T2 still fails even at 1e10 N/m.
        Assert.False(t1t2High.PassesDisplacementScreen);
        Assert.InRange(t1t2High.WorstTranslationM, 0.00847, 0.00848);

        // Release-sequence assertions.
        Assert.True(relM_MD.PassesDisplacementScreen);
        Assert.False(relM_MD.AnyUnintendedReactivation);
        Assert.InRange(relM_MD.WorstTranslationM, 0.00266, 0.00267);
        Assert.True(relM_MD.WorstTranslationM < braced3.WorstTranslationM);
        Assert.InRange(relM_MD.FinalReleasedSelfWeightM, 0.00000150, 0.00000152);
        Assert.InRange(relM_MD.MaxForceBalanceResidualN, 0, 1e-9);
        Assert.InRange(relM_MD.MaxMomentBalanceResidualNm, 0, 1e-9);
        Assert.InRange(relM_MD.FinalReleaseForceBalanceResidualN, 0, 1e-12);
        Assert.InRange(relM_MD.FinalReleaseMomentBalanceResidualNm, 0, 1e-12);

        // Earlier releases before MD or of T1 fail the 5 mm screen.
        Assert.False(relM_MT2.PassesDisplacementScreen);
        Assert.False(relM_MT2.AnyUnintendedReactivation);
        Assert.False(relT1_MD.PassesDisplacementScreen);
        Assert.False(relT1_MD.AnyUnintendedReactivation);

        // Determinism check (exact bit-for-bit equality).
        Assert.Equal(relM_MD.WorstTranslationM, relM_MD_rerun.WorstTranslationM);
        Assert.Equal(relM_MD.FinalReleasedSelfWeightM, relM_MD_rerun.FinalReleasedSelfWeightM);
        Assert.Equal(
            relM_MD.PlacementPeaks.Select(p => (p.Placement, p.KeyIndex, p.SegmentFraction, p.TranslationM)),
            relM_MD_rerun.PlacementPeaks.Select(p => (p.Placement, p.KeyIndex, p.SegmentFraction, p.TranslationM)));

        output.WriteLine($"Verified: unbraced={unbraced.WorstTranslationM * 1000:F6} mm, braced3={braced3.WorstTranslationM * 1000:F6} mm, relM@MD={relM_MD.WorstTranslationM * 1000:F6} mm, uniY+Lat={uniYLat.WorstTranslationM * 1000:F6} mm, vertOnly={vertOnly.WorstTranslationM * 1000:F6} mm");

        // 4. Export SI tables when MOTUS_EVIDENCE_DIRECTORY is set.
        var evidDir = Environment.GetEnvironmentVariable("MOTUS_EVIDENCE_DIRECTORY");
        if (!string.IsNullOrEmpty(evidDir))
        {
            Directory.CreateDirectory(evidDir);
            File.WriteAllText(Path.Combine(evidDir, "temporary-support-candidates-si.csv"),
                TemporarySupportOptimiser.FormatCandidateTableCsv(enumRes));
            File.WriteAllText(Path.Combine(evidDir, "temporary-support-governing-samples-unbraced-si.csv"),
                TemporarySupportOptimiser.FormatGoverningSamplesCsv("unbraced", unbraced));
            File.WriteAllText(Path.Combine(evidDir, "temporary-support-governing-samples-braced3-si.csv"),
                TemporarySupportOptimiser.FormatGoverningSamplesCsv("braced-3-1MNm", braced3));
            File.WriteAllText(Path.Combine(evidDir, "temporary-support-governing-samples-release-M-after-MD-si.csv"),
                TemporarySupportOptimiser.FormatGoverningSamplesCsv("release-M-after-MD-1MNm", relM_MD));
            File.WriteAllText(Path.Combine(evidDir, "temporary-support-stiffness-sweep-si.json"),
                JsonSerializer.Serialize(sweep3, new JsonSerializerOptions { WriteIndented = true }));
            File.WriteAllText(Path.Combine(evidDir, "temporary-support-reactions-si.json"),
                JsonSerializer.Serialize(new
                {
                    signConvention = "Force/moment exerted BY support ON structure in global +X, +Y, +Z (Y-up, gravity -Y). Fy > 0 is upward compression; Fy < 0 is downward tension/uplift.",
                    bilateral = braced3.PropReactions,
                    verticalCompressionOnly = vertOnly.PropReactions,
                    unilateralYWithLateralGuides = uniYLat.PropReactions,
                }, new JsonSerializerOptions { WriteIndented = true }));
        }
    }

    [Fact]
    public void UnilateralLiftOff_RechecksEngineeringLimits_AndCatchesPostLiftOffViolation()
    {
        var (graph, build, baseLimits) = LoadWarren();
        var motion = TemporarySupportOptimiser.PreparedMotion.Prepare(build, baseLimits);
        var sups3 = new[] { "M", "T1", "T2" }
            .Select(n => new BambooFrameStability.TemporaryJointSupport(n, 1e6))
            .ToArray();

        // Generous 50 mm displacement screen with 110 MPa stress limit: passes bilaterally,
        // but post-lift-off active-set solve under VerticalCompressionOnly exceeds 110 MPa on MT2.
        var postLiftOffSettings = baseLimits with
        {
            TemporarySupports = sups3,
            JointBraceNPerM = 0,
            MaxDeflectionM = 0.05,
            MaxStressPa = 110e6,
        };
        var defaultUnilateralSettings = baseLimits with
        {
            TemporarySupports = sups3,
            JointBraceNPerM = 0,
        };

        var tasks = new (BambooFrameStability.Settings Settings, TemporarySupportOptimiser.CompressionModel Model)[]
        {
            (postLiftOffSettings, TemporarySupportOptimiser.CompressionModel.BilateralAllAxes),
            (postLiftOffSettings, TemporarySupportOptimiser.CompressionModel.VerticalCompressionOnly),
            (defaultUnilateralSettings, TemporarySupportOptimiser.CompressionModel.UnilateralYWithLateralGuides),
        };
        var evals = new TemporarySupportOptimiser.MotionEvaluation[tasks.Length];
        Parallel.For(0, tasks.Length, i =>
        {
            evals[i] = TemporarySupportOptimiser.EvaluateMotion(
                graph, motion, tasks[i].Settings, tasks[i].Model, collectAllSamples: false, verifyEverySampleEquilibrium: false);
        });

        var bilateral = evals[0];
        var vertOnly = evals[1];
        var uniYLat = evals[2];

        // Bilateral passes both displacement and engineering limits at 110 MPa.
        Assert.True(bilateral.Resolved);
        Assert.True(bilateral.PassesDisplacementScreen);
        Assert.True(bilateral.PassesEngineeringLimits);
        Assert.Null(bilateral.OtherLimitFailureNote);

        // Post-lift-off re-check catches the > 110 MPa stress violation even when displacement passes 50 mm.
        Assert.True(vertOnly.Resolved);
        Assert.True(vertOnly.PassesDisplacementScreen);
        Assert.False(vertOnly.PassesEngineeringLimits);
        Assert.NotNull(vertOnly.OtherLimitFailureNote);
        Assert.Contains("(unilateral)", vertOnly.OtherLimitFailureNote);
        Assert.Contains("110.000 MPa", vertOnly.OtherLimitFailureNote);

        // UnilateralYWithLateralGuides also re-checks engineering limits on the unilateral active-set solution.
        Assert.True(uniYLat.Resolved);
        Assert.True(uniYLat.PassesDisplacementScreen);
        Assert.False(uniYLat.PassesEngineeringLimits);
        Assert.NotNull(uniYLat.OtherLimitFailureNote);
        Assert.Contains("(unilateral)", uniYLat.OtherLimitFailureNote);
    }
}
