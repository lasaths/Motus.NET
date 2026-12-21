using System.Globalization;
using System.Text;
using Motus.Construction.Structures;
using Motus.Core;
using Motus.Geometry;
using K = Motus.Construction.BambooGripKinematics;
using Key = Motus.Construction.BambooIcdMotion.MotionKey;

namespace Motus.Construction;

/// <summary>
/// Deterministic temporary-support evaluation and optimisation on a verified nominal bamboo truss motion.
/// Preserves the assumed 15 kg robot mass, separate cane payload, 5 mm translation limit, shipped nominal motion,
/// default unbraced behaviour, and opt-in structural analysis.
/// <para>
/// Reaction sign convention: matches <see cref="FrameSolution.Reactions"/>, i.e., force/moment exerted BY the support
/// ON the structure in global +X, +Y, +Z (viewer coordinates, Y-up, gravity along -Y). Therefore Fy &gt; 0 is an upward
/// compressive prop reaction and Fy &lt; 0 is a downward tensile/uplift reaction where a compression-only prop lifts off.
/// </para>
/// <para>
/// Engineering limits (stress, shear, buckling, span divisor, second-order drift) are evaluated on the bilateral
/// coupled solution when <see cref="CompressionModel.BilateralAllAxes"/> is selected, and on the post-lift-off
/// unilateral active-set solution from <c>SolveUnilateralCached</c> when a compression-only model is active
/// (a reconstructed active-set solve on the same stage frame and loads, not an incremental history).
/// </para>
/// <para>
/// Screening only, not a physical brace design. Not checked: brace geometry and collision clearance, attachment and
/// foundation capacity, measured joint stiffness and slip, nonlinear (corotational) response under bracing, and
/// behaviour between sampled motion states.
/// </para>
/// </summary>
public static class TemporarySupportOptimiser
{
    public enum CompressionModel
    {
        BilateralAllAxes,
        VerticalCompressionOnly,
        UnilateralYWithLateralGuides,
    }

    public sealed record PropReactionSample(
        string Placement,
        int KeyIndex,
        double SegmentFraction,
        int LoadState,
        string Clamp,
        string NodeId,
        double FxN,
        double FyN,
        double FzN,
        double ResultantN,
        bool LiftedOff);

    public sealed record PropReactionSummary(
        string NodeId,
        int SampleCount,
        int TensionYSamples,
        int LiftedOffSamples,
        bool ReversalX,
        bool ReversalY,
        bool ReversalZ,
        double MinFxN,
        double MaxFxN,
        double MinFyN,
        double MaxFyN,
        double MinFzN,
        double MaxFzN,
        double PeakResultantN,
        PropReactionSample? PeakSample);

    public sealed record MotionEvaluation(
        IReadOnlyList<string> SupportedNodes,
        double CommonStiffnessNPerM,
        CompressionModel Model,
        bool Resolved,
        bool PassesDisplacementScreen,
        bool PassesEngineeringLimits,
        string? FailureNote,
        string? OtherLimitFailureNote,
        double WorstTranslationM,
        BambooBuildSearch.StagePeak? GoverningPeak,
        IReadOnlyList<BambooBuildSearch.StagePeak> PlacementPeaks,
        double FinalBracedSelfWeightM,
        double FinalReleasedSelfWeightM,
        double FinalReleasedRelativeResidual,
        double MaxForceBalanceResidualN,
        double MaxMomentBalanceResidualNm,
        double FinalReleaseForceBalanceResidualN,
        double FinalReleaseMomentBalanceResidualNm,
        bool AnyUnintendedReactivation,
        int TotalSamplesEvaluated,
        IReadOnlyList<PropReactionSummary> PropReactions,
        IReadOnlyList<PropReactionSample> AllPropSamples)
    {
        public string SubsetKey => SupportedNodes.Count == 0
            ? "(none)"
            : string.Join("+", SupportedNodes.OrderBy(x => x, StringComparer.Ordinal));
    }

    public sealed record SubsetEnumerationResult(
        double ReferenceStiffnessNPerM,
        IReadOnlyList<MotionEvaluation> RankedFeasible,
        IReadOnlyList<MotionEvaluation> Infeasible,
        IReadOnlyList<MotionEvaluation> Unresolved,
        IReadOnlyList<MotionEvaluation> AllCandidates);

    public sealed record StiffnessPoint(
        double StiffnessNPerM,
        bool Resolved,
        bool PassesDisplacementScreen,
        bool PassesEngineeringLimits,
        double WorstTranslationM,
        string? GoverningPlacement,
        int GoverningKeyIndex,
        double GoverningSegmentFraction,
        int GoverningLoadState,
        string? GoverningClamp,
        string? FailureNote);

    public sealed record StiffnessSweepResult(
        string SubsetKey,
        IReadOnlyList<string> SupportedNodes,
        double MinStiffnessNPerM,
        double MaxStiffnessNPerM,
        double BisectionRelativeTolerance,
        IReadOnlyList<StiffnessPoint> GridPoints,
        bool GoverningSampleShifted,
        IReadOnlyList<string> GoverningSampleTransitions,
        bool NonMonotoneDetected,
        IReadOnlyList<string> NonMonotoneNotes,
        double? LowestPassingStiffnessNPerM,
        double? AdjacentFailingStiffnessNPerM,
        StiffnessPoint? LowestPassingPoint,
        StiffnessPoint? AdjacentFailingPoint);

    public sealed record ReleasePlanEvaluation(
        string Label,
        IReadOnlyList<(string NodeId, string? ReleaseAfterPlacement)> Schedule,
        MotionEvaluation Evaluation,
        double SimultaneousFinalReleaseM,
        double SequentialFinalReleaseDiffM);

    /// <summary>Precomputed motion kinematics and link masses for fast repeated evaluation across support schemes.</summary>
    public sealed class PreparedMotion
    {
        internal sealed record SampleKinematics(double U, int Hold, bool Source, IReadOnlyList<LinkMass> Masses);
        internal sealed record KeySegment(int KeyIndex, Key Key, string ClampOn, bool ReleasesMember,
            string? ReleasedMember, bool ClearsPark, SampleKinematics[] Samples);
        internal sealed record PlacementPlan(string MemberId, KeySegment[] Segments);

        internal BambooTrussMotion.TrussBuild Build { get; }
        internal PlacementPlan[] Placements { get; }
        internal double RobotMassKg { get; }
        internal double MassPerMetre { get; }

        PreparedMotion(BambooTrussMotion.TrussBuild build, PlacementPlan[] placements, double robotMassKg, double massPerMetre)
        {
            Build = build; Placements = placements; RobotMassKg = robotMassKg; MassPerMetre = massPerMetre;
        }

        public static PreparedMotion Prepare(BambooTrussMotion.TrussBuild build, BambooFrameStability.Settings settings)
        {
            var s = settings.Validate();
            var constraints = MotionConstraints.Current;
            var ranges = PlacementKeyRanges(build);
            var plans = new PlacementPlan[ranges.Count];
            for (var pIdx = 0; pIdx < ranges.Count; pIdx++)
            {
                var (id, firstKey, lastKey) = ranges[pIdx];
                var payload = s.MassPerMetre * BambooTrussLayout.LengthOf(id);
                var segs = new List<KeySegment>(lastKey - firstKey + 1);
                string? parked = null;
                for (var i = firstKey; i <= lastKey; i++)
                {
                    var key = build.Keys[i];
                    var previous = build.Keys[i - 1];
                    var on = key.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true ? key.BaseOn[7..] : key.BaseOn;
                    if (on is null || key.BaseWorld is null || key.Base is not ("L" or "R"))
                        throw new InvalidDataException($"invalid clamp state on {on} at key {i}");
                    var root = key.Base == "L" ? K.Gripper.L : K.Gripper.R;
                    var clearsPark = false;
                    if (key.ReleasedMember is { } release)
                    {
                        if (BambooTrussLayout.IsRelay(release)) parked = release;
                    }
                    else if (parked is not null && key.Hold == 1)
                    {
                        parked = null;
                        clearsPark = true;
                    }

                    var rawSamples = BambooTrussPlanner.SegmentSamples(previous.Q, key.Q, previous.GR, key.GR,
                        previous.GL, key.GL, previous.Hold, key.Hold, constraints.VerifyStepDeg, constraints);
                    rawSamples.Insert(0, (0, previous.Hold));
                    if (key.ReleasedMember is not null) rawSamples.Add((1, previous.Hold));

                    var kin = new SampleKinematics[rawSamples.Count];
                    for (var si = 0; si < rawSamples.Count; si++)
                    {
                        var (u, hold) = rawSamples[si];
                        var source = hold != key.Hold;
                        var state = source ? previous : key;
                        var q = new double[previous.Q.Length];
                        for (var j = 0; j < q.Length; j++) q[j] = previous.Q[j] + (key.Q[j] - previous.Q[j]) * u;
                        var com = s.RobotComInBase is not null
                            ? s.RobotComInBase(new Key
                            {
                                Q = q, Base = key.Base, BaseWorld = key.BaseWorld, BaseOn = key.BaseOn,
                                Hold = hold, GR = previous.GR + u * (key.GR - previous.GR),
                                GL = previous.GL + u * (key.GL - previous.GL), Label = key.Label, LOn = key.LOn, ROn = key.ROn
                            })
                            : K.UniformCom(root, q);
                        var masses = new List<LinkMass>(2) { new("body", s.RobotMassKg, com.X, com.Y, com.Z) };
                        if (payload > 0 && hold == 1)
                        {
                            if (state.PayloadInRight is not { } held)
                                throw new InvalidDataException($"missing payload transform at {key.Label} (key {i})");
                            var jaw = K.Grippers(root, K.Identity(), q).R;
                            var center = K.Pos(K.Mul(jaw, Transforms.FromFrame(held)));
                            masses.Add(new LinkMass("body", payload, center.X, center.Y, center.Z));
                        }
                        kin[si] = new SampleKinematics(u, hold, source, masses);
                    }
                    segs.Add(new KeySegment(i, key, on, key.ReleasedMember is not null, key.ReleasedMember, clearsPark, kin));
                }
                plans[pIdx] = new PlacementPlan(id, segs.ToArray());
            }
            return new PreparedMotion(build, plans, s.RobotMassKg, s.MassPerMetre);
        }
    }

    /// <summary>Permanent non-anchor joints of <paramref name="graph"/> in deterministic ordinal order.</summary>
    public static IReadOnlyList<string> PermanentNonAnchorJoints(BambooStructureGraph graph) =>
        graph.Nodes
            .Where(n => !n.IsAnchor && !n.Name.EndsWith(":free", StringComparison.Ordinal))
            .Select(n => n.Name)
            .OrderBy(n => n, StringComparer.Ordinal)
            .ToArray();

    /// <summary>Map each placement in <paramref name="build"/> to its [FirstKey, LastKey] range in <c>build.Keys</c>.</summary>
    public static IReadOnlyList<(string MemberId, int FirstKey, int LastKey)> PlacementKeyRanges(BambooTrussMotion.TrussBuild build)
    {
        var ranges = new List<(string, int, int)>(build.Built.Count);
        var start = 1;
        foreach (var member in build.Built)
        {
            var cycle = build.Cycles.LastOrDefault(c => c.MemberId == member)
                ?? throw new InvalidDataException($"Missing cycle bound for placement '{member}'.");
            ranges.Add((member, start, cycle.LastKey));
            start = cycle.LastKey + 1;
        }
        return ranges;
    }

    /// <summary>Enumerate all 2^N subsets of permanent non-anchor joints at <paramref name="referenceStiffnessNPerM"/>.</summary>
    public static SubsetEnumerationResult EnumerateSubsets(
        BambooStructureGraph graph,
        PreparedMotion motion,
        BambooFrameStability.Settings baseSettings,
        double referenceStiffnessNPerM = 1e6,
        bool collectAllSamples = false)
    {
        var joints = PermanentNonAnchorJoints(graph);
        var count = 1 << joints.Count;
        var allArr = new MotionEvaluation[count];
        Parallel.For(0, count, mask =>
        {
            var subset = new List<string>();
            for (var bit = 0; bit < joints.Count; bit++)
                if ((mask & (1 << bit)) != 0) subset.Add(joints[bit]);
            var supports = subset.Select(id => new BambooFrameStability.TemporaryJointSupport(id, referenceStiffnessNPerM)).ToArray();
            allArr[mask] = EvaluateMotion(graph, motion, baseSettings with { TemporarySupports = supports, JointBraceNPerM = 0 },
                CompressionModel.BilateralAllAxes, collectAllSamples, verifyEverySampleEquilibrium: true);
        });
        var all = allArr.ToList();

        int Compare(MotionEvaluation a, MotionEvaluation b)
        {
            var c = a.SupportedNodes.Count.CompareTo(b.SupportedNodes.Count);
            if (c != 0) return c;
            c = a.WorstTranslationM.CompareTo(b.WorstTranslationM);
            if (c != 0) return c;
            return string.CompareOrdinal(a.SubsetKey, b.SubsetKey);
        }

        var unresolved = all.Where(e => !e.Resolved).OrderBy(e => e.SupportedNodes.Count).ThenBy(e => e.SubsetKey, StringComparer.Ordinal).ToList();
        var feasible = all.Where(e => e.Resolved && e.PassesDisplacementScreen).ToList();
        feasible.Sort(Compare);
        var infeasible = all.Where(e => e.Resolved && !e.PassesDisplacementScreen).ToList();
        infeasible.Sort(Compare);

        return new SubsetEnumerationResult(referenceStiffnessNPerM, feasible, infeasible, unresolved, all);
    }

    public static StiffnessSweepResult SweepStiffness(
        BambooStructureGraph graph,
        PreparedMotion motion,
        BambooFrameStability.Settings baseSettings,
        IReadOnlyList<string> nodes,
        IReadOnlyList<double>? gridNPerM = null,
        double bisectionRelativeTolerance = 1e-3,
        int maxBisectionIterations = 40)
    {
        var ordered = nodes.OrderBy(x => x, StringComparer.Ordinal).ToArray();
        var subsetKey = ordered.Length == 0 ? "(none)" : string.Join("+", ordered);
        var grid = (gridNPerM ?? DefaultStiffnessGrid()).OrderBy(x => x).ToArray();

        StiffnessPoint EvalAt(double k)
        {
            var supports = ordered.Select(id => new BambooFrameStability.TemporaryJointSupport(id, k)).ToArray();
            var e = EvaluateMotion(graph, motion, baseSettings with { TemporarySupports = supports, JointBraceNPerM = 0 },
                CompressionModel.BilateralAllAxes, collectAllSamples: false, verifyEverySampleEquilibrium: false);
            var g = e.GoverningPeak;
            return new StiffnessPoint(k, e.Resolved, e.PassesDisplacementScreen, e.PassesEngineeringLimits,
                e.WorstTranslationM, g?.Placement, g?.KeyIndex ?? -1, g?.SegmentFraction ?? 0,
                g?.LoadState ?? -1, g?.Clamp, e.FailureNote ?? e.OtherLimitFailureNote);
        }

        var ptsArr = new StiffnessPoint[grid.Length];
        Parallel.For(0, grid.Length, idx => { ptsArr[idx] = EvalAt(grid[idx]); });
        var points = ptsArr.ToList();
        var transitions = new List<string>();
        var nonMonotone = new List<string>();

        static string SampleId(StiffnessPoint p) =>
            $"{p.GoverningPlacement}@k{p.GoverningKeyIndex}(u={p.GoverningSegmentFraction:F4},h={p.GoverningLoadState},c={p.GoverningClamp})";

        for (var i = 1; i < points.Count; i++)
        {
            var prev = points[i - 1];
            var curr = points[i];
            if (!prev.Resolved || !curr.Resolved) continue;
            if (SampleId(prev) != SampleId(curr))
                transitions.Add($"{prev.StiffnessNPerM:G4}->{curr.StiffnessNPerM:G4} N/m: {SampleId(prev)} -> {SampleId(curr)}");
            if (curr.WorstTranslationM > prev.WorstTranslationM + 1e-12)
                nonMonotone.Add($"{prev.StiffnessNPerM:G4}->{curr.StiffnessNPerM:G4} N/m: {prev.WorstTranslationM * 1000:F6} -> {curr.WorstTranslationM * 1000:F6} mm");
        }

        var firstPassIdx = points.FindIndex(p => p.Resolved && p.PassesDisplacementScreen);
        double? lowestPass = firstPassIdx >= 0 ? points[firstPassIdx].StiffnessNPerM : null;
        double? adjFail = firstPassIdx > 0 ? points[firstPassIdx - 1].StiffnessNPerM : null;
        StiffnessPoint? lowestPassPt = firstPassIdx >= 0 ? points[firstPassIdx] : null;
        StiffnessPoint? adjFailPt = firstPassIdx > 0 ? points[firstPassIdx - 1] : null;

        if (firstPassIdx > 0 && adjFailPt is { Resolved: true, PassesDisplacementScreen: false } && lowestPassPt is not null)
        {
            var lo = adjFailPt;
            var hi = lowestPassPt;
            for (var iter = 0; iter < maxBisectionIterations; iter++)
            {
                if ((hi.StiffnessNPerM - lo.StiffnessNPerM) / hi.StiffnessNPerM <= bisectionRelativeTolerance) break;
                var midK = Math.Sqrt(lo.StiffnessNPerM * hi.StiffnessNPerM);
                var mid = EvalAt(midK);
                if (mid.Resolved && mid.PassesDisplacementScreen) hi = mid;
                else lo = mid;
            }
            lowestPass = hi.StiffnessNPerM;
            lowestPassPt = hi;
            adjFail = lo.StiffnessNPerM;
            adjFailPt = lo;
        }

        return new StiffnessSweepResult(
            subsetKey, ordered, grid[0], grid[^1], bisectionRelativeTolerance,
            points, transitions.Count > 0, transitions, nonMonotone.Count > 0, nonMonotone,
            lowestPass, adjFail, lowestPassPt, adjFailPt);
    }

    public static double[] DefaultStiffnessGrid() => new[]
    {
        1e3, 3e3, 1e4, 3e4, 1e5, 2e5, 5e5, 1e6, 2e6, 5e6, 1e7, 3e7, 1e8, 1e9, 1e10
    };

    public static IReadOnlyList<ReleasePlanEvaluation> EvaluateEarlierReleases(
        BambooStructureGraph graph,
        PreparedMotion motion,
        BambooFrameStability.Settings baseSettings,
        IReadOnlyList<string> nodes,
        double stiffnessNPerM)
    {
        var build = motion.Build;
        var ordered = nodes.OrderBy(x => x, StringComparer.Ordinal).ToArray();
        var results = new List<ReleasePlanEvaluation>();

        var baselineSupports = ordered.Select(id => new BambooFrameStability.TemporaryJointSupport(id, stiffnessNPerM)).ToArray();
        var baselineEval = EvaluateMotion(graph, motion, baseSettings with { TemporarySupports = baselineSupports, JointBraceNPerM = 0 },
            CompressionModel.BilateralAllAxes, collectAllSamples: false, verifyEverySampleEquilibrium: true);
        var simFinalM = baselineEval.FinalReleasedSelfWeightM;
        results.Add(new ReleasePlanEvaluation(
            "simultaneous-final",
            ordered.Select(id => (id, (string?)null)).ToArray(),
            baselineEval, simFinalM, 0));

        var firstAppearance = new Dictionary<string, int>(StringComparer.Ordinal);
        for (var i = 0; i < build.Built.Count; i++)
        {
            var e = graph.EdgeOf(build.Built[i]);
            firstAppearance.TryAdd(e.A, i);
            firstAppearance.TryAdd(e.B, i);
        }

        var candidates = new List<(string Label, BambooFrameStability.TemporaryJointSupport[] Supports, bool OnlyIfFeasible)>();
        foreach (var node in ordered)
        {
            var startIdx = firstAppearance[node];
            for (var pIdx = startIdx; pIdx < build.Built.Count - 1; pIdx++)
            {
                var relAfter = build.Built[pIdx];
                var supports = ordered.Select(id => new BambooFrameStability.TemporaryJointSupport(
                    id, stiffnessNPerM, id == node ? relAfter : null)).ToArray();
                candidates.Add(($"release-{node}-after-{relAfter}", supports, false));
            }
        }
        if (ordered.Length == 2)
        {
            var n0 = ordered[0];
            var n1 = ordered[1];
            for (var p0 = firstAppearance[n0]; p0 < build.Built.Count - 1; p0++)
            for (var p1 = firstAppearance[n1]; p1 < build.Built.Count - 1; p1++)
            {
                if (p0 == p1) continue;
                var r0 = build.Built[p0];
                var r1 = build.Built[p1];
                candidates.Add(($"staggered-{n0}@{r0},{n1}@{r1}", new[]
                {
                    new BambooFrameStability.TemporaryJointSupport(n0, stiffnessNPerM, r0),
                    new BambooFrameStability.TemporaryJointSupport(n1, stiffnessNPerM, r1),
                }, true));
            }
        }
        var evalArr = new ReleasePlanEvaluation?[candidates.Count];
        Parallel.For(0, candidates.Count, idx =>
        {
            var (label, supports, onlyIfFeasible) = candidates[idx];
            var eval = EvaluateMotion(graph, motion, baseSettings with { TemporarySupports = supports, JointBraceNPerM = 0 },
                CompressionModel.BilateralAllAxes, collectAllSamples: false, verifyEverySampleEquilibrium: true);
            if (!onlyIfFeasible || (eval.Resolved && eval.PassesDisplacementScreen))
                evalArr[idx] = new ReleasePlanEvaluation(label, supports.Select(s => (s.NodeId, s.ReleaseAfterPlacement)).ToArray(),
                    eval, simFinalM, eval.FinalReleasedSelfWeightM - simFinalM);
        });
        foreach (var item in evalArr) if (item is not null) results.Add(item);

        return results;
    }

    public static MotionEvaluation EvaluateMotion(
        BambooStructureGraph graph,
        PreparedMotion motion,
        BambooFrameStability.Settings settings,
        CompressionModel compressionModel = CompressionModel.BilateralAllAxes,
        bool collectAllSamples = false,
        bool verifyEverySampleEquilibrium = true)
    {
        ArgumentNullException.ThrowIfNull(graph);
        ArgumentNullException.ThrowIfNull(motion);
        var s = settings.Validate();
        var build = motion.Build;
        var body = new TreeForwardKinematics(new KinematicTree("body", new[] { new KinematicLink("body") },
            Array.Empty<KinematicJoint>(), 0, Array.Empty<int>()));

        var supportedNodes = s.TemporarySupports is not null
            ? s.TemporarySupports.Select(x => x.NodeId).OrderBy(x => x, StringComparer.Ordinal).ToArray()
            : s.JointBraceNPerM > 0
                ? PermanentNonAnchorJoints(graph).ToArray()
                : Array.Empty<string>();
        var commonK = s.TemporarySupports is { Count: > 0 }
            ? s.TemporarySupports[0].StiffnessNPerM
            : s.JointBraceNPerM;

        var releaseIndexByNode = new Dictionary<string, int>(StringComparer.Ordinal);
        if (s.TemporarySupports is not null)
        {
            foreach (var sup in s.TemporarySupports)
            {
                if (!string.IsNullOrEmpty(sup.ReleaseAfterPlacement))
                {
                    var idx = build.Built.IndexOf(sup.ReleaseAfterPlacement);
                    if (idx >= 0) releaseIndexByNode[sup.NodeId] = idx;
                }
            }
        }

        var placementPeaks = new List<BambooBuildSearch.StagePeak>(motion.Placements.Length);
        var placed = new List<string>(motion.Placements.Length);
        var allSamples = new List<PropReactionSample>();
        var reactionAcc = new Dictionary<string, ReactionAccumulator>(StringComparer.Ordinal);
        foreach (var node in supportedNodes) reactionAcc[node] = new ReactionAccumulator(node);

        double maxForceRes = 0, maxMomentRes = 0;
        var anyReactivation = false;
        var totalSamples = 0;
        string? fatalError = null;
        string? otherLimitFailure = null;
        var engineeringLimits = new CouplingOptions
        {
            SpanDivisor = s.SpanDivisor,
            MaxStressPa = s.MaxStressPa,
            MaxTranslationM = null,
            MinBucklingFactor = s.MinBucklingFactor,
            MaxShearPa = s.MaxShearPa,
            CheckSecondOrderDrift = s.CheckSecondOrderDrift
        };
        var couplingOnly = new CouplingOptions { MaxTranslationM = null };
        var checkedSelfWeightFrames = new HashSet<PreparedFrame>();

        void CheckReactivation(PreparedFrame? f, int currentPlacementIdx)
        {
            if (f is null) return;
            foreach (var (nodeId, relIdx) in releaseIndexByNode)
                if (currentPlacementIdx > relIdx && f.Model.Supports.Any(sup => sup.NodeId == nodeId))
                    anyReactivation = true;
        }

        // Cache unilateral PreparedFrames per (baseFrame, activeYMask) so we factorise at most 2^3 = 8 frames per stage.
        var uniCache = new Dictionary<(PreparedFrame, int), PreparedFrame?>();
        // Cache self-weight equilibrium baseline per PreparedFrame for O(1) equilibrium checks on every sample.
        var swEqCache = new Dictionary<PreparedFrame, (GlobalEquilibrium SwEq, Dictionary<string, FrameNode> Nodes)>();

        (GlobalEquilibrium SwEq, Dictionary<string, FrameNode> Nodes) GetFrameEqCache(PreparedFrame f)
        {
            if (!swEqCache.TryGetValue(f, out var cached))
            {
                cached = (f.CheckGlobalEquilibrium(f.SelfWeight!), f.Model.Nodes.ToDictionary(n => n.Id, StringComparer.Ordinal));
                swEqCache[f] = cached;
            }
            return cached;
        }

        void ObserveFastEquilibrium(FrameSolution sol, IReadOnlyList<MemberWrench>? wrenches)
        {
            var f = sol.Frame;
            var (swEq, nodesById) = GetFrameEqCache(f);
            var (fx, fy, fz) = swEq.ExternalForceN;
            var (mx, my, mz) = swEq.ExternalMomentNm;
            if (wrenches is not null)
            {
                foreach (var w in wrenches)
                {
                    var pt = f.EvaluateMember(f.SelfWeight!, w.MemberId, w.T).ReferenceFrame;
                    double px = pt[3], py = pt[7], pz = pt[11];
                    fx += w.Fx; fy += w.Fy; fz += w.Fz;
                    mx += py * w.Fz - pz * w.Fy + w.Mx;
                    my += pz * w.Fx - px * w.Fz + w.My;
                    mz += px * w.Fy - py * w.Fx + w.Mz;
                }
            }
            double rfx = 0, rfy = 0, rfz = 0, rmx = 0, rmy = 0, rmz = 0;
            foreach (var (nodeId, r) in sol.Reactions)
            {
                var n = nodesById[nodeId];
                rfx += r[0]; rfy += r[1]; rfz += r[2];
                rmx += n.Y * r[2] - n.Z * r[1] + r[3];
                rmy += n.Z * r[0] - n.X * r[2] + r[4];
                rmz += n.X * r[1] - n.Y * r[0] + r[5];
            }
            var fRes = FrameSolution.Norm(fx + rfx, fy + rfy, fz + rfz);
            var mRes = FrameSolution.Norm(mx + rmx, my + rmy, mz + rmz);
            if (fRes > maxForceRes) maxForceRes = fRes;
            if (mRes > maxMomentRes) maxMomentRes = mRes;
        }

        for (var pIdx = 0; pIdx < motion.Placements.Length; pIdx++)
        {
            var plan = motion.Placements[pIdx];
            var id = plan.MemberId;
            var installed = placed.Append(id).ToList();
            var model = BambooFrameStability.Model(graph, installed.Select(graph.EdgeOf).ToArray(), s);
            var (stages, beforeIndex, afterIndex) = BambooFrameStability.BuildStages(placed, id, s);
            var staged = StagedFrame.Prepare(model, stages);
            if (staged.Status != FrameStatus.Success)
            {
                fatalError = $"placement {id}: {staged.Note}";
                break;
            }

            var after = staged.Stage(afterIndex);
            var before = beforeIndex < 0 ? null : staged.Stage(beforeIndex);
            CheckReactivation(before, pIdx);
            CheckReactivation(after, pIdx);

            if (before is not null)
            {
                var eqB = GetFrameEqCache(before).SwEq;
                maxForceRes = Math.Max(maxForceRes, eqB.ForceResidualNormN);
                maxMomentRes = Math.Max(maxMomentRes, eqB.MomentResidualNormNm);
            }
            var eqA = GetFrameEqCache(after).SwEq;
            maxForceRes = Math.Max(maxForceRes, eqA.ForceResidualNormN);
            maxMomentRes = Math.Max(maxMomentRes, eqA.MomentResidualNormNm);

            if (compressionModel != CompressionModel.BilateralAllAxes)
            {
                var afterUni = SolveUnilateralCached(after, Array.Empty<MemberWrench>(), graph.Anchors, compressionModel, uniCache, out _, out var afterUniErr);
                if (afterUni is null) { fatalError = $"placement {id} unilateral self-weight: {afterUniErr}"; break; }
                if (otherLimitFailure is null && checkedSelfWeightFrames.Add(afterUni.Frame))
                {
                    var diag = new List<string>();
                    if (!StructureMountedRobot.CheckLimits(afterUni, engineeringLimits, diag))
                        otherLimitFailure = $"{id} self-weight (unilateral): {string.Join("; ", diag)}";
                }
            }
            else if (otherLimitFailure is null)
            {
                var diag = new List<string>();
                if (!StructureMountedRobot.CheckLimits(after.SelfWeight!, engineeringLimits, diag))
                    otherLimitFailure = $"{id} self-weight: {string.Join("; ", diag)}";
            }

            var active = before;
            BambooBuildSearch.SamplePeak? peak = null;
            FrameSolution? peakSol = null;
            IReadOnlyList<MemberWrench>? peakWrenches = null;

            foreach (var seg in plan.Segments)
            {
                var i = seg.KeyIndex;
                var key = seg.Key;
                var on = seg.ClampOn;
                var startFrame = active;
                if (seg.ReleasedMember is { } release)
                {
                    if (release == id) active = after;
                    else if (BambooTrussLayout.IsRelay(release) && BambooTrussLayout.Def(release) is { } def)
                    {
                        active = BambooBuildSearch.ParkedFrame(graph, placed, def, s);
                        if (active.Status != FrameStatus.Success) { fatalError = active.Note; break; }
                        CheckReactivation(active, pIdx);
                        var eqP = GetFrameEqCache(active).SwEq;
                        maxForceRes = Math.Max(maxForceRes, eqP.ForceResidualNormN);
                        maxMomentRes = Math.Max(maxMomentRes, eqP.MomentResidualNormNm);
                    }
                    else { fatalError = $"unexpected release of {release}"; break; }
                }
                else if (seg.ClearsPark)
                {
                    active = before;
                }

                var sourceMount = Attachment(startFrame, on, key.BaseWorld!);
                var targetMount = active == startFrame ? sourceMount : Attachment(active, on, key.BaseWorld!);

                foreach (var sm in seg.Samples)
                {
                    var frame = sm.Source ? startFrame : active;
                    var mount = sm.Source ? sourceMount : targetMount;
                    if (mount is null && (graph.Edges.Any(e => e.Id == on) || BambooTrussLayout.IsRelay(on)))
                    {
                        fatalError = $"clamp on inactive member {on} at key {i}";
                        break;
                    }

                    FrameSolution? sol = frame?.SelfWeight;
                    IReadOnlyList<MemberWrench>? externalWrenches = null;
                    var liftedNodes = new HashSet<string>(StringComparer.Ordinal);

                    if (mount is not null)
                    {
                        var evalOptions = compressionModel == CompressionModel.BilateralAllAxes
                            ? engineeringLimits
                            : couplingOnly;
                        var eval = StructureMountedRobot.Evaluate(frame!, body, sm.Masses, Array.Empty<double>(), mount, evalOptions);
                        if (eval.Solution is null) { fatalError = $"{key.Label} on {on}: {string.Join("; ", eval.Diagnostics)}"; break; }
                        if (!eval.WithinLimits && otherLimitFailure is null)
                            otherLimitFailure = $"{key.Label} on {on}: {string.Join("; ", eval.Diagnostics)}";
                        sol = eval.Solution;

                        if (compressionModel != CompressionModel.BilateralAllAxes)
                        {
                            externalWrenches = frame!.RecoverPointLoads(sol).ToArray();
                            var uni = SolveUnilateralCached(frame!, externalWrenches, graph.Anchors, compressionModel, uniCache, out liftedNodes, out var uniErr);
                            if (uni is null) { fatalError = $"{key.Label} unilateral: {uniErr}"; break; }
                            sol = uni;
                            if (otherLimitFailure is null)
                            {
                                var uniDiag = new List<string>();
                                if (!StructureMountedRobot.CheckLimits(sol, engineeringLimits, uniDiag))
                                    otherLimitFailure = $"{key.Label} on {on} (unilateral): {string.Join("; ", uniDiag)}";
                            }
                        }
                        else if (verifyEverySampleEquilibrium)
                        {
                            externalWrenches = frame!.RecoverPointLoads(sol).ToArray();
                        }
                    }
                    else if (sol is not null && compressionModel != CompressionModel.BilateralAllAxes)
                    {
                        var uni = SolveUnilateralCached(frame!, Array.Empty<MemberWrench>(), graph.Anchors, compressionModel, uniCache, out liftedNodes, out var uniErr);
                        if (uni is null) { fatalError = $"{key.Label} unilateral self-weight: {uniErr}"; break; }
                        sol = uni;
                        if (otherLimitFailure is null && checkedSelfWeightFrames.Add(sol.Frame))
                        {
                            var uniDiag = new List<string>();
                            if (!StructureMountedRobot.CheckLimits(sol, engineeringLimits, uniDiag))
                                otherLimitFailure = $"{key.Label} unilateral self-weight: {string.Join("; ", uniDiag)}";
                        }
                    }

                    if (sol is not null)
                    {
                        totalSamples++;
                        if (verifyEverySampleEquilibrium)
                            ObserveFastEquilibrium(sol, externalWrenches);

                        if (supportedNodes.Length > 0)
                        {
                            foreach (var node in supportedNodes)
                            {
                                var isLifted = liftedNodes.Contains(node);
                                var hasSupport = sol.Frame.Model.Supports.Any(sup => sup.NodeId == node && sup.Fixed == FrameDofs.None);
                                if (!hasSupport && !isLifted) continue;
                                var r = hasSupport && sol.Reactions.TryGetValue(node, out var rv) ? rv : new double[6];
                                var resultant = FrameSolution.Norm(r[0], r[1], r[2]);
                                var rs = new PropReactionSample(id, i, sm.U, sm.Hold, on, node, r[0], r[1], r[2], resultant, isLifted);
                                reactionAcc[node].Observe(rs);
                                if (collectAllSamples) allSamples.Add(rs);
                            }
                        }

                        var value = sol.MaxTranslationM;
                        if (peak is null || value > peak.TranslationM ||
                            (value == peak.TranslationM && (i < peak.Index || (i == peak.Index && sm.U < peak.U))))
                        {
                            peak = new BambooBuildSearch.SamplePeak(i, sm.U, on, sm.Hold, mount is not null, value,
                                sol.Frame.SelfWeight!.MaxTranslationM, s.RobotMassKg, s.RetainPeakFields ? sol : null);
                            peakSol = sol;
                            peakWrenches = externalWrenches ?? (mount is not null ? frame!.RecoverPointLoads(sol).ToArray() : null);
                        }
                    }
                }
                if (fatalError is not null) break;
            }
            if (fatalError is not null) break;

            if (peak is not null)
            {
                if (!verifyEverySampleEquilibrium && peakSol is not null)
                    ObserveFastEquilibrium(peakSol, peakWrenches);
                var endKey = build.Keys[peak.Index];
                var startKey = build.Keys[Math.Max(0, peak.Index - 1)];
                placementPeaks.Add(new BambooBuildSearch.StagePeak(id, peak.Index, endKey.Label, peak.U,
                    BambooPeakReplay.PlaybackFraction(startKey, endKey, peak.U), peak.Clamp,
                    peak.Hold == 1, peak.Mounted, peak.TranslationM)
                {
                    RobotMassKg = peak.RobotMassKg,
                    LoadState = peak.Hold,
                    SelfWeightTranslationM = peak.SelfWeightTranslationM,
                    Solution = peak.Solution
                });
            }
            placed.Add(id);
        }

        double finalBracedM = double.NaN, finalReleasedM = double.NaN, finalRelRes = double.NaN;
        double finalForceRes = double.NaN, finalMomentRes = double.NaN;
        if (fatalError is null)
        {
            var fullModel = BambooFrameStability.Model(graph, build.Built.Select(graph.EdgeOf).ToArray(), s);
            var (fullStages, _, _) = BambooFrameStability.BuildStages(build.Built, null, s, includeFinalReleases: true);
            var history = StagedFrame.Prepare(fullModel, fullStages);
            if (history.Status != FrameStatus.Success)
            {
                fatalError = $"final staged build: {history.Note}";
            }
            else
            {
                var finalState = history.StateAfter(fullStages.Length - 1);
                finalBracedM = finalState.MaxTranslationM;
                var remainingProps = finalState.Frame.Model.Supports
                    .Where(sup => sup.Fixed == FrameDofs.None && sup.Springs is not null && sup.Springs.Any(k => k > 0))
                    .Select(sup => sup.NodeId)
                    .ToHashSet(StringComparer.Ordinal);
                FrameSolution releasedState;
                if (remainingProps.Count == 0)
                {
                    releasedState = finalState;
                }
                else if (!PreparedFrame.TryReleaseProps(finalState, remainingProps, out var rel, out _, out var relNote))
                {
                    fatalError = $"final release: {relNote}";
                    releasedState = finalState;
                }
                else
                {
                    releasedState = rel!;
                }

                if (fatalError is null)
                {
                    finalReleasedM = releasedState.MaxTranslationM;
                    finalRelRes = releasedState.RelativeResidual;
                    var eqFinal = releasedState.Frame.CheckGlobalEquilibrium(releasedState);
                    finalForceRes = eqFinal.ForceResidualNormN;
                    finalMomentRes = eqFinal.MomentResidualNormNm;
                }
            }
        }

        var governing = placementPeaks.Count > 0 ? placementPeaks.MaxBy(p => p.TranslationM) : null;
        var worstM = governing?.TranslationM ?? double.PositiveInfinity;
        var resolved = fatalError is null && double.IsFinite(worstM);
        var passesDisp = resolved && worstM <= s.MaxDeflectionM;
        var passesEng = passesDisp && otherLimitFailure is null;

        return new MotionEvaluation(
            supportedNodes, commonK, compressionModel, resolved, passesDisp, passesEng,
            fatalError, otherLimitFailure, worstM, governing, placementPeaks,
            finalBracedM, finalReleasedM, finalRelRes,
            maxForceRes, maxMomentRes, finalForceRes, finalMomentRes,
            anyReactivation, totalSamples,
            supportedNodes.Select(n => reactionAcc[n].ToSummary()).ToArray(),
            allSamples);
    }

    static FrameSolution? SolveUnilateralCached(
        PreparedFrame baseFrame,
        IReadOnlyList<MemberWrench> externalWrenches,
        IReadOnlySet<string> anchors,
        CompressionModel model,
        Dictionary<(PreparedFrame, int), PreparedFrame?> cache,
        out HashSet<string> liftedNodes,
        out string? error)
    {
        liftedNodes = new HashSet<string>(StringComparer.Ordinal);
        error = null;
        var springNodes = baseFrame.Model.Supports
            .Where(s => s.Fixed == FrameDofs.None && s.Springs is not null && !anchors.Contains(s.NodeId))
            .Select(s => s.NodeId)
            .Distinct(StringComparer.Ordinal)
            .OrderBy(x => x, StringComparer.Ordinal)
            .ToArray();

        if (springNodes.Length == 0)
            return baseFrame.Solve(externalWrenches);

        var activeMask = (1 << springNodes.Length) - 1;
        for (var iter = 0; iter <= 1 << springNodes.Length; iter++)
        {
            if (!cache.TryGetValue((baseFrame, activeMask), out var trialFrame))
            {
                var modifiedSupports = new List<FrameSupport>();
                foreach (var sup in baseFrame.Model.Supports)
                {
                    if (sup.Fixed != FrameDofs.None || anchors.Contains(sup.NodeId) || sup.Springs is null)
                    {
                        modifiedSupports.Add(sup);
                        continue;
                    }
                    var bit = Array.IndexOf(springNodes, sup.NodeId);
                    var yActive = bit >= 0 && ((activeMask & (1 << bit)) != 0);
                    var k = (double[])sup.Springs.Clone();
                    if (model == CompressionModel.VerticalCompressionOnly)
                    {
                        k[0] = 0; k[2] = 0; k[3] = 0; k[4] = 0; k[5] = 0;
                        if (!yActive) k[1] = 0;
                    }
                    else if (model == CompressionModel.UnilateralYWithLateralGuides)
                    {
                        if (!yActive) k[1] = 0;
                    }
                    if (k.Any(v => v > 0))
                        modifiedSupports.Add(new FrameSupport(sup.NodeId, FrameDofs.None, k));
                }
                var f = PreparedFrame.Prepare(baseFrame.Model with { Supports = modifiedSupports });
                trialFrame = f.Status == FrameStatus.Success ? f : null;
                cache[(baseFrame, activeMask)] = trialFrame;
            }
            if (trialFrame is null)
            {
                error = "unilateral active-set frame became a mechanism";
                return null;
            }
            var sol = trialFrame.Solve(externalWrenches);
            var nextMask = activeMask;
            for (var bit = 0; bit < springNodes.Length; bit++)
            {
                var node = springNodes[bit];
                var isAct = (activeMask & (1 << bit)) != 0;
                if (isAct)
                {
                    var ry = sol.Reactions.TryGetValue(node, out var r) ? r[1] : 0;
                    if (ry < -1e-9) nextMask &= ~(1 << bit);
                }
                else
                {
                    var uy = sol.Node(node).Y;
                    if (uy < -1e-12) nextMask |= 1 << bit;
                }
            }
            if (nextMask == activeMask)
            {
                for (var bit = 0; bit < springNodes.Length; bit++)
                    if ((activeMask & (1 << bit)) == 0) liftedNodes.Add(springNodes[bit]);
                return sol;
            }
            activeMask = nextMask;
        }
        error = "unilateral active-set did not converge";
        return null;
    }

    static RobotAttachment? Attachment(PreparedFrame? frame, string on, double[] pose)
    {
        if (frame is null || !frame.Model.Members.Any(m => m.Id == on)) return null;
        var a = frame.EvaluateMember(frame.SelfWeight!, on, 0).ReferenceFrame;
        var b = frame.EvaluateMember(frame.SelfWeight!, on, 1).ReferenceFrame;
        double dx = b[3] - a[3], dy = b[7] - a[7], dz = b[11] - a[11];
        var t = Math.Clamp(((pose[3] - a[3]) * dx + (pose[7] - a[7]) * dy + (pose[11] - a[11]) * dz)
            / (dx * dx + dy * dy + dz * dz), 0, 1);
        var reference = frame.EvaluateMember(frame.SelfWeight!, on, t).ReferenceFrame;
        return new RobotAttachment(on, t, K.Mul(K.Inv(reference), pose));
    }

    public static string FormatCandidateTableCsv(SubsetEnumerationResult result)
    {
        var sb = new StringBuilder();
        sb.AppendLine("rank_group,rank,subset,support_count,stiffness_N_per_m,resolved,passes_5mm_screen,passes_eng_limits,worst_translation_m,governing_placement,governing_key_index,governing_segment_fraction,governing_load_state,governing_clamp,final_braced_self_weight_m,final_released_self_weight_m,max_force_balance_residual_N,max_moment_balance_residual_Nm,failure_note");
        void AppendGroup(string group, IReadOnlyList<MotionEvaluation> list)
        {
            for (var i = 0; i < list.Count; i++)
            {
                var e = list[i];
                var g = e.GoverningPeak;
                sb.AppendLine(string.Join(",",
                    group,
                    (i + 1).ToString(CultureInfo.InvariantCulture),
                    e.SubsetKey,
                    e.SupportedNodes.Count.ToString(CultureInfo.InvariantCulture),
                    e.CommonStiffnessNPerM.ToString("G12", CultureInfo.InvariantCulture),
                    e.Resolved ? "true" : "false",
                    e.PassesDisplacementScreen ? "true" : "false",
                    e.PassesEngineeringLimits ? "true" : "false",
                    e.WorstTranslationM.ToString("G12", CultureInfo.InvariantCulture),
                    g?.Placement ?? "",
                    (g?.KeyIndex ?? -1).ToString(CultureInfo.InvariantCulture),
                    (g?.SegmentFraction ?? 0).ToString("G12", CultureInfo.InvariantCulture),
                    (g?.LoadState ?? -1).ToString(CultureInfo.InvariantCulture),
                    g?.Clamp ?? "",
                    e.FinalBracedSelfWeightM.ToString("G12", CultureInfo.InvariantCulture),
                    e.FinalReleasedSelfWeightM.ToString("G12", CultureInfo.InvariantCulture),
                    e.MaxForceBalanceResidualN.ToString("G12", CultureInfo.InvariantCulture),
                    e.MaxMomentBalanceResidualNm.ToString("G12", CultureInfo.InvariantCulture),
                    CsvQuote(e.FailureNote ?? e.OtherLimitFailureNote ?? "")));
            }
        }
        AppendGroup("feasible", result.RankedFeasible);
        AppendGroup("infeasible", result.Infeasible);
        AppendGroup("unresolved", result.Unresolved);
        return sb.ToString();
    }

    public static string FormatGoverningSamplesCsv(string schemeLabel, MotionEvaluation eval)
    {
        var sb = new StringBuilder();
        sb.AppendLine("scheme,subset,stiffness_N_per_m,compression_model,placement,key_index,label,segment_fraction,playback_fraction,clamp,load_state,robot_on_frame,translation_m,self_weight_translation_m,robot_mass_kg");
        foreach (var p in eval.PlacementPeaks)
        {
            sb.AppendLine(string.Join(",",
                schemeLabel,
                eval.SubsetKey,
                eval.CommonStiffnessNPerM.ToString("G12", CultureInfo.InvariantCulture),
                eval.Model.ToString(),
                p.Placement,
                p.KeyIndex.ToString(CultureInfo.InvariantCulture),
                CsvQuote(p.Label),
                p.SegmentFraction.ToString("G12", CultureInfo.InvariantCulture),
                p.PlaybackFraction.ToString("G12", CultureInfo.InvariantCulture),
                p.Clamp,
                p.LoadState.ToString(CultureInfo.InvariantCulture),
                p.RobotOnFrame ? "true" : "false",
                p.TranslationM.ToString("G12", CultureInfo.InvariantCulture),
                p.SelfWeightTranslationM.ToString("G12", CultureInfo.InvariantCulture),
                (p.RobotMassKg ?? 0).ToString("G12", CultureInfo.InvariantCulture)));
        }
        return sb.ToString();
    }

    static string CsvQuote(string value) => "\"" + value.Replace("\"", "'") + "\"";

    sealed class ReactionAccumulator(string nodeId)
    {
        int count, tensionY, lifted;
        double minX = double.PositiveInfinity, maxX = double.NegativeInfinity;
        double minY = double.PositiveInfinity, maxY = double.NegativeInfinity;
        double minZ = double.PositiveInfinity, maxZ = double.NegativeInfinity;
        double peakRes = -1;
        PropReactionSample? peakSample;

        public void Observe(PropReactionSample s)
        {
            count++;
            if (s.LiftedOff) lifted++;
            if (s.FyN < -1e-9) tensionY++;
            if (s.FxN < minX) minX = s.FxN;
            if (s.FxN > maxX) maxX = s.FxN;
            if (s.FyN < minY) minY = s.FyN;
            if (s.FyN > maxY) maxY = s.FyN;
            if (s.FzN < minZ) minZ = s.FzN;
            if (s.FzN > maxZ) maxZ = s.FzN;
            if (s.ResultantN > peakRes) { peakRes = s.ResultantN; peakSample = s; }
        }

        public PropReactionSummary ToSummary() => count == 0
            ? new(nodeId, 0, 0, 0, false, false, false, 0, 0, 0, 0, 0, 0, 0, null)
            : new(nodeId, count, tensionY, lifted,
                minX < -1e-9 && maxX > 1e-9,
                minY < -1e-9 && maxY > 1e-9,
                minZ < -1e-9 && maxZ > 1e-9,
                minX, maxX, minY, maxY, minZ, maxZ, peakRes, peakSample);
    }
}
