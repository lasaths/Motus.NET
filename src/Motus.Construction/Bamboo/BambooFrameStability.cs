using Motus.Construction.Structures;

namespace Motus.Construction;

/// <summary>
/// Static check of a partial structure: the placed members as a linear-elastic 3D Euler–Bernoulli frame with rigid
/// connectors and fully fixed anchor nodes, loaded by self-weight (gravity along viewer −Y) and, optionally, the robot
/// clamped on one member. Answers "does the partial structure stand, and how far does it sag" so the build search can
/// drop or demote build states that would not (<see cref="BambooBuildSearch.Options.Stability"/>).
/// <para>
/// Approximate by design (it is a feasibility filter, not a structural design check): small displacements, no
/// uniform tubes, rigid connections and a vertical robot force sampled at nodes and midpoints.
/// Use a coupled motion check for eccentric loads and individual grip reactions.
/// </para>
/// </summary>
public static class BambooFrameStability
{
    const double Gravity = 9.81;


    /// <summary>
    /// Temporary bilateral translational support at a permanent non-anchor joint from first appearance until optional release.
    /// Parked free tips and permanent anchors are never braced by this entry.
    /// </summary>
    public sealed record TemporaryJointSupport(
        string NodeId,
        double StiffnessNPerM,
        string? ReleaseAfterPlacement = null);

    public sealed record Settings
    {
        /// <summary>Retain the solved first-order field for rendering each accepted stage peak.
        /// Opt in only when the extra memory for frame factors and sample results is acceptable.</summary>
        public bool RetainPeakFields { get; init; }

        /// <summary>Young's modulus of the cane along the fibre (Pa); bamboo culm ≈ 10–20 GPa.</summary>
        public double YoungModulusPa { get; init; } = 15e9;
        /// <summary>Cane density (kg/m³); bamboo culm ≈ 600–800.</summary>
        public double DensityKgM3 { get; init; } = 700;
        /// <summary>Cane outer radius (m); default the cell's strut radius.</summary>
        public double OuterRadiusM { get; init; } = BambooIcdCell.StrutRadius;
        /// <summary>Cane wall thickness (m); at least the outer radius means a solid rod.</summary>
        public double WallM { get; init; } = 0.002;
        /// <summary>Assumed all-up robot mass in kg, including grippers and excluding the separately modelled cane. The 15 kg scenario is unmeasured.</summary>
        public double RobotMassKg { get; init; } = 15.0;
        /// <summary>Measured centre of mass in the clamped gripper frame (m), excluding payload.
        /// Null distributes robot mass uniformly along the six segments.</summary>
        public Func<BambooIcdMotion.MotionKey, (double X, double Y, double Z)>? RobotComInBase { get; init; }
        public MatrixStorage Storage { get; init; }
        public double? SpanDivisor { get; init; }
        public double? FitToleranceM { get; init; }
        /// <summary>Also screen confirmed poses against deformed member capsules and the captured static environment.</summary>
        public bool CheckDeformedCollisions { get; init; }
        public GripCapacity? ClampCapacity { get; init; }
        public bool CheckSecondOrderDrift { get; init; }
        public double? MaxShearPa { get; init; }
        public double? MinBucklingFactor { get; init; }
        /// <summary>Reject a build state whose largest node displacement exceeds this (m).</summary>
        public double MaxDeflectionM { get; init; } = 0.005;
        /// <summary>Reject a build state whose largest axial + bending stress exceeds this (Pa); bamboo bending strength ≈ 100–200 MPa.</summary>
        public double MaxStressPa { get; init; } = 50e6;
        /// <summary>Ranking term: added to a candidate's rank per metre of self-weight sag (0 = filter only).</summary>
        public double RankPerMetre { get; init; } = 10;
        /// <summary>Beam elements per member.</summary>
        public int ElementsPerMember { get; init; } = 8;

        /// <summary>Optional temporary joint supports applied from first appearance until optional placement-boundary release. Null = unbraced default.</summary>
        public IReadOnlyList<TemporaryJointSupport>? TemporarySupports { get; init; }

        /// <summary>Optional uniform translational spring stiffness (N/m) applied to all permanent non-anchor joints when <see cref="TemporarySupports"/> is null. Default 0 = unbraced.</summary>
        public double JointBraceNPerM { get; init; }

        internal Settings Validate()
        {
            if (ClampCapacity is { } capacity)
            {
                StructuralInputs.Limit(capacity.MaxForceN, nameof(capacity.MaxForceN));
                StructuralInputs.Limit(capacity.MaxMomentNm, nameof(capacity.MaxMomentNm));
            }
            StructuralInputs.Limit(MaxShearPa, nameof(MaxShearPa));
            if (!Enum.IsDefined(Storage)) throw new ArgumentOutOfRangeException(nameof(Storage));
            StructuralInputs.Limit(SpanDivisor, nameof(SpanDivisor), true);
            StructuralInputs.Limit(FitToleranceM, nameof(FitToleranceM));
            StructuralInputs.Limit(MinBucklingFactor, nameof(MinBucklingFactor), true);
            if (!(YoungModulusPa > 0) || !double.IsFinite(YoungModulusPa)) throw new ArgumentOutOfRangeException(nameof(YoungModulusPa));
            if (!(DensityKgM3 >= 0) || !double.IsFinite(DensityKgM3)) throw new ArgumentOutOfRangeException(nameof(DensityKgM3));
            if (!(OuterRadiusM > 0) || !double.IsFinite(OuterRadiusM)) throw new ArgumentOutOfRangeException(nameof(OuterRadiusM));
            if (!(WallM > 0) || !double.IsFinite(WallM)) throw new ArgumentOutOfRangeException(nameof(WallM));
            if (!(RobotMassKg >= 0) || !double.IsFinite(RobotMassKg)) throw new ArgumentOutOfRangeException(nameof(RobotMassKg));
            StructuralInputs.Limit(MaxDeflectionM, nameof(MaxDeflectionM), true);
            StructuralInputs.Limit(MaxStressPa, nameof(MaxStressPa), true);
            if (!(RankPerMetre >= 0) || !double.IsFinite(RankPerMetre)) throw new ArgumentOutOfRangeException(nameof(RankPerMetre));
            if (ElementsPerMember is < 1 or > 64) throw new ArgumentOutOfRangeException(nameof(ElementsPerMember));
            if (TemporarySupports is not null)
            {
                var seenNodes = new HashSet<string>(StringComparer.Ordinal);
                foreach (var sup in TemporarySupports)
                {
                    if (sup is null || string.IsNullOrWhiteSpace(sup.NodeId))
                        throw new ArgumentException("Temporary support node ID is required", nameof(TemporarySupports));
                    if (!seenNodes.Add(sup.NodeId))
                        throw new ArgumentException($"Duplicate temporary support for node '{sup.NodeId}'", nameof(TemporarySupports));
                    if (!(sup.StiffnessNPerM > 0) || !double.IsFinite(sup.StiffnessNPerM))
                        throw new ArgumentOutOfRangeException(nameof(TemporarySupports), $"Support stiffness for '{sup.NodeId}' must be finite and positive");
                }
            }
            return this;
        }

        internal double Area => Math.PI * (OuterRadiusM * OuterRadiusM - Math.Pow(Math.Max(0, OuterRadiusM - WallM), 2));
        internal double I => Math.PI / 4 * (Math.Pow(OuterRadiusM, 4) - Math.Pow(Math.Max(0, OuterRadiusM - WallM), 4));
        /// <summary>Cane mass per metre (kg/m).</summary>
        public double MassPerMetre => DensityKgM3 * Area;
    }

    /// <param name="Ok">Every placed member reaches an anchor and both limits hold.</param>
    /// <param name="MaxDeflectionM">Largest displacement (m), worst over the robot-load positions.</param>
    /// <param name="MaxStressPa">Largest |N|/A + |M|·r/I over the members (Pa).</param>
    /// <param name="Note">One-line summary, with the failed limit when not ok.</param>
    public sealed record Report(bool Ok, double MaxDeflectionM, double MaxStressPa, string Note);

    /// <summary>
    /// Check the frame of <paramref name="placed"/> under self-weight; with <paramref name="clampedMember"/>, also under
    /// the robot (<see cref="Settings.RobotMassKg"/> + <paramref name="payloadKg"/>) at every node and element midpoint of
    /// that member, reporting the worst case.
    /// </summary>
    public static Report Check(BambooStructureGraph graph, IEnumerable<string> placed, Settings? settings = null,
        string? clampedMember = null, double payloadKg = 0)
    {
        ArgumentNullException.ThrowIfNull(graph);
        var s = (settings ?? new Settings()).Validate();
        var ids = placed.ToHashSet(StringComparer.Ordinal);
        var edges = graph.Edges.Where(e => ids.Contains(e.Id)).ToList();
        StructuralInputs.Limit(payloadKg, nameof(payloadKg));
        if (edges.Count != ids.Count || (clampedMember is not null && !ids.Contains(clampedMember)))
            return new Report(false, double.PositiveInfinity, double.PositiveInfinity, "unknown or unplaced member");
        if (edges.Count == 0) return new Report(true, 0, 0, "empty structure");

        // Every placed member must be connected to an anchor (otherwise it has no support at all).
        var reached = new HashSet<string>(graph.Anchors, StringComparer.Ordinal);
        for (var grown = true; grown;)
        {
            grown = false;
            foreach (var e in edges)
                if (reached.Contains(e.A) != reached.Contains(e.B)) { reached.Add(e.A); reached.Add(e.B); grown = true; }
        }
        var loose = edges.Where(e => !reached.Contains(e.A)).Select(e => e.Id).ToList();
        if (loose.Count > 0) return new Report(false, double.PositiveInfinity, double.PositiveInfinity, $"not connected to an anchor: {string.Join(", ", loose)}");

        // Nodes: graph nodes in use + interior element nodes of each member.
        var frame = Prepare(graph, edges, s);
        if (frame.Status != FrameStatus.Success)
            return new Report(false, double.PositiveInfinity, double.PositiveInfinity, frame.Note);
        var limits = new CouplingOptions { SpanDivisor = s.SpanDivisor, MinBucklingFactor = s.MinBucklingFactor,
            MaxShearPa = s.MaxShearPa, CheckSecondOrderDrift = s.CheckSecondOrderDrift,
            MaxTranslationM = s.CheckSecondOrderDrift ? s.MaxDeflectionM : null };
        double Drift(FrameSolution solution) => solution.GoverningDrift(s.CheckSecondOrderDrift).TranslationM;
        var diagnostics = new List<string>();
        if (!StructureMountedRobot.CheckLimits(frame.SelfWeight!, limits, diagnostics))
            return new Report(false, Drift(frame.SelfWeight!), frame.SelfWeight.MaxStressPa, string.Join("; ", diagnostics));
        var maxD = Drift(frame.SelfWeight!);
        var maxS = frame.SelfWeight.MaxStressPa;
        if (clampedMember is not null)
        {
            var w = (s.RobotMassKg + payloadKg) * Gravity;
            s.ClampCapacity?.Check(0, new GripLoad(clampedMember, 0, (0, -w, 0), default), diagnostics);
            if (diagnostics.Count != 0) return new Report(false, maxD, maxS, string.Join("; ", diagnostics));
            for (var k = 0; k <= 2 * s.ElementsPerMember; k++)
            {
                var t = k / (2.0 * s.ElementsPerMember);
                var result = frame.Solve(new[] { new MemberWrench(clampedMember, t, 0, -w, 0) });
                if (!StructureMountedRobot.CheckLimits(result, limits, diagnostics))
                    return new Report(false, Drift(result), result.MaxStressPa, string.Join("; ", diagnostics));
                maxD = Math.Max(maxD, Drift(result));
                maxS = Math.Max(maxS, result.MaxStressPa);
            }
        }

        var ok = maxD <= s.MaxDeflectionM && maxS <= s.MaxStressPa;
        var note = $"sag {maxD * 1000:F2} mm, stress {maxS / 1e6:F1} MPa" + (clampedMember is null ? "" : $" (robot on {clampedMember})");
        if (!ok) note += maxD > s.MaxDeflectionM ? $" — sag over {s.MaxDeflectionM * 1000:F1} mm" : $" — stress over {s.MaxStressPa / 1e6:F0} MPa";
        return new Report(ok, maxD, maxS, note);
    }

    internal static PreparedFrame Prepare(BambooStructureGraph graph, IReadOnlyList<BambooStructureGraph.Edge> edges, Settings s)
    {
        return PreparedFrame.Prepare(Model(graph, edges, s));
    }

    internal static FrameModel Model(BambooStructureGraph graph, IReadOnlyList<BambooStructureGraph.Edge> edges, Settings s)
    {
        var used = edges.SelectMany(e => new[] { e.A, e.B }).ToHashSet(StringComparer.Ordinal);
        var section = SectionProfile.Tube(s.OuterRadiusM, Math.Min(s.WallM, s.OuterRadiusM))
            .WithMaterial(ElasticMaterial.Bamboo(s.YoungModulusPa, s.DensityKgM3));
        return new FrameModel(
            graph.Nodes.Where(n => used.Contains(n.Name)).Select(n => new FrameNode(n.Name, n.X, n.Y, n.Z)).ToArray(),
            edges.Select(e => new FrameMember(e.Id, e.A, e.B, section) { PhysicalLengthM = e.PhysicalLengthM }).ToArray(),
            BuildFrameSupports(graph, used, s),
            (0, -Gravity, 0), s.ElementsPerMember) { Storage = s.Storage };
    }

    static FrameSupport[] BuildFrameSupports(BambooStructureGraph graph, HashSet<string> used, Settings s)
    {
        var list = graph.Anchors.Where(used.Contains).Select(id => new FrameSupport(id)).ToList();
        if (s.TemporarySupports is not null)
        {
            foreach (var sup in s.TemporarySupports)
            {
                if (!used.Contains(sup.NodeId) || graph.Anchors.Contains(sup.NodeId) ||
                    sup.NodeId.EndsWith(":free", StringComparison.Ordinal))
                    continue;
                list.Add(new FrameSupport(sup.NodeId, FrameDofs.None,
                    new[] { sup.StiffnessNPerM, sup.StiffnessNPerM, sup.StiffnessNPerM, 0d, 0d, 0d }));
            }
        }
        else if (s.JointBraceNPerM > 0)
        {
            foreach (var id in used.Except(graph.Anchors).Where(id => !id.EndsWith(":free", StringComparison.Ordinal)))
                list.Add(new FrameSupport(id, FrameDofs.None,
                    new[] { s.JointBraceNPerM, s.JointBraceNPerM, s.JointBraceNPerM, 0d, 0d, 0d }));
        }
        return list.ToArray();
    }

    internal static (AssemblyStage[] Stages, int BeforeIndex, int AfterIndex) BuildStages(
        IReadOnlyList<string> placed, string? nextMember, Settings s, bool includeFinalReleases = false)
    {
        var stages = new List<AssemblyStage>();
        var releasesByPlacement = s.TemporarySupports?
            .Where(sup => !string.IsNullOrEmpty(sup.ReleaseAfterPlacement))
            .GroupBy(sup => sup.ReleaseAfterPlacement!, StringComparer.Ordinal)
            .ToDictionary(g => g.Key, g => (IReadOnlyList<string>)g.Select(x => x.NodeId).ToArray(), StringComparer.Ordinal);

        for (var i = 0; i < placed.Count; i++)
        {
            var id = placed[i];
            stages.Add(new AssemblyStage(id, new[] { id }));
            if (releasesByPlacement is not null && releasesByPlacement.TryGetValue(id, out var rel))
                stages.Add(new AssemblyStage($"release:{id}", Array.Empty<string>()) { ReleasedSupports = rel });
        }
        var beforeIndex = stages.Count - 1;
        var afterIndex = beforeIndex;
        if (nextMember is not null)
        {
            stages.Add(new AssemblyStage(nextMember, new[] { nextMember }));
            afterIndex = stages.Count - 1;
            if (includeFinalReleases && releasesByPlacement is not null && releasesByPlacement.TryGetValue(nextMember, out var rel))
                stages.Add(new AssemblyStage($"release:{nextMember}", Array.Empty<string>()) { ReleasedSupports = rel });
        }
        return (stages.ToArray(), beforeIndex, afterIndex);
    }
}
