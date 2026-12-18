using Motus.Core;
using Motus.Geometry;

namespace Motus.Construction.Structures;

/// <summary>Context of one trajectory sample for a user reach check (for example inverse kinematics to a deformed target).</summary>
/// <param name="Index">Sample index in the path.</param>
/// <param name="Q">Joint values of the sample.</param>
/// <param name="RobotBase">Deformed robot base (row-major 4×4, world).</param>
/// <param name="Frame">Frame that solved the sample.</param>
/// <param name="Solution">Structure solution of the sample (self-weight or locked-in state plus robot load).</param>
public sealed record TrajectorySampleContext(int Index, IReadOnlyList<double> Q, double[] RobotBase, PreparedFrame Frame, FrameSolution Solution);

/// <summary>Geometry supplied to the collision checker. Capsule results are screening only.</summary>
public enum StructureCollisionScope { None, OriginalScene, DeformedBaseOnly, DeformedCapsuleScreen }

/// <summary>Options of <see cref="StructureTrajectoryValidator"/>. All checks other than the structural limits are opt-in.</summary>
public sealed record TrajectoryCheckOptions
{
    /// <summary>Coupling iteration and structural limits (translation, rotation, stress).</summary>
    public CouplingOptions Coupling { get; init; } = new();
    /// <summary>Allow omitted link masses to count as zero, with warnings. Explicit zero mass is always allowed.</summary>
    public bool AllowMissingMasses { get; init; }
    /// <summary>Optional actuator effort limits in driver order (Nm or N for prismatic drivers).</summary>
    public IReadOnlyList<double>? MaxDriverEffort { get; init; }
    /// <summary>One capacity per grip in attachment order, including a single rigid mount.</summary>
    public IReadOnlyList<GripCapacity>? GripCapacities { get; init; }
    /// <summary>Optional upper bound on driver increments (rad or m). Report indices refer to the refined path.</summary>
    public double? MaxDriverStep { get; init; }
    /// <summary>Link whose pose drift (deformed against rigid structure) is reported; null = last link.</summary>
    public string? TcpLink { get; init; }
    /// <summary>Optional limit on the TCP translation drift (m).</summary>
    public double? MaxTcpDriftM { get; init; }
    /// <summary>Optional limit on the TCP rotation drift (rad).</summary>
    public double? MaxTcpDriftRad { get; init; }
    /// <summary>Optional reach check on the deformed geometry; false = the sample fails.</summary>
    public Func<TrajectorySampleContext, bool>? Reach { get; init; }
    /// <summary>Optional collision checker, called with the deformed robot base and the deformed structure scene.</summary>
    public IBaseFrameCollisionChecker? Collision { get; init; }
    /// <summary>Static obstacles added to the structure scene (null = none). Its allowed pairs are kept.</summary>
    public CollisionScene? StaticScene { get; init; }
    /// <summary>Capsule radius of the structure members in the scene (m); 0 = the structure is not in the scene.</summary>
    public double MemberRadiusM { get; init; }
    /// <summary>Capsules per member along the deformed centreline.</summary>
    public int CapsulesPerMember { get; init; } = 4;
    /// <summary>Fail closed unless all members are represented and the checker accepts a deformed base.</summary>
    public bool RequireDeformedStructure { get; init; }
    /// <summary>Names of rigid proxies replaced by the deformed members.</summary>
    public IReadOnlySet<string>? RigidMemberObjects { get; init; }
    /// <summary>Permit contact only for the specified robot body and chord on the given member.</summary>
    public IReadOnlyList<(string Body, string Member, int Chord)> AllowedContacts { get; init; } = Array.Empty<(string, string, int)>();
    /// <summary>Members left out of the collision scene (for example the gripped members).</summary>
    public IReadOnlySet<string>? MembersExcludedFromCollision { get; init; }
}

/// <summary>Result of one trajectory sample. Physical values only.</summary>
public sealed record TrajectorySample(
    int Index,
    FrameStatus Status,
    bool Valid,
    double MaxTranslationM,
    double MaxRotationRad,
    double MaxStressPa,
    double Utilisation,
    IReadOnlyList<GripLoad> AttachmentLoads,
    double[]? RobotBase,
    double TcpDriftM,
    double TcpDriftRad,
    bool? ReachOk,
    bool? CollisionFree,
    IReadOnlyList<string> Failures)
{
    public double TotalMassKg { get; init; }
    public IReadOnlyList<string> Warnings { get; init; } = Array.Empty<string>();
    public StructureCollisionScope CollisionScope { get; init; }
}

/// <summary>Validation of a sampled path. The check holds at the samples only: it is not a continuous certificate.</summary>
public sealed record TrajectoryReport(
    bool AllValid,
    int FirstFailure,
    double PeakTranslationM,
    double PeakStressPa,
    double PeakUtilisation,
    IReadOnlyList<TrajectorySample> Samples)
{
    public double TotalMassKg => Samples[0].TotalMassKg;
    public IReadOnlyList<string> Warnings => Samples[0].Warnings;
    public string Note => "sampled joint states only. Deformed capsules screen for possible contact, without exact curved-member verification.";
}

/// <summary>
/// Checks a joint-space path of a structure-mounted robot sample by sample: the quasi-static structure query (one
/// attachment or several grips), structural limits and utilisation, TCP drift against the rigid structure, an optional
/// reach check and an optional collision check on the deformed structure with the deformed robot base. The prepared
/// frame (or a stage view of a <see cref="StagedFrame"/>) is reused for all samples.
/// </summary>
public static class StructureTrajectoryValidator
{
    /// <summary>Validate <paramref name="path"/> with one rigid attachment.</summary>
    public static TrajectoryReport Validate(PreparedFrame frame, TreeForwardKinematics fk, IReadOnlyList<LinkMass> masses,
        IReadOnlyList<IReadOnlyList<double>> path, RobotAttachment attachment, TrajectoryCheckOptions? options = null)
    {
        StructuralInputs.Validate(attachment);
        var refAt = frame.EvaluateMember(frame.SelfWeight ?? throw new InvalidOperationException(frame.Note), attachment.MemberId, attachment.T).ReferenceFrame;
        var refBase = Transforms.Multiply(refAt, attachment.MountInMember);
        return Run(frame, fk, masses, path, options, null, (q, o) =>
        {
            var r = StructureMountedRobot.Evaluate(frame, fk, masses, q, attachment, o);
            var loads = r.Solution is null ? Array.Empty<GripLoad>() : new[] { new GripLoad(attachment.MemberId, attachment.T, r.Force, r.Moment) };
            return (r.Status, r.Solution, r.RobotBase, r.LinkFrames, r.WithinLimits, r.Diagnostics, loads, refBase);
        });
    }

    /// <summary>Validate <paramref name="path"/> with several grips (load sharing by stiffness).</summary>
    public static TrajectoryReport Validate(PreparedFrame frame, TreeForwardKinematics fk, IReadOnlyList<LinkMass> masses,
        IReadOnlyList<IReadOnlyList<double>> path, IReadOnlyList<RobotGrip> grips, TrajectoryCheckOptions? options = null)
    {
        StructuralInputs.Validate(grips);
        var self = frame.SelfWeight ?? throw new InvalidOperationException(frame.Note);
        var g0 = grips[StructureMountedRobot.ReferenceGrip(grips)];
        var l0 = fk.Tree.IndexOfLink(g0.Link);
        var refMember = frame.EvaluateMember(self, g0.MemberId, g0.T).ReferenceFrame;
        var mats = NewMats(fk);
        return Run(frame, fk, masses, path, options, grips, (q, o) =>
        {
            fk.ComputeLinkTransformsInto(q, mats);
            var refBase = Transforms.Multiply(refMember, Transforms.Inverse(Transforms.Multiply(mats[l0], g0.GripInLink)));
            var r = StructureMountedRobot.EvaluateGrips(frame, fk, masses, q, grips, o);
            return (r.Status, r.Solution, r.RobotBase, r.LinkFrames, r.WithinLimits, r.Diagnostics, r.GripLoads ?? (IReadOnlyList<GripLoad>)Array.Empty<GripLoad>(), r.ReferenceBase ?? refBase);
        });
    }

    static double[][] NewMats(TreeForwardKinematics fk)
    {
        var m = new double[fk.LinkCount][];
        for (var i = 0; i < m.Length; i++) m[i] = new double[16];
        return m;
    }

    delegate (FrameStatus Status, FrameSolution? Solution, double[]? Base, double[][]? Links, bool WithinLimits,
        IReadOnlyList<string> Diagnostics, IReadOnlyList<GripLoad> Loads, double[] RefBase) Sampler(IReadOnlyList<double> q, CouplingOptions o);

    static TrajectoryReport Run(PreparedFrame frame, TreeForwardKinematics fk, IReadOnlyList<LinkMass> masses,
        IReadOnlyList<IReadOnlyList<double>> path,
        TrajectoryCheckOptions? options, IReadOnlyList<RobotGrip>? grips, Sampler sample)
    {
        ArgumentNullException.ThrowIfNull(frame);
        ArgumentNullException.ThrowIfNull(fk);
        ArgumentNullException.ThrowIfNull(path);
        var o = options ?? new TrajectoryCheckOptions();
        StructuralInputs.Validate(o);
        if (o.RequireDeformedStructure && (o.Collision is null || Scope(frame, o) != StructureCollisionScope.DeformedCapsuleScreen
            || o.MembersExcludedFromCollision is { Count: > 0 }))
            throw new ArgumentException("deformed collision requires a base-aware checker, positive radius and all members");
        if (path.Count == 0) throw new ArgumentException("at least one joint sample is required", nameof(path));
        if (o.MaxDriverEffort is { } limits && limits.Count != fk.DriverCount)
            throw new ArgumentException("expected one effort limit per driver");
        if (o.GripCapacities is { } capacities && capacities.Count != (grips?.Count ?? 1))
            throw new ArgumentException("expected one capacity per attachment");
        if (o.MaxDriverStep is { } step && path.Count > 1)
        {
            foreach (var q in path) StructuralInputs.JointValues(fk, q);
            var refined = new List<IReadOnlyList<double>> { path[0] };
            for (var k = 1; k < path.Count; k++)
            {
                var a = path[k - 1];
                var b = path[k];
                var divisions = Math.Max(1, Math.Ceiling(a.Zip(b, (x, y) => Math.Abs(y - x)).DefaultIfEmpty().Max() / step));
                if (divisions + refined.Count > 1000000) throw new ArgumentException("refined path exceeds one million samples");
                for (var j = 1; j < divisions; j++)
                    refined.Add(a.Select((x, d) => x + (b[d] - x) * j / divisions).ToArray());
                refined.Add(b);
            }
            path = refined;
        }
        var (links, total, warnings) = StructureMountedRobot.MassList(fk.Tree, masses);
        var missing = links.Select(l => l.Index).Distinct().Count() < fk.LinkCount;
        var tcp = o.TcpLink is null ? fk.LinkCount - 1 : fk.Tree.IndexOfLink(o.TcpLink);
        var mats = NewMats(fk);
        var samples = new List<TrajectorySample>(path.Count);
        double peakT = 0, peakS = double.NaN, peakU = double.NaN;
        var first = -1;
        for (var i = 0; i < path.Count; i++)
        {
            var q = path[i];
            StructuralInputs.JointValues(fk, q);
            var r = sample(q, o.Coupling);
            var failures = new List<string>();
            if (missing && !o.AllowMissingMasses)
                failures.Add("Missing mass data. Supply explicit zero masses for massless links or enable AllowMissingMasses.");
            if (r.Status != FrameStatus.Success || r.Solution is null || r.Base is null || r.Links is null)
            {
                failures.Add($"structure query: {r.Status}");
                failures.AddRange(r.Diagnostics.Skip(warnings.Count));
                samples.Add(new TrajectorySample(i, r.Status, false, double.NaN, double.NaN, double.NaN, double.NaN, r.Loads, r.Base,
                    double.NaN, double.NaN, null, null, failures) { TotalMassKg = total, Warnings = warnings });
                if (first < 0) first = i;
                continue;
            }
            var s = r.Solution;
            if (!r.WithinLimits) failures.AddRange(r.Diagnostics.Skip(warnings.Count));
            var util = Utilisation(s, o.Coupling);
            if (o.GripCapacities is { } caps)
                for (var g = 0; g < caps.Count; g++)
                    caps[g].Check(g, r.Loads[g], failures);
            if (o.MaxDriverEffort is { } effort)
                StaticEffort.Check(fk, q, masses, frame.Model.Gravity, r.Base, grips, r.Loads, effort, failures, s, r.Links);

            // TCP drift: deformed pose against the pose on the rigid (reference) structure.
            fk.ComputeLinkTransformsInto(q, mats);
            var rigid = Transforms.Multiply(r.RefBase, mats[tcp]);
            var def = r.Links[tcp];
            var driftT = FrameSolution.Norm(def[3] - rigid[3], def[7] - rigid[7], def[11] - rigid[11]);
            var driftR = RotationAngle(rigid, def);
            if (o.MaxTcpDriftM is { } mt && driftT > mt) failures.Add($"TCP drift {driftT * 1000:F3} mm over {mt * 1000:F3} mm");
            if (o.MaxTcpDriftRad is { } mr && driftR > mr) failures.Add($"TCP rotation drift {driftR:E3} rad over {mr:E3} rad");

            bool? reach = null;
            if (o.Reach is { } check)
            {
                reach = check(new TrajectorySampleContext(i, q, r.Base, frame, s));
                if (reach == false) failures.Add("reach check failed on the deformed geometry");
            }
            bool? free = null;
            if (o.Collision is { } cc)
            {
                var scene = DeformedScene(frame, s, o);
                free = cc.IsCollisionFree(new JointState(q), scene, new BaseFrame(Transforms.ToFrame(r.Base)));
                if (free == false) failures.Add("collision on the deformed structure");
            }

            var valid = failures.Count == 0;
            if (!valid && first < 0) first = i;
            var drift = s.GoverningDrift(o.Coupling.CheckSecondOrderDrift);
            peakT = Math.Max(peakT, drift.TranslationM);
            if (!double.IsNaN(s.MaxStressPa)) peakS = double.IsNaN(peakS) ? s.MaxStressPa : Math.Max(peakS, s.MaxStressPa);
            if (!double.IsNaN(util)) peakU = double.IsNaN(peakU) ? util : Math.Max(peakU, util);
            samples.Add(new TrajectorySample(i, r.Status, valid, drift.TranslationM, drift.RotationRad, s.MaxStressPa, util, r.Loads,
                r.Base, driftT, driftR, reach, free, failures)
            {
                TotalMassKg = total, Warnings = warnings,
                CollisionScope = free is null ? StructureCollisionScope.None : Scope(frame, o)
            });
        }
        return new TrajectoryReport(first < 0, first, peakT, peakS, peakU, samples);
    }

    internal static StructureCollisionScope Scope(PreparedFrame frame, TrajectoryCheckOptions o) =>
        o.MemberRadiusM > 0 && frame.Model.Members.Any(m => o.MembersExcludedFromCollision?.Contains(m.Id) != true)
            ? StructureCollisionScope.DeformedCapsuleScreen : StructureCollisionScope.DeformedBaseOnly;

    /// <summary>Largest ratio of a structural value to its limit over the limits that are set; NaN when none is set.</summary>
    public static double Utilisation(FrameSolution s, CouplingOptions o)
    {
        ArgumentNullException.ThrowIfNull(s);
        StructuralInputs.Validate(o);
        var drift = s.GoverningDrift(o.CheckSecondOrderDrift);
        var u = double.NaN;
        void Take(double v) => u = double.IsNaN(u) ? v : Math.Max(u, v);
        if (o.SpanDivisor is double divisor)
            foreach (var member in s.Frame.Model.Members)
                Take(FrameVerification.MemberDeflection(s, member.Id, divisor).Utilisation ?? double.PositiveInfinity);
        if (o.MaxTranslationM is { } t && t > 0) Take(drift.TranslationM / t);
        if (o.MaxRotationRad is { } r && r > 0) Take(drift.RotationRad / r);
        if (o.MaxStressPa is { } st && st > 0 && !double.IsNaN(s.MaxStressPa)) Take(s.MaxStressPa / st);
        if (o.MaxShearPa is { } shear && shear > 0 && double.IsFinite(s.MaxShearPa)) Take(s.MaxShearPa / shear);
        return u;
    }

    /// <summary>
    /// Collision scene of the deformed structure: capsules along each member centreline (radius
    /// <see cref="TrajectoryCheckOptions.MemberRadiusM"/>) plus the chord deviation bound and static scene. Screening only. Names: "structure:{member}:{k}".
    /// </summary>
    public static CollisionScene DeformedScene(PreparedFrame frame, FrameSolution solution, TrajectoryCheckOptions options)
    {
        ArgumentNullException.ThrowIfNull(frame);
        ArgumentNullException.ThrowIfNull(solution);
        StructuralInputs.Validate(options);
        if (solution.Frame.FactorKey != frame.FactorKey) throw new ArgumentException("solution belongs to another frame");
        var objects = new List<CollisionObject>();
        foreach (var obj in options.StaticScene?.Objects ?? Array.Empty<CollisionObject>())
        {
            if (options.MemberRadiusM > 0 && options.RigidMemberObjects?.Contains(obj.Name) == true) continue;
            if (options.MemberRadiusM > 0 && obj.Name.StartsWith("structure:", StringComparison.Ordinal))
                throw new ArgumentException($"duplicate structure proxy {obj.Name}; declare it in RigidMemberObjects");
            objects.Add(obj);
        }
        if (options.MemberRadiusM > 0)
        {
            var n = options.CapsulesPerMember;
            foreach (var m in frame.Model.Members)
            {
                if (options.MembersExcludedFromCollision?.Contains(m.Id) == true) continue;
                var pts = Enumerable.Range(0, n + 1).Select(k => frame.EvaluateMember(solution, m.Id, (double)k / n)).ToList();
                for (var k = 0; k < n; k++)
                {
                    var a = pts[k].DeformedFrame;
                    var b = pts[k + 1].DeformedFrame;
                    var deviation = frame.ChordDeviation(solution, m.Id, (double)k / n, (double)(k + 1) / n, pts[k], pts[k + 1]);
                    double ax = a[3], ay = a[7], az = a[11], bx = b[3], by = b[7], bz = b[11];
                    double dx = bx - ax, dy = by - ay, dz = bz - az, len = FrameSolution.Norm(dx, dy, dz);
                    if (!(len > 0)) throw new InvalidOperationException($"collapsed chord on member {m.Id} at {k}");
                    var (w, x, y, z) = QuatFromZ(dx / len, dy / len, dz / len);
                    objects.Add(CollisionObject.Capsule($"structure:{m.Id}:{k}", new Frame((ax + bx) / 2, (ay + by) / 2, (az + bz) / 2, w, x, y, z),
                        options.MemberRadiusM + deviation, len / 2));
                }
            }
        }
        var pairs = options.StaticScene?.AllowedPairs.ToList() ?? new List<(string, string)>();
        foreach (var (body, member, chord) in options.AllowedContacts)
        {
            var name = $"structure:{member}:{chord}";
            if (string.IsNullOrWhiteSpace(body) || !objects.Any(obj => obj.Name == name))
                throw new ArgumentException($"invalid contact on {name}");
            pairs.Add((body, name));
        }
        return new CollisionScene(objects, pairs);
    }

    /// <summary>Unit quaternion that turns +Z onto the unit vector (dx, dy, dz).</summary>
    static (double W, double X, double Y, double Z) QuatFromZ(double dx, double dy, double dz)
    {
        if (dz < 0)
        {
            var horizontal = double.Hypot(dx, dy);
            if (horizontal == 0) return (0, 1, 0, 0);
            // Scale by the horizontal length and use sin(theta)/(1 - cos(theta))
            // rather than subtracting nearly equal numbers in 1 + dz.
            var halfCot = horizontal / (1 - dz);
            var inverseNorm = 1 / Math.Sqrt(1 + halfCot * halfCot);
            return (halfCot * inverseNorm, (-dy / horizontal) * inverseNorm, (dx / horizontal) * inverseNorm, 0);
        }
        double w = 1 + dz, x = -dy, y = dx;        // (1 + z·d, z × d)
        var nrm = Math.Sqrt(w * w + x * x + y * y);
        return (w / nrm, x / nrm, y / nrm, 0);
    }

    static double RotationAngle(double[] a, double[] b)
    {
        // trace(Raᵀ Rb) = 1 + 2 cos θ
        double tr = 0;
        for (var r = 0; r < 3; r++) for (var c = 0; c < 3; c++) tr += a[r * 4 + c] * b[r * 4 + c];
        return Math.Acos(Math.Clamp((tr - 1) / 2, -1, 1));
    }
}
