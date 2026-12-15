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

/// <summary>Options of <see cref="StructureTrajectoryValidator"/>. All checks other than the structural limits are opt-in.</summary>
public sealed record TrajectoryCheckOptions
{
    /// <summary>Coupling iteration and structural limits (translation, rotation, stress).</summary>
    public CouplingOptions Coupling { get; init; } = new();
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
    IReadOnlyList<string> Failures);

/// <summary>Validation of a sampled path. The check holds at the samples only: it is not a continuous certificate.</summary>
public sealed record TrajectoryReport(
    bool AllValid,
    int FirstFailure,
    double PeakTranslationM,
    double PeakStressPa,
    double PeakUtilisation,
    IReadOnlyList<TrajectorySample> Samples)
{
    public string Note => "sampled: valid at the given joint states only, not between them";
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
        ArgumentNullException.ThrowIfNull(attachment);
        var refAt = frame.EvaluateMember(frame.SelfWeight ?? throw new InvalidOperationException(frame.Note), attachment.MemberId, attachment.T).ReferenceFrame;
        var refBase = Transforms.Multiply(refAt, attachment.MountInMember);
        return Run(frame, fk, path, options, (q, o) =>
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
        ArgumentNullException.ThrowIfNull(grips);
        if (grips.Count == 0) throw new ArgumentException("at least one grip is necessary", nameof(grips));
        var self = frame.SelfWeight ?? throw new InvalidOperationException(frame.Note);
        var g0 = grips[0];
        var l0 = fk.Tree.IndexOfLink(g0.Link);
        var refMember = frame.EvaluateMember(self, g0.MemberId, g0.T).ReferenceFrame;
        var mats = NewMats(fk);
        return Run(frame, fk, path, options, (q, o) =>
        {
            fk.ComputeLinkTransformsInto(q, mats);
            var refBase = Transforms.Multiply(refMember, Transforms.Inverse(Transforms.Multiply(mats[l0], g0.GripInLink)));
            var r = StructureMountedRobot.EvaluateGrips(frame, fk, masses, q, grips, o);
            return (r.Status, r.Solution, r.RobotBase, r.LinkFrames, r.WithinLimits, r.Diagnostics, r.GripLoads ?? (IReadOnlyList<GripLoad>)Array.Empty<GripLoad>(), refBase);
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

    static TrajectoryReport Run(PreparedFrame frame, TreeForwardKinematics fk, IReadOnlyList<IReadOnlyList<double>> path,
        TrajectoryCheckOptions? options, Sampler sample)
    {
        ArgumentNullException.ThrowIfNull(frame);
        ArgumentNullException.ThrowIfNull(fk);
        ArgumentNullException.ThrowIfNull(path);
        var o = options ?? new TrajectoryCheckOptions();
        if (o.CapsulesPerMember < 1) throw new ArgumentOutOfRangeException(nameof(options), "CapsulesPerMember must be at least 1");
        if (!(o.MemberRadiusM >= 0)) throw new ArgumentOutOfRangeException(nameof(options), "MemberRadiusM must be non-negative");
        var tcp = o.TcpLink is null ? fk.LinkCount - 1 : fk.Tree.IndexOfLink(o.TcpLink);
        var mats = NewMats(fk);
        var samples = new List<TrajectorySample>(path.Count);
        double peakT = 0, peakS = double.NaN, peakU = double.NaN;
        var first = -1;
        for (var i = 0; i < path.Count; i++)
        {
            var q = path[i];
            var r = sample(q, o.Coupling);
            var failures = new List<string>();
            if (r.Status != FrameStatus.Success || r.Solution is null || r.Base is null || r.Links is null)
            {
                failures.Add($"structure query: {r.Status}");
                failures.AddRange(r.Diagnostics);
                samples.Add(new TrajectorySample(i, r.Status, false, double.NaN, double.NaN, double.NaN, double.NaN, r.Loads, r.Base,
                    double.NaN, double.NaN, null, null, failures));
                if (first < 0) first = i;
                continue;
            }
            var s = r.Solution;
            if (!r.WithinLimits) failures.AddRange(r.Diagnostics);
            var util = Utilisation(s, o.Coupling);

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
            peakT = Math.Max(peakT, s.MaxTranslationM);
            if (!double.IsNaN(s.MaxStressPa)) peakS = double.IsNaN(peakS) ? s.MaxStressPa : Math.Max(peakS, s.MaxStressPa);
            if (!double.IsNaN(util)) peakU = double.IsNaN(peakU) ? util : Math.Max(peakU, util);
            samples.Add(new TrajectorySample(i, r.Status, valid, s.MaxTranslationM, s.MaxRotationRad, s.MaxStressPa, util, r.Loads,
                r.Base, driftT, driftR, reach, free, failures));
        }
        return new TrajectoryReport(first < 0, first, peakT, peakS, peakU, samples);
    }

    /// <summary>Largest ratio of a structural value to its limit over the limits that are set; NaN when none is set.</summary>
    public static double Utilisation(FrameSolution s, CouplingOptions o)
    {
        ArgumentNullException.ThrowIfNull(s);
        ArgumentNullException.ThrowIfNull(o);
        var u = double.NaN;
        void Take(double v) => u = double.IsNaN(u) ? v : Math.Max(u, v);
        if (o.MaxTranslationM is { } t && t > 0) Take(s.MaxTranslationM / t);
        if (o.MaxRotationRad is { } r && r > 0) Take(s.MaxRotationRad / r);
        if (o.MaxStressPa is { } st && st > 0 && !double.IsNaN(s.MaxStressPa)) Take(s.MaxStressPa / st);
        return u;
    }

    /// <summary>
    /// Collision scene of the deformed structure: capsules along each member centreline (radius
    /// <see cref="TrajectoryCheckOptions.MemberRadiusM"/>) plus the static scene. Names: "structure:{member}:{k}".
    /// </summary>
    public static CollisionScene DeformedScene(PreparedFrame frame, FrameSolution solution, TrajectoryCheckOptions options)
    {
        ArgumentNullException.ThrowIfNull(frame);
        ArgumentNullException.ThrowIfNull(solution);
        ArgumentNullException.ThrowIfNull(options);
        var objects = new List<CollisionObject>(options.StaticScene?.Objects ?? Array.Empty<CollisionObject>());
        if (options.MemberRadiusM > 0)
        {
            var n = options.CapsulesPerMember;
            foreach (var m in frame.Model.Members)
            {
                if (options.MembersExcludedFromCollision?.Contains(m.Id) == true) continue;
                var pts = Enumerable.Range(0, n + 1).Select(k => frame.EvaluateMember(solution, m.Id, (double)k / n).DeformedFrame).ToList();
                for (var k = 0; k < n; k++)
                {
                    double ax = pts[k][3], ay = pts[k][7], az = pts[k][11], bx = pts[k + 1][3], by = pts[k + 1][7], bz = pts[k + 1][11];
                    double dx = bx - ax, dy = by - ay, dz = bz - az, len = FrameSolution.Norm(dx, dy, dz);
                    if (len <= 0) continue;
                    var (w, x, y, z) = QuatFromZ(dx / len, dy / len, dz / len);
                    objects.Add(CollisionObject.Capsule($"structure:{m.Id}:{k}", new Frame((ax + bx) / 2, (ay + by) / 2, (az + bz) / 2, w, x, y, z),
                        options.MemberRadiusM, len / 2));
                }
            }
        }
        return new CollisionScene(objects, options.StaticScene?.AllowedPairs);
    }

    /// <summary>Unit quaternion that turns +Z onto the unit vector (dx, dy, dz).</summary>
    static (double W, double X, double Y, double Z) QuatFromZ(double dx, double dy, double dz)
    {
        if (dz < -1 + 1e-12) return (0, 1, 0, 0); // half turn about X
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
