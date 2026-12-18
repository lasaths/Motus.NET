using Motus.Geometry;

namespace Motus.Construction.Structures;

/// <summary>
/// Mass of one robot link or payload (kg) and its centre of mass in the link frame (m). Put a payload on the link that
/// carries it. Motus does not invent masses: a link without a record gives a diagnostic.
/// </summary>
public sealed record LinkMass(string Link, double MassKg, double ComX = 0, double ComY = 0, double ComZ = 0)
{
    /// <summary>
    /// One record for each link of <paramref name="tree"/> that has URDF <c>inertial</c> data (mass and centre of
    /// mass). Links without data are not in the list; <see cref="StructureMountedRobot.Evaluate"/> names them in a
    /// diagnostic. Add payloads and carried members as more records on the link that holds them.
    /// </summary>
    public static IReadOnlyList<LinkMass> FromTree(KinematicTree tree)
    {
        ArgumentNullException.ThrowIfNull(tree);
        return tree.Links.Where(l => l.Inertial is not null)
            .Select(l => new LinkMass(l.Name, l.Inertial!.MassKg, l.Inertial.ComX, l.Inertial.ComY, l.Inertial.ComZ)).ToList();
    }
}

/// <summary>
/// One rigid attachment of the robot root link to <paramref name="MemberId"/> at parameter <paramref name="T"/>.
/// <paramref name="MountInMember"/> is the robot root pose in the member frame at T (row-major 4×4; member frame:
/// x along the member, origin on the centreline). The attachment transmits the full force and moment.
/// </summary>
public sealed record RobotAttachment(string MemberId, double T, double[] MountInMember);

/// <summary>Iteration tolerances and optional limits of <see cref="StructureMountedRobot.Evaluate"/>.</summary>
public sealed record CouplingOptions
{
    public int MaxIterations { get; init; } = 25;
    /// <summary>Stop when the attachment translation changes less than this between iterations (m).</summary>
    public double TranslationTolM { get; init; } = 1e-9;
    /// <summary>Stop when the attachment rotation changes less than this between iterations (rad).</summary>
    public double RotationTolRad { get; init; } = 1e-9;
    /// <summary>Optional limit on the largest structure translation (m); null = no check.</summary>
    public double? MaxTranslationM { get; init; }
    /// <summary>Optional limit on the largest structure rotation (rad); null = no check.</summary>
    public double? MaxRotationRad { get; init; }
    /// <summary>Limit first-order physical member chord deviation to span divided by this value.</summary>
    public double? SpanDivisor { get; init; }
    /// <summary>
    /// Optional limit on the stress indicator |N|/A + |My|/Wy + |Mz|/Wz (Pa); null = no check. Requires A, Wy and Wz for every member. Tubes use resultant bending.
    /// </summary>
    public double? MaxStressPa { get; init; }
    public bool CheckSecondOrderDrift { get; init; }
    public double? MaxShearPa { get; init; }
    public double? MinBucklingFactor { get; init; }
}

/// <summary>Result of one robot state on the flexible structure. Physical values only; no display scale.</summary>
public sealed record StructureMountedRobotResult(
    FrameStatus Status,
    int Iterations,
    double TotalMassKg,
    (double X, double Y, double Z) CentreOfMass,
    (double X, double Y, double Z) Force,
    (double X, double Y, double Z) Moment,
    FrameSolution? Solution,
    MemberPoint? Attachment,
    double[]? RobotBase,
    double[][]? LinkFrames,
    bool WithinLimits,
    IReadOnlyList<string> Diagnostics);

/// <summary>
/// Quasi-static robot on a flexible frame with one rigid attachment. Fixed-point iteration from the self-weight
/// solution: deformed attachment frame → robot root pose → forward kinematics → gravity wrench
/// F = Σ mᵢ g, M = Σ (cᵢ − p) × mᵢ g about the deformed centreline point p → linear solve on the prepared factor.
/// The wrench acts at the exact member parameter (energy-consistent mapping). Linear theory: the load acts on the
/// reference geometry; the deformed frame moves the robot only through the moment arm.
/// </summary>
public static partial class StructureMountedRobot
{
    public static StructureMountedRobotResult Evaluate(PreparedFrame frame, TreeForwardKinematics fk, IReadOnlyList<LinkMass> masses,
        IReadOnlyList<double> q, RobotAttachment attachment, CouplingOptions? options = null)
    {
        ArgumentNullException.ThrowIfNull(frame);
        ArgumentNullException.ThrowIfNull(fk);
        ArgumentNullException.ThrowIfNull(masses);
        ArgumentNullException.ThrowIfNull(q);
        ArgumentNullException.ThrowIfNull(attachment);
        var o = options ?? new CouplingOptions();
        StructuralInputs.Validate(o);
        StructuralInputs.Validate(attachment);
        StructuralInputs.JointValues(fk, q);
        var mount = attachment.MountInMember;
        var tree = fk.Tree;
        var (links, total, diagnostics) = MassList(tree, masses);

        var nothing = new StructureMountedRobotResult(frame.Status, 0, total, default, default, default, null, null, null, null, false, diagnostics);
        if (frame.Status != FrameStatus.Success) { diagnostics.Add(frame.Note); return nothing; }

        var mats = new double[tree.Links.Count][];
        for (var i = 0; i < mats.Length; i++) mats[i] = new double[16];
        fk.ComputeLinkTransformsInto(q, mats);
        var (gx, gy, gz) = frame.Model.Gravity;

        var solution = frame.SelfWeight!;
        var at = frame.EvaluateMember(solution, attachment.MemberId, attachment.T);
        double[] robotBase = Transforms.Multiply(at.DeformedFrame, mount);
        (double X, double Y, double Z) com = default, force = default, moment = default;
        var converged = false;
        var it = 0;
        while (it < o.MaxIterations && !converged)
        {
            it++;
            // Gravity wrench of the robot at the current deformed attachment.
            double cx = 0, cy = 0, cz = 0, mx = 0, my = 0, mz = 0;
            double px = at.DeformedFrame[3], py = at.DeformedFrame[7], pz = at.DeformedFrame[11];
            foreach (var l in links)
            {
                var w = Transforms.Multiply(robotBase, mats[l.Index]);
                Transforms.TransformPointInto(w, l.X, l.Y, l.Z, out var x, out var y, out var z);
                cx += l.M * x; cy += l.M * y; cz += l.M * z;
                double fx = l.M * gx, fy = l.M * gy, fz = l.M * gz, rx = x - px, ry = y - py, rz = z - pz;
                mx += ry * fz - rz * fy; my += rz * fx - rx * fz; mz += rx * fy - ry * fx;
            }
            com = total > 0 ? (cx / total, cy / total, cz / total) : (robotBase[3], robotBase[7], robotBase[11]);
            force = (total * gx, total * gy, total * gz);
            moment = (mx, my, mz);

            var next = frame.Solve(new[] { new MemberWrench(attachment.MemberId, attachment.T, force.X, force.Y, force.Z, mx, my, mz) });
            var nextAt = frame.EvaluateMember(next, attachment.MemberId, attachment.T);
            var dt = FrameSolution.Norm(nextAt.Displacement.X - at.Displacement.X, nextAt.Displacement.Y - at.Displacement.Y, nextAt.Displacement.Z - at.Displacement.Z);
            var dr = FrameSolution.Norm(nextAt.Rotation.X - at.Rotation.X, nextAt.Rotation.Y - at.Rotation.Y, nextAt.Rotation.Z - at.Rotation.Z);
            solution = next; at = nextAt;
            robotBase = Transforms.Multiply(at.DeformedFrame, mount);
            converged = dt <= o.TranslationTolM && dr <= o.RotationTolRad;
        }

        var linkFrames = mats.Select(m => Transforms.Multiply(robotBase, m)).ToArray();
        var ok = CheckLimits(solution, o, diagnostics);
        var status = converged ? FrameStatus.Success : FrameStatus.NonConvergence;
        if (!converged) diagnostics.Add($"coupling did not converge in {o.MaxIterations} iteration(s)");
        return new StructureMountedRobotResult(status, it, total, com, force, moment, solution, at, robotBase, linkFrames,
            ok && converged, diagnostics);
    }

    internal static (List<(int Index, double M, double X, double Y, double Z)> Links, double Total, List<string> Diagnostics) MassList(KinematicTree tree, IReadOnlyList<LinkMass> masses)
    {
        ArgumentNullException.ThrowIfNull(masses);
        var diagnostics = new List<string>();
        var links = new List<(int Index, double M, double X, double Y, double Z)>();
        var withMass = new HashSet<int>();
        foreach (var lm in masses)
        {
            if (!(lm.MassKg >= 0) || !double.IsFinite(lm.MassKg)) throw new ArgumentOutOfRangeException(nameof(masses), $"link '{lm.Link}': mass must be non-negative and finite");
            if (!double.IsFinite(lm.ComX) || !double.IsFinite(lm.ComY) || !double.IsFinite(lm.ComZ)) throw new ArgumentOutOfRangeException(nameof(masses), $"link '{lm.Link}': centre of mass is not finite");
            var i = tree.IndexOfLink(lm.Link);
            links.Add((i, lm.MassKg, lm.ComX, lm.ComY, lm.ComZ));
            withMass.Add(i);
        }
        var missing = tree.Links.Where((_, i) => !withMass.Contains(i)).Select(l => l.Name).ToList();
        if (missing.Count > 0) diagnostics.Add($"incomplete physical data: no mass for link(s) {string.Join(", ", missing)}; they count as massless");
        var total = links.Sum(l => l.M);
        if (!double.IsFinite(total)) throw new ArgumentOutOfRangeException(nameof(masses), "total mass must be finite");
        if (total == 0) diagnostics.Add("robot mass is zero: no robot load");
        return (links, total, diagnostics);
    }

    internal static bool CheckLimits(FrameSolution solution, CouplingOptions o, List<string> diagnostics)
    {
        var ok = true;
        if (o.SpanDivisor is double divisor)
            foreach (var member in solution.Frame.Model.Members)
            {
                var check = FrameVerification.MemberDeflection(solution, member.Id, divisor);
                if (check.Status == CheckStatus.Passed) continue;
                diagnostics.Add($"{member.Id}: chord deviation {check.Demand:G6} m, limit {check.Limit:G6} m ({check.Status})");
                ok = false;
            }
        if (o.MaxTranslationM is { } maxT && solution.MaxTranslationM > maxT)
        {
            ok = false;
            diagnostics.Add($"translation {solution.MaxTranslationM * 1000:F3} mm over the limit {maxT * 1000:F3} mm");
        }
        if (o.MaxRotationRad is { } maxR && solution.MaxRotationRad > maxR)
        {
            ok = false;
            diagnostics.Add($"rotation {solution.MaxRotationRad:E3} rad over the limit {maxR:E3} rad");
        }
        if (o.CheckSecondOrderDrift)
        {
            var drift = solution.SecondOrder;
            if (drift is null)
            {
                diagnostics.Add("second-order tangent unstable or mesh too coarse");
                ok = false;
            }
            else if ((o.MaxTranslationM is { } t && drift.Value.TranslationM > t)
                || (o.MaxRotationRad is { } r && drift.Value.RotationRad > r))
            {
                diagnostics.Add($"second-order drift exceeds limits ({drift.Value.TranslationM:G6} m, {drift.Value.RotationRad:G6} rad)");
                ok = false;
            }
        }
        if (o.MaxShearPa is { } shear && !(solution.MaxShearPa <= shear))
        {
            ok = false;
            diagnostics.Add($"shear stress exceeds {shear:G6} Pa or circular section properties are missing");
        }
        if (o.MinBucklingFactor is { } minimum)
        {
            var buckling = solution.Frame.LinearBuckling(solution);
            if (!buckling.Converged || !(buckling.LoadFactor >= minimum))
            {
                ok = false;
                diagnostics.Add(buckling.Converged ? $"buckling factor {buckling.LoadFactor:G5} below {minimum:G5}"
                    : "buckling mode unresolved; refine the frame mesh");
            }
        }
        if (o.MaxStressPa is { } maxS)
        {
            if (double.IsNaN(solution.MaxStressPa))
            {
                ok = false;
                diagnostics.Add($"stress unavailable: member {solution.MaxStressMember} requires area, Wy and Wz");
            }
            else if (solution.MaxStressPa > maxS)
            {
                ok = false;
                diagnostics.Add($"stress {solution.MaxStressPa / 1e6:F3} MPa in member '{solution.MaxStressMember}' over the limit {maxS / 1e6:F3} MPa");
            }
        }
        return ok;
    }
}
