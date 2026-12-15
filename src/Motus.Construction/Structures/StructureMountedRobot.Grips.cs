using System.Collections.Concurrent;
using System.Globalization;
using System.Runtime.CompilerServices;
using Motus.Geometry;

namespace Motus.Construction.Structures;

/// <summary>
/// Stiffness of one grip in the member frame at the grip (local x along the member): translations in N/m, rotations
/// in N·m/rad. <see cref="double.PositiveInfinity"/> = rigid, 0 = released (transmits no force or moment), a finite
/// positive value = spring (gripper and robot compliance lumped at the grip).
/// </summary>
public sealed record GripStiffness(double Kx, double Ky, double Kz, double Krx, double Kry, double Krz)
{
    public static GripStiffness Rigid { get; } = new(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity,
        double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
    /// <summary>Rigid translations, free rotations (ball joint).</summary>
    public static GripStiffness Pin { get; } = new(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity, 0, 0, 0);

    internal double this[int d] => d switch { 0 => Kx, 1 => Ky, 2 => Kz, 3 => Krx, 4 => Kry, _ => Krz };
}

/// <summary>
/// One grip of the robot on the structure: link <paramref name="Link"/> holds <paramref name="MemberId"/> at parameter
/// <paramref name="T"/>. <paramref name="GripInLink"/> (row-major 4×4) is the grip frame in the link frame; in the
/// reference state it must match the member frame at T (x along the member). Null stiffness = rigid.
/// </summary>
public sealed record RobotGrip(string MemberId, double T, string Link, double[] GripInLink, GripStiffness? Stiffness = null);

/// <summary>Wrench that one grip applies to the structure (global axes, moment about the grip centreline point).</summary>
public sealed record GripLoad(string MemberId, double T, (double X, double Y, double Z) Force, (double X, double Y, double Z) Moment);

/// <summary>Result of a robot that holds the structure with one or more grips.</summary>
public sealed record MultiGripResult(
    FrameStatus Status,
    int Iterations,
    double TotalMassKg,
    (double X, double Y, double Z) CentreOfMass,
    IReadOnlyList<GripLoad> GripLoads,
    FrameSolution? Solution,
    IReadOnlyList<MemberPoint>? GripPoints,
    double[]? RobotBase,
    double[][]? LinkFrames,
    bool WithinLimits,
    IReadOnlyList<string> Diagnostics);

public static partial class StructureMountedRobot
{
    /// <summary>
    /// Robot as one rigid body that holds the structure with several grips (statically indeterminate). Unknowns: the
    /// grip wrenches λ (on the structure) and the small body motion x = (t, θ) about the reference base origin.
    /// Equations: (C + S) λ − G x = −a₀ for each grip DOF (C = B K⁻¹ Bᵀ grip compliance from the prepared factor,
    /// S = grip compliance 1/k, a₀ = self-weight motion of the grip point); a released DOF has λ = 0; and Σ Gᵢᵀ λᵢ = W
    /// (robot gravity wrench). So the total wrench is conserved and the sharing follows the stiffness. The robot base
    /// comes from grip 0: base = (member frame at T₀) · (FK(link₀) · GripInLink₀)⁻¹; every other grip must match its
    /// member point in the reference state (<see cref="FrameStatus.IncompatibleAttachment"/> if not).
    /// </summary>
    public static MultiGripResult EvaluateGrips(PreparedFrame frame, TreeForwardKinematics fk, IReadOnlyList<LinkMass> masses,
        IReadOnlyList<double> q, IReadOnlyList<RobotGrip> grips, CouplingOptions? options = null,
        double compatibilityTolM = 1e-3, double compatibilityTolRad = 1e-2)
    {
        ArgumentNullException.ThrowIfNull(frame);
        ArgumentNullException.ThrowIfNull(fk);
        var o = options ?? new CouplingOptions();
        StructuralInputs.Validate(o);
        StructuralInputs.Validate(grips);
        StructuralInputs.JointValues(fk, q);
        StructuralInputs.Limit(compatibilityTolM, nameof(compatibilityTolM));
        StructuralInputs.Limit(compatibilityTolRad, nameof(compatibilityTolRad));
        var (links, total, diagnostics) = MassList(fk.Tree, masses);
        MultiGripResult Fail(FrameStatus s, string why)
        {
            diagnostics.Add(why);
            return new MultiGripResult(s, 0, total, default, Array.Empty<GripLoad>(), null, null, null, null, false, diagnostics);
        }
        if (frame.Status != FrameStatus.Success) return Fail(frame.Status, frame.Note);

        var tree = fk.Tree;
        var mats = new double[tree.Links.Count][];
        for (var i = 0; i < mats.Length; i++) mats[i] = new double[16];
        fk.ComputeLinkTransformsInto(q, mats);
        var self = frame.SelfWeight!;
        var n = grips.Count;
        var refPts = grips.Select(g => frame.EvaluateMember(self, g.MemberId, g.T)).ToArray();
        var gripInRoot = grips.Select(g => Transforms.Multiply(mats[tree.IndexOfLink(g.Link)], g.GripInLink)).ToArray();
        var baseRef = Transforms.Multiply(refPts[0].ReferenceFrame, Transforms.Inverse(gripInRoot[0]));

        // Compatibility in the reference state.
        for (var i = 1; i < n; i++)
        {
            var w = Transforms.Multiply(baseRef, gripInRoot[i]);
            var rf = refPts[i].ReferenceFrame;
            var dp = FrameSolution.Norm(w[3] - rf[3], w[7] - rf[7], w[11] - rf[11]);
            var tr = 0.0;
            for (var r = 0; r < 3; r++) for (var c = 0; c < 3; c++) tr += w[r * 4 + c] * rf[r * 4 + c];
            var angle = Math.Acos(Math.Clamp((tr - 1) / 2, -1, 1));
            var k = grips[i].Stiffness ?? GripStiffness.Rigid;
            var rotHeld = k.Krx > 0 || k.Kry > 0 || k.Krz > 0;
            if (dp > compatibilityTolM || (rotHeld && angle > compatibilityTolRad))
                return Fail(FrameStatus.IncompatibleAttachment,
                    $"grip {i} on '{grips[i].MemberId}' is {dp * 1000:F2} mm / {angle:F3} rad from its member point; FK and structure do not close the loop");
        }

        // Grip compliance C (6n × 6n, global) from unit wrenches on the prepared factor. Cached for each grip set.
        var C = GripCompliance(frame, grips);

        // Local grip frames (rotation part of the reference member frame).
        var R = refPts.Select(p => new[,] { { p.ReferenceFrame[0], p.ReferenceFrame[1], p.ReferenceFrame[2] }, { p.ReferenceFrame[4], p.ReferenceFrame[5], p.ReferenceFrame[6] }, { p.ReferenceFrame[8], p.ReferenceFrame[9], p.ReferenceFrame[10] } }).ToArray();
        double[] ToLocal(int i, double[] v6) { var o6 = new double[6]; for (var b = 0; b < 2; b++) for (var r = 0; r < 3; r++) for (var c = 0; c < 3; c++) o6[b * 3 + r] += R[i][c, r] * v6[b * 3 + c]; return o6; }
        double[] ToGlobal(int i, double[] v6) { var o6 = new double[6]; for (var b = 0; b < 2; b++) for (var r = 0; r < 3; r++) for (var c = 0; c < 3; c++) o6[b * 3 + r] += R[i][r, c] * v6[b * 3 + c]; return o6; }

        double pbx = baseRef[3], pby = baseRef[7], pbz = baseRef[11];
        var x = new double[6];
        double[] lambda = new double[6 * n];
        double[] robotBase = baseRef;
        (double, double, double) com = default;
        var converged = false;
        var it = 0;
        var (gx, gy, gz) = frame.Model.Gravity;
        while (it < o.MaxIterations && !converged)
        {
            it++;
            // Robot gravity wrench about the moved body point.
            robotBase = MoveRigid(baseRef, x);
            double cx = 0, cy = 0, cz = 0, wmx = 0, wmy = 0, wmz = 0;
            double bx = robotBase[3], by = robotBase[7], bz = robotBase[11];
            foreach (var l in links)
            {
                var w = Transforms.Multiply(robotBase, mats[l.Index]);
                Transforms.TransformPointInto(w, l.X, l.Y, l.Z, out var px, out var py, out var pz);
                cx += l.M * px; cy += l.M * py; cz += l.M * pz;
                double fx = l.M * gx, fy = l.M * gy, fz = l.M * gz, rx = px - bx, ry = py - by, rz = pz - bz;
                wmx += ry * fz - rz * fy; wmy += rz * fx - rx * fz; wmz += rx * fy - ry * fx;
            }
            com = total > 0 ? (cx / total, cy / total, cz / total) : (bx, by, bz);
            var W = new[] { total * gx, total * gy, total * gz, wmx, wmy, wmz };

            // KKT in local grip coordinates: unknowns λ_local (6n) and x (6).
            var size = 6 * n + 6;
            var A = new double[size, size];
            var rhs = new double[size];
            for (var i = 0; i < n; i++)
            {
                var k = grips[i].Stiffness ?? GripStiffness.Rigid;
                double rix = refPts[i].ReferenceFrame[3] - pbx, riy = refPts[i].ReferenceFrame[7] - pby, riz = refPts[i].ReferenceFrame[11] - pbz;
                // G_i (global 6×6): [I, −[r]×; 0, I]
                var G = new double[6, 6];
                for (var a = 0; a < 6; a++) G[a, a] = 1;
                G[0, 4] = riz; G[0, 5] = -riy; G[1, 3] = -riz; G[1, 5] = rix; G[2, 3] = riy; G[2, 4] = -rix;
                var a0 = refPts[i];
                var a0l = ToLocal(i, new[] { a0.Displacement.X, a0.Displacement.Y, a0.Displacement.Z, a0.Rotation.X, a0.Rotation.Y, a0.Rotation.Z });
                for (var dl = 0; dl < 6; dl++)
                {
                    var row = 6 * i + dl;
                    if (k[dl] == 0) { A[row, row] = 1; continue; }
                    for (var j = 0; j < n; j++)
                        for (var el = 0; el < 6; el++)
                        {
                            // (Rᵢᵀ C_ij R_j)[dl, el]
                            var e = new double[6]; e[el] = 1;
                            var eg = ToGlobal(j, e);
                            var cg = new double[6];
                            for (var r = 0; r < 6; r++) for (var c = 0; c < 6; c++) cg[r] += C[6 * i + r, 6 * j + c] * eg[c];
                            A[row, 6 * j + el] += ToLocal(i, cg)[dl];
                        }
                    if (!double.IsPositiveInfinity(k[dl])) A[row, row] += 1 / k[dl];
                    for (var c = 0; c < 6; c++)
                    {
                        var gc = new double[6];
                        for (var r = 0; r < 6; r++) gc[r] = G[r, c];
                        A[row, 6 * n + c] -= ToLocal(i, gc)[dl];
                    }
                    rhs[row] = -a0l[dl];
                }
                // Equilibrium rows: Σ Gᵢᵀ Rᵢ λ_local = W
                for (var el = 0; el < 6; el++)
                {
                    var e = new double[6]; e[el] = 1;
                    var eg = ToGlobal(i, e);
                    for (var r = 0; r < 6; r++)
                    {
                        var v = 0.0;
                        for (var c = 0; c < 6; c++) v += G[c, r] * eg[c];
                        A[6 * n + r, 6 * i + el] += v;
                    }
                }
            }
            for (var r = 0; r < 6; r++) rhs[6 * n + r] = W[r];
            var sol = FrameKernel.SolveDense(A, rhs);
            if (sol is null)
                return Fail(FrameStatus.Mechanism, "the grips cannot carry the robot (singular load sharing: too many released DOFs or a rigid robot on rigid supports)");
            var dx = 0.0;
            for (var r = 0; r < 6; r++) dx = Math.Max(dx, Math.Abs(sol[6 * n + r] - x[r]));
            for (var r = 0; r < 6; r++) x[r] = sol[6 * n + r];
            for (var i = 0; i < n; i++)
            {
                var l6 = new double[6];
                Array.Copy(sol, 6 * i, l6, 0, 6);
                Array.Copy(ToGlobal(i, l6), 0, lambda, 6 * i, 6);
            }
            converged = it > 1 && dx <= Math.Min(o.TranslationTolM, o.RotationTolRad);
        }

        var loads = grips.Select((g, i) => new GripLoad(g.MemberId, g.T, (lambda[6 * i], lambda[6 * i + 1], lambda[6 * i + 2]), (lambda[6 * i + 3], lambda[6 * i + 4], lambda[6 * i + 5]))).ToList();
        var final = frame.Solve(loads.Select(l => new MemberWrench(l.MemberId, l.T, l.Force.X, l.Force.Y, l.Force.Z, l.Moment.X, l.Moment.Y, l.Moment.Z)).ToList());
        var points = grips.Select(g => frame.EvaluateMember(final, g.MemberId, g.T)).ToList();
        robotBase = MoveRigid(baseRef, x);
        var linkFrames = mats.Select(m => Transforms.Multiply(robotBase, m)).ToArray();
        var ok = CheckLimits(final, o, diagnostics);
        if (!converged) diagnostics.Add($"coupling did not converge in {o.MaxIterations} iteration(s)");
        return new MultiGripResult(converged ? FrameStatus.Success : FrameStatus.NonConvergence, it, total, com, loads, final, points,
            robotBase, linkFrames, ok && converged, diagnostics);
    }

    static readonly ConditionalWeakTable<object, ConcurrentDictionary<string, double[,]>> ComplianceCache = new();
    const int MaxCachedGripSets = 64;
    /// <summary>Number of cached grip sets for the factor of <paramref name="frame"/>. For tests.</summary>
    internal static int CachedGripSets(PreparedFrame frame) =>
        ComplianceCache.TryGetValue(frame.FactorKey, out var sets) ? sets.Count : 0;

    /// <summary>
    /// C = B K⁻¹ Bᵀ for the grip points. It depends only on the stiffness factor and the grip member points, not on the
    /// joint values, the masses or a locked-in stage state. Views that share a factor share the cache entry. Read only.
    /// </summary>
    static double[,] GripCompliance(PreparedFrame frame, IReadOnlyList<RobotGrip> grips)
    {
        var key = string.Join("", grips.Select(g => g.MemberId + "" + g.T.ToString("R", CultureInfo.InvariantCulture)));
        var sets = ComplianceCache.GetValue(frame.FactorKey, _ => new ConcurrentDictionary<string, double[,]>(StringComparer.Ordinal));
        if (sets.TryGetValue(key, out var cached)) return cached;
        var n = grips.Count;
        var C = new double[6 * n, 6 * n];
        for (var j = 0; j < n; j++)
            for (var k = 0; k < 6; k++)
            {
                var e = new double[6]; e[k] = 1;
                var s = frame.Solve(new[] { new MemberWrench(grips[j].MemberId, grips[j].T, e[0], e[1], e[2], e[3], e[4], e[5]) }, includeSelfWeight: false);
                for (var i = 0; i < n; i++)
                {
                    var p = frame.EvaluateMember(s, grips[i].MemberId, grips[i].T);
                    var col = new[] { p.Displacement.X, p.Displacement.Y, p.Displacement.Z, p.Rotation.X, p.Rotation.Y, p.Rotation.Z };
                    for (var r = 0; r < 6; r++) C[6 * i + r, 6 * j + k] = col[r];
                }
            }
        if (sets.Count < MaxCachedGripSets) sets.TryAdd(key, C);
        return C;
    }

    /// <summary>Small rigid motion x = (t, θ) applied to a pose about its own origin.</summary>
    static double[] MoveRigid(double[] pose, double[] x)
    {
        var angle = FrameSolution.Norm(x[3], x[4], x[5]);
        var rot = Transforms.FromAxisAngle(x[3], x[4], x[5], angle);
        var m = Transforms.Multiply(rot, pose);
        m[3] = pose[3] + x[0]; m[7] = pose[7] + x[1]; m[11] = pose[11] + x[2];
        return m;
    }
}
