namespace Motus.Construction.Structures;

/// <summary>Degrees of freedom of a frame node, in the frame's global axes.</summary>
[Flags]
public enum FrameDofs
{
    None = 0,
    Ux = 1, Uy = 2, Uz = 4,
    Rx = 8, Ry = 16, Rz = 32,
    Translations = Ux | Uy | Uz,
    All = Translations | Rx | Ry | Rz,
}

/// <summary>Result status of a frame preparation or solve. A limit check is a separate diagnostic, not a status.</summary>
public enum FrameStatus
{
    Success,
    /// <summary>The stiffness matrix is singular: a node or DOF is not restrained (see the note).</summary>
    Mechanism,
    /// <summary>A coupled iteration did not reach its tolerances in the iteration limit.</summary>
    NonConvergence,
    /// <summary>Robot forward kinematics and the structure do not close the loop between grips.</summary>
    IncompatibleAttachment,
}

/// <summary>Structural node (metres, in the model's global axes).</summary>
public sealed record FrameNode(string Id, double X, double Y, double Z);

/// <summary>
/// Effective section properties of a prismatic member. Measured values can go in directly.
/// </summary>
/// <param name="EA">Axial stiffness (N).</param>
/// <param name="EIy">Bending stiffness about local y (N·m²): deflection along local z.</param>
/// <param name="EIz">Bending stiffness about local z (N·m²): deflection along local y.</param>
/// <param name="GJ">Torsional stiffness (N·m²).</param>
/// <param name="MassPerMetre">Mass per length (kg/m) for self-weight; 0 = no self-weight.</param>
public sealed record FrameSection(double EA, double EIy, double EIz, double GJ, double MassPerMetre)
{
    /// <summary>Circular hollow tube (isotropic idealisation): A, I and J = 2I from the radii.</summary>
    public static FrameSection Tube(double youngPa, double shearPa, double densityKgM3, double outerRadiusM, double wallM)
    {
        if (!(outerRadiusM > 0) || !(wallM > 0)) throw new ArgumentOutOfRangeException(nameof(outerRadiusM), "radius and wall must be positive");
        var ri = Math.Max(0, outerRadiusM - wallM);
        var a = Math.PI * (outerRadiusM * outerRadiusM - ri * ri);
        var i = Math.PI / 4 * (Math.Pow(outerRadiusM, 4) - Math.Pow(ri, 4));
        return new FrameSection(youngPa * a, youngPa * i, youngPa * i, shearPa * 2 * i, densityKgM3 * a);
    }

    internal void Validate(string member)
    {
        foreach (var (v, n) in new[] { (EA, nameof(EA)), (EIy, nameof(EIy)), (EIz, nameof(EIz)), (GJ, nameof(GJ)) })
            if (!(v > 0) || !double.IsFinite(v)) throw new ArgumentOutOfRangeException(n, $"member '{member}': {n} must be positive and finite");
        if (!(MassPerMetre >= 0) || !double.IsFinite(MassPerMetre))
            throw new ArgumentOutOfRangeException(nameof(MassPerMetre), $"member '{member}': mass per metre must be non-negative and finite");
    }
}

/// <summary>Straight member from <paramref name="NodeA"/> to <paramref name="NodeB"/>, rigidly connected at both ends.</summary>
public sealed record FrameMember(string Id, string NodeA, string NodeB, FrameSection Section);

/// <summary>Support: the <paramref name="Fixed"/> DOFs of the node are held at zero.</summary>
public sealed record FrameSupport(string NodeId, FrameDofs Fixed = FrameDofs.All);

/// <summary>
/// Reference (undeformed) frame model. Gravity is a vector in the model axes (m/s²), for example (0, 0, −9.81) for Z-up.
/// Each member is split into <see cref="ElementsPerMember"/> elements.
/// </summary>
public sealed record FrameModel(
    IReadOnlyList<FrameNode> Nodes,
    IReadOnlyList<FrameMember> Members,
    IReadOnlyList<FrameSupport> Supports,
    (double X, double Y, double Z) Gravity,
    int ElementsPerMember = 8);

/// <summary>
/// Point force (N) and moment (N·m) in global axes on a member at parameter <paramref name="T"/> (0 = NodeA, 1 = NodeB),
/// applied on the member centreline.
/// </summary>
public sealed record MemberWrench(string MemberId, double T, double Fx, double Fy, double Fz, double Mx = 0, double My = 0, double Mz = 0);

/// <summary>A point on a member: reference and deformed frames (row-major 4×4, columns = local x, y, z), displacement (m) and small rotation vector (rad).</summary>
public sealed record MemberPoint(
    double[] ReferenceFrame,
    double[] DeformedFrame,
    (double X, double Y, double Z) Displacement,
    (double X, double Y, double Z) Rotation);

/// <summary>Displacement field of one load case on a <see cref="PreparedFrame"/>. The reference model does not change.</summary>
public sealed class FrameSolution
{
    readonly PreparedFrame frame;
    internal readonly double[] U;

    internal FrameSolution(PreparedFrame frame, double[] u, Dictionary<string, double[]> reactions, double residual)
    {
        this.frame = frame;
        U = u;
        Reactions = reactions;
        RelativeResidual = residual;
        for (var i = 0; i < u.Length / 6; i++)
        {
            MaxTranslationM = Math.Max(MaxTranslationM, Norm(u[i * 6], u[i * 6 + 1], u[i * 6 + 2]));
            MaxRotationRad = Math.Max(MaxRotationRad, Norm(u[i * 6 + 3], u[i * 6 + 4], u[i * 6 + 5]));
        }
    }

    /// <summary>Largest node translation (m) over all element nodes.</summary>
    public double MaxTranslationM { get; }
    /// <summary>Largest node rotation (rad) over all element nodes.</summary>
    public double MaxRotationRad { get; }
    /// <summary>Support reactions by node id: Fx, Fy, Fz (N), Mx, My, Mz (N·m) in global axes; 0 on free DOFs.</summary>
    public IReadOnlyDictionary<string, double[]> Reactions { get; }
    /// <summary>|K u − f| / |f| on the free DOFs (0 when there is no load).</summary>
    public double RelativeResidual { get; }

    /// <summary>Translation (m) and rotation (rad) of a model node.</summary>
    public (double X, double Y, double Z, double Rx, double Ry, double Rz) Node(string nodeId)
    {
        var i = frame.NodeIndex(nodeId) * 6;
        return (U[i], U[i + 1], U[i + 2], U[i + 3], U[i + 4], U[i + 5]);
    }

    internal static double Norm(double x, double y, double z) => Math.Sqrt(x * x + y * y + z * z);
}

/// <summary>
/// Linear elastic 3D Euler–Bernoulli frame, prepared once: DOF map, element matrices, Cholesky factor and the
/// self-weight solution. <see cref="Solve"/> reuses the factor for every new load case, so a new robot state does not
/// rebuild the stiffness. Self-weight uses consistent equivalent nodal loads. A <see cref="MemberWrench"/> is mapped to
/// the element nodes by the transpose of the element interpolation (energy-consistent). Small displacements and
/// rotations, rigid connections, no buckling.
/// </summary>
public sealed class PreparedFrame
{
    readonly Dictionary<string, int> nodeIndex = new(StringComparer.Ordinal);
    readonly Dictionary<string, int> memberIndex = new(StringComparer.Ordinal);
    readonly List<(double X, double Y, double Z)> pos = new();
    readonly List<(int A, int B, double[,] K, double[,] T, double[,] Kg, double L)> elements = new();
    readonly int[] map;
    readonly int freeCount;
    readonly double[,]? factor;
    readonly double[] selfWeightLoad;
    readonly int ne;

    PreparedFrame(FrameModel model)
    {
        ArgumentNullException.ThrowIfNull(model);
        Model = model;
        ne = model.ElementsPerMember;
        if (ne is < 1 or > 256) throw new ArgumentOutOfRangeException(nameof(model), "ElementsPerMember must be 1..256");
        var (gx, gy, gz) = model.Gravity;
        if (!double.IsFinite(gx) || !double.IsFinite(gy) || !double.IsFinite(gz)) throw new ArgumentOutOfRangeException(nameof(model), "gravity must be finite");

        foreach (var n in model.Nodes)
        {
            if (!double.IsFinite(n.X) || !double.IsFinite(n.Y) || !double.IsFinite(n.Z)) throw new ArgumentOutOfRangeException(nameof(model), $"node '{n.Id}' is not finite");
            if (!nodeIndex.TryAdd(n.Id, pos.Count)) throw new ArgumentException($"duplicate node '{n.Id}'", nameof(model));
            pos.Add((n.X, n.Y, n.Z));
        }
        foreach (var m in model.Members)
        {
            if (!memberIndex.TryAdd(m.Id, elements.Count)) throw new ArgumentException($"duplicate member '{m.Id}'", nameof(model));
            m.Section.Validate(m.Id);
            int a = NodeIndex(m.NodeA), b = NodeIndex(m.NodeB);
            var chain = new List<int> { a };
            for (var k = 1; k < ne; k++)
            {
                var t = (double)k / ne;
                pos.Add((pos[a].X + t * (pos[b].X - pos[a].X), pos[a].Y + t * (pos[b].Y - pos[a].Y), pos[a].Z + t * (pos[b].Z - pos[a].Z)));
                chain.Add(pos.Count - 1);
            }
            chain.Add(b);
            var s = m.Section;
            for (var k = 0; k < ne; k++)
            {
                var (kl, T, L) = FrameKernel.Element(pos[chain[k]], pos[chain[k + 1]], s.EA, s.EIy, s.EIz, s.GJ);
                elements.Add((chain[k], chain[k + 1], kl, T, FrameKernel.Multiply(FrameKernel.Transpose(T), FrameKernel.Multiply(kl, T)), L));
            }
        }

        var n6 = pos.Count * 6;
        var fixedDof = new bool[n6];
        foreach (var sup in model.Supports)
        {
            var i = NodeIndex(sup.NodeId);
            for (var d = 0; d < 6; d++) if (((int)sup.Fixed & (1 << d)) != 0) fixedDof[i * 6 + d] = true;
        }
        map = new int[n6];
        for (var d = 0; d < n6; d++) map[d] = fixedDof[d] ? -1 : freeCount++;

        // Consistent self-weight: uniform load q = (mass per metre) g on each element.
        selfWeightLoad = new double[n6];
        for (var mi = 0; mi < model.Members.Count; mi++)
        {
            var mpm = model.Members[mi].Section.MassPerMetre;
            if (mpm == 0) continue;
            for (var k = 0; k < ne; k++)
            {
                var e = elements[mi * ne + k];
                var ql = Rotate(e.T, mpm * gx, mpm * gy, mpm * gz);
                double L = e.L, h = L / 2, m12 = L * L / 12;
                var fl = new double[12];
                fl[0] = fl[6] = ql[0] * h;
                fl[1] = fl[7] = ql[1] * h; fl[5] = ql[1] * m12; fl[11] = -ql[1] * m12;
                fl[2] = fl[8] = ql[2] * h; fl[4] = -ql[2] * m12; fl[10] = ql[2] * m12;
                Scatter(selfWeightLoad, e.A, e.B, FrameKernel.MultiplyTransposeVec(e.T, fl));
            }
        }

        var K = new double[freeCount, freeCount];
        foreach (var e in elements)
            for (var r = 0; r < 12; r++)
            {
                var gr = map[(r < 6 ? e.A : e.B) * 6 + r % 6];
                if (gr < 0) continue;
                for (var c = 0; c < 12; c++)
                {
                    var gc = map[(c < 6 ? e.A : e.B) * 6 + c % 6];
                    if (gc >= 0) K[gr, gc] += e.Kg[r, c];
                }
            }
        // Pivot check against each DOF's own diagonal term, so translation and rotation units do not mix.
        var bad = FrameKernel.Cholesky(K, (_, diag) => 1e-10 * Math.Abs(diag), out var minRatio);
        MinPivotRatio = minRatio;
        if (bad >= 0)
        {
            var d = Array.IndexOf(map, bad);
            Status = FrameStatus.Mechanism;
            Note = $"mechanism: singular stiffness at {DescribeDof(d)}";
            return;
        }
        factor = K;
        Status = FrameStatus.Success;
        Note = "ok";
        SelfWeight = SolveLoad(selfWeightLoad);
    }

    /// <summary>Assemble and factorise <paramref name="model"/>. Invalid input throws; a mechanism gives <see cref="FrameStatus.Mechanism"/>.</summary>
    public static PreparedFrame Prepare(FrameModel model) => new(model);

    public FrameModel Model { get; }
    public FrameStatus Status { get; }
    public string Note { get; }
    /// <summary>Smallest Cholesky pivot / original diagonal ratio (1 = well conditioned; near 0 = near mechanism).</summary>
    public double MinPivotRatio { get; }
    /// <summary>Self-weight solution (null when <see cref="Status"/> is not success).</summary>
    public FrameSolution? SelfWeight { get; }
    /// <summary>Number of element nodes (model nodes plus member subdivision nodes).</summary>
    public int ElementNodeCount => pos.Count;

    /// <summary>Solve for <paramref name="loads"/>, plus self-weight when <paramref name="includeSelfWeight"/>. Reuses the factor.</summary>
    public FrameSolution Solve(IReadOnlyList<MemberWrench> loads, bool includeSelfWeight = true)
    {
        ArgumentNullException.ThrowIfNull(loads);
        if (factor is null) throw new InvalidOperationException(Note);
        var f = includeSelfWeight ? (double[])selfWeightLoad.Clone() : new double[selfWeightLoad.Length];
        foreach (var w in loads) AddWrench(f, w);
        return SolveLoad(f);
    }

    /// <summary>Reference and deformed point and frame on <paramref name="memberId"/> at parameter <paramref name="t"/> (0..1).</summary>
    public MemberPoint EvaluateMember(FrameSolution solution, string memberId, double t)
    {
        ArgumentNullException.ThrowIfNull(solution);
        var (e, xi) = Locate(memberId, t);
        var ue = new double[12];
        for (var d = 0; d < 6; d++) { ue[d] = solution.U[e.A * 6 + d]; ue[6 + d] = solution.U[e.B * 6 + d]; }
        var ul = FrameKernel.MultiplyVec(e.T, ue);
        var (n, dn) = Shape(xi, e.L);
        double ux = 0, uy = 0, uz = 0, rx = 0, ry = 0, rz = 0;
        for (var i = 0; i < 12; i++)
        {
            ux += n[0, i] * ul[i]; uy += n[1, i] * ul[i]; uz += n[2, i] * ul[i];
            rx += dn[0, i] * ul[i]; ry += dn[1, i] * ul[i]; rz += dn[2, i] * ul[i];
        }
        var dg = RotateBack(e.T, ux, uy, uz);
        var rg = RotateBack(e.T, rx, ry, rz);
        var p = pos[e.A]; var q = pos[e.B];
        double ox = p.X + xi * (q.X - p.X), oy = p.Y + xi * (q.Y - p.Y), oz = p.Z + xi * (q.Z - p.Z);
        var reference = new double[16];
        for (var r = 0; r < 3; r++) for (var c = 0; c < 3; c++) reference[r * 4 + c] = e.T[c, r];
        reference[3] = ox; reference[7] = oy; reference[11] = oz; reference[15] = 1;
        var angle = FrameSolution.Norm(rg[0], rg[1], rg[2]);
        var rot = Motus.Geometry.Transforms.FromAxisAngle(rg[0], rg[1], rg[2], angle);
        var deformed = Motus.Geometry.Transforms.Multiply(rot, reference);
        deformed[3] = ox + dg[0]; deformed[7] = oy + dg[1]; deformed[11] = oz + dg[2];
        return new MemberPoint(reference, deformed, (dg[0], dg[1], dg[2]), (rg[0], rg[1], rg[2]));
    }

    internal int NodeIndex(string id) =>
        nodeIndex.TryGetValue(id, out var i) ? i : throw new ArgumentException($"unknown node '{id}'");

    (( int A, int B, double[,] K, double[,] T, double[,] Kg, double L) E, double Xi) Locate(string memberId, double t)
    {
        if (!memberIndex.TryGetValue(memberId, out var first)) throw new ArgumentException($"unknown member '{memberId}'");
        if (!(t >= 0 && t <= 1)) throw new ArgumentOutOfRangeException(nameof(t), "member parameter must be in 0..1");
        var k = Math.Min((int)Math.Floor(t * ne), ne - 1);
        return (elements[first + k], t * ne - k);
    }

    void AddWrench(double[] f, MemberWrench w)
    {
        foreach (var v in new[] { w.Fx, w.Fy, w.Fz, w.Mx, w.My, w.Mz })
            if (!double.IsFinite(v)) throw new ArgumentOutOfRangeException(nameof(w), $"wrench on '{w.MemberId}' is not finite");
        var (e, xi) = Locate(w.MemberId, w.T);
        var fl = Rotate(e.T, w.Fx, w.Fy, w.Fz);
        var ml = Rotate(e.T, w.Mx, w.My, w.Mz);
        // Element load = Bᵀ w, with B the interpolation of EvaluateMember (rows: u, v, w and θx, θy, θz).
        var (n, dn) = Shape(xi, e.L);
        var le = new double[12];
        for (var i = 0; i < 12; i++)
            le[i] = n[0, i] * fl[0] + n[1, i] * fl[1] + n[2, i] * fl[2] + dn[0, i] * ml[0] + dn[1, i] * ml[1] + dn[2, i] * ml[2];
        Scatter(f, e.A, e.B, FrameKernel.MultiplyTransposeVec(e.T, le));
    }

    /// <summary>
    /// Element interpolation at ξ: rows of <c>n</c> give local u, v, w; rows of <c>dn</c> give θx, θy (= −w′), θz (= v′),
    /// each as a row over the 12 local end DOFs. Linear axial and torsion, cubic Hermite bending.
    /// </summary>
    static (double[,] N, double[,] DN) Shape(double xi, double L)
    {
        double x2 = xi * xi, x3 = x2 * xi;
        double h1 = 1 - 3 * x2 + 2 * x3, h2 = xi - 2 * x2 + x3, h3 = 3 * x2 - 2 * x3, h4 = -x2 + x3;
        double d1 = (-6 * xi + 6 * x2) / L, d2 = 1 - 4 * xi + 3 * x2, d3 = (6 * xi - 6 * x2) / L, d4 = -2 * xi + 3 * x2;
        var n = new double[3, 12];
        var dn = new double[3, 12];
        n[0, 0] = 1 - xi; n[0, 6] = xi;
        n[1, 1] = h1; n[1, 5] = L * h2; n[1, 7] = h3; n[1, 11] = L * h4;
        n[2, 2] = h1; n[2, 4] = -L * h2; n[2, 8] = h3; n[2, 10] = -L * h4;
        dn[0, 3] = 1 - xi; dn[0, 9] = xi;
        dn[1, 2] = -d1; dn[1, 4] = d2; dn[1, 8] = -d3; dn[1, 10] = d4;
        dn[2, 1] = d1; dn[2, 5] = d2; dn[2, 7] = d3; dn[2, 11] = d4;
        return (n, dn);
    }

    FrameSolution SolveLoad(double[] f)
    {
        var ff = new double[freeCount];
        for (var d = 0; d < f.Length; d++) if (map[d] >= 0) ff[map[d]] = f[d];
        var uf = FrameKernel.Solve(factor!, ff);
        var u = new double[f.Length];
        for (var d = 0; d < f.Length; d++) if (map[d] >= 0) u[d] = uf[map[d]];

        // r = K u − f over the full DOF set: reactions on fixed DOFs, residual on free DOFs.
        var r = new double[f.Length];
        foreach (var e in elements)
        {
            var ue = new double[12];
            for (var d = 0; d < 6; d++) { ue[d] = u[e.A * 6 + d]; ue[6 + d] = u[e.B * 6 + d]; }
            Scatter(r, e.A, e.B, FrameKernel.MultiplyVec(e.Kg, ue));
        }
        double res = 0, fn = 0;
        for (var d = 0; d < f.Length; d++)
        {
            r[d] -= f[d];
            if (map[d] >= 0) { res += r[d] * r[d]; fn += f[d] * f[d]; }
        }
        var reactions = new Dictionary<string, double[]>(StringComparer.Ordinal);
        foreach (var sup in Model.Supports)
        {
            var i = NodeIndex(sup.NodeId);
            var rv = reactions.TryGetValue(sup.NodeId, out var have) ? have : reactions[sup.NodeId] = new double[6];
            for (var d = 0; d < 6; d++) if (map[i * 6 + d] < 0) rv[d] = r[i * 6 + d];
        }
        return new FrameSolution(this, u, reactions, fn > 0 ? Math.Sqrt(res / fn) : 0);
    }

    string DescribeDof(int d)
    {
        var node = d / 6;
        var name = node < Model.Nodes.Count ? $"node '{Model.Nodes[node].Id}'" : "a member interior node";
        return $"{name} {new[] { "ux", "uy", "uz", "rx", "ry", "rz" }[d % 6]}";
    }

    static void Scatter(double[] f, int a, int b, double[] fe)
    {
        for (var d = 0; d < 6; d++) { f[a * 6 + d] += fe[d]; f[b * 6 + d] += fe[6 + d]; }
    }

    static double[] Rotate(double[,] T, double x, double y, double z) =>
        new[] { T[0, 0] * x + T[0, 1] * y + T[0, 2] * z, T[1, 0] * x + T[1, 1] * y + T[1, 2] * z, T[2, 0] * x + T[2, 1] * y + T[2, 2] * z };

    static double[] RotateBack(double[,] T, double x, double y, double z) =>
        new[] { T[0, 0] * x + T[1, 0] * y + T[2, 0] * z, T[0, 1] * x + T[1, 1] * y + T[2, 1] * z, T[0, 2] * x + T[1, 2] * y + T[2, 2] * z };
}
