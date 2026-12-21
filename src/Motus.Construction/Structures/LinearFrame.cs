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
/// <param name="AreaM2">Optional area (m²) for the axial stress term; 0 = no axial term.</param>
/// <param name="Wy">Optional elastic section modulus about local y (m³); 0 = no term.</param>
/// <param name="Wz">Optional elastic section modulus about local z (m³); 0 = no term.</param>
public sealed record FrameSection(double EA, double EIy, double EIz, double GJ, double MassPerMetre,
    double AreaM2 = 0, double Wy = 0, double Wz = 0)
{
    /// <summary>Circular hollow tube (isotropic idealisation): A, I, J = 2I and W = I / r from the radii.</summary>
    public static FrameSection Tube(double youngPa, double shearPa, double densityKgM3, double outerRadiusM, double wallM)
    {
        if (!(outerRadiusM > 0) || !(wallM > 0)) throw new ArgumentOutOfRangeException(nameof(outerRadiusM), "radius and wall must be positive");
        var ri = Math.Max(0, outerRadiusM - wallM);
        var a = Math.PI * (outerRadiusM * outerRadiusM - ri * ri);
        var i = Math.PI / 4 * (Math.Pow(outerRadiusM, 4) - Math.Pow(ri, 4));
        return new FrameSection(youngPa * a, youngPa * i, youngPa * i, shearPa * 2 * i, densityKgM3 * a, a, i / outerRadiusM, i / outerRadiusM) { Circular = true };
    }

    /// <summary>True when at least one stress term (A, Wy or Wz) is set.</summary>
    public bool Circular { get; init; }
    public bool HasCompleteStressData => AreaM2 > 0 && Wy > 0 && Wz > 0;
    public bool HasStressData => AreaM2 > 0 || Wy > 0 || Wz > 0;

    internal void Validate(string member)
    {
        foreach (var (v, n) in new[] { (EA, nameof(EA)), (EIy, nameof(EIy)), (EIz, nameof(EIz)), (GJ, nameof(GJ)) })
            if (!(v > 0) || !double.IsFinite(v)) throw new ArgumentOutOfRangeException(n, $"member '{member}': {n} must be positive and finite");
        foreach (var (v, n) in new[] { (MassPerMetre, nameof(MassPerMetre)), (AreaM2, nameof(AreaM2)), (Wy, nameof(Wy)), (Wz, nameof(Wz)) })
            if (!(v >= 0) || !double.IsFinite(v)) throw new ArgumentOutOfRangeException(n, $"member '{member}': {n} must be non-negative and finite");
    }
}

/// <summary>
/// Connection of a member end to its node, per DOF in the member local axes (x along the member):
/// <see cref="double.PositiveInfinity"/> = rigid, 0 = released, a finite value = spring (N/m or N·m/rad).
/// </summary>
public sealed record FrameEndConnection(
    double Ux = double.PositiveInfinity, double Uy = double.PositiveInfinity, double Uz = double.PositiveInfinity,
    double Rx = double.PositiveInfinity, double Ry = double.PositiveInfinity, double Rz = double.PositiveInfinity)
{
    /// <summary>All six DOFs rigid (the same as no connection).</summary>
    public static FrameEndConnection Rigid { get; } = new();
    /// <summary>Bending moments released (Ry = Rz = 0). Translations and torsion stay rigid.</summary>
    public static FrameEndConnection Pinned { get; } = new(Ry: 0, Rz: 0);
    /// <summary>Rotational springs on both bending axes (N·m/rad).</summary>
    public static FrameEndConnection BendingSprings(double kRy, double kRz) => new(Ry: kRy, Rz: kRz);

    internal double this[int d] => d switch { 0 => Ux, 1 => Uy, 2 => Uz, 3 => Rx, 4 => Ry, _ => Rz };

    internal void Validate(string member)
    {
        for (var d = 0; d < 6; d++)
            if (!(this[d] >= 0)) throw new ArgumentOutOfRangeException(nameof(FrameMember), $"member '{member}': connection stiffness must be 0, positive or +infinity");
    }
}

/// <summary>
/// Straight member from <paramref name="NodeA"/> to <paramref name="NodeB"/>. A null end connection is rigid.
/// </summary>
public sealed record FrameMember(string Id, string NodeA, string NodeB, FrameSection Section,
    FrameEndConnection? EndA = null, FrameEndConnection? EndB = null)
{
    /// <summary>Physical length between rigid massless end offsets (m). Null spans both nodes.</summary>
    public double? PhysicalLengthM { get; init; }
    /// <summary>Right-hand rotation of both transverse principal axes about local +x, radians.</summary>
    public double RollRad { get; init; }
}

/// <summary>
/// Support: the <paramref name="Fixed"/> DOFs of the node are held at zero. <paramref name="Springs"/> (optional, six values
/// in global axes: N/m for ux..uz, N·m/rad for rx..rz) adds a grounded spring on each DOF that is not fixed.
/// </summary>
public sealed record FrameSupport(string NodeId, FrameDofs Fixed = FrameDofs.All, double[]? Springs = null);

/// <summary>
/// Reference (undeformed) frame model. Gravity is a vector in the model axes (m/s²), for example (0, 0, −9.81) for Z-up.
/// Each member is split into <see cref="ElementsPerMember"/> elements.
/// </summary>
public sealed record FrameModel(
    IReadOnlyList<FrameNode> Nodes,
    IReadOnlyList<FrameMember> Members,
    IReadOnlyList<FrameSupport> Supports,
    (double X, double Y, double Z) Gravity,
    int ElementsPerMember = 8)
{
    public MatrixStorage Storage { get; init; }
}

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


/// <summary>Section forces of a member at its two ends, in the member local axes (force on the member from the node).</summary>
/// <param name="EndA">Fx, Fy, Fz (N), Mx, My, Mz (N·m) at NodeA.</param>
/// <param name="EndB">The same at NodeB.</param>
public sealed record MemberEndForces(double[] EndA, double[] EndB);

/// <summary>
/// Displacement field of one load case on a <see cref="PreparedFrame"/>. The reference model does not change.
/// Inside an element the field is exact for Euler–Bernoulli beams: end interpolation plus the clamped response to the
/// loads inside that element.
/// </summary>
public sealed class FrameSolution
{
    readonly PreparedFrame frame;
    internal readonly double[] U;
    /// <summary>Per element: element-side end displacements, local axes (12).</summary>
    internal readonly double[][] Ue;
    /// <summary>Per element: end forces on the element, local axes (12).</summary>
    internal readonly double[][] EndF;
    /// <summary>Per element: point loads inside the element (ξ, local force, local moment), or null.</summary>
    internal readonly List<(double Xi, double[] F, double[] M)>?[] Points;
    /// <summary>Per element: uniform load (local, N/m), or null.</summary>
    internal readonly double[]?[] Q;

    internal FrameSolution(PreparedFrame frame, double[] u, Dictionary<string, double[]> reactions, double residual,
        double[][] ue, double[][] endF, List<(double Xi, double[] F, double[] M)>?[] points, double[]?[] q)
    {
        this.frame = frame;
        U = u;
        Ue = ue;
        EndF = endF;
        Points = points;
        Q = q;
        Reactions = reactions;
        RelativeResidual = residual;
        for (var i = 0; i < u.Length / 6; i++)
        {
            MaxNodeTranslationM = Math.Max(MaxNodeTranslationM, Norm(u[i * 6], u[i * 6 + 1], u[i * 6 + 2]));
            MaxNodeRotationRad = Math.Max(MaxNodeRotationRad, Norm(u[i * 6 + 3], u[i * 6 + 4], u[i * 6 + 5]));
        }
        driftCache = new(() => frame.SecondOrderDrift(this));
        fieldBounds = new(() => frame.FieldBounds(this));
        (MaxStressPa, MaxStressMember) = frame.MaxStress(this);
    }

    /// <summary>Largest node translation (m) over all element nodes.</summary>
    public double MaxNodeTranslationM { get; }
    /// <summary>Largest node rotation (rad) over all element nodes.</summary>
    public double MaxNodeRotationRad { get; }

    readonly Lazy<(double Translation, double Rotation)> fieldBounds;
    readonly Lazy<(double TranslationM, double RotationRad)?> driftCache;
    internal (double TranslationM, double RotationRad)? SecondOrder => driftCache.Value;
    internal (double TranslationM, double RotationRad) GoverningDrift(bool enabled)
    {
        if (!enabled) return (MaxTranslationM, MaxRotationRad);
        return SecondOrder is { } d
            ? (Math.Max(d.TranslationM, MaxTranslationM), Math.Max(d.RotationRad, MaxRotationRad))
            : (double.PositiveInfinity, double.PositiveInfinity);
    }

    /// <summary>Upper bound on translation (m) over nodes and member interiors.</summary>
    public double MaxTranslationM => fieldBounds.Value.Translation;
    /// <summary>Upper bound on rotation (rad) over nodes and member interiors.</summary>
    public double MaxRotationRad => fieldBounds.Value.Rotation;
    /// <summary>Support reactions by node id: Fx, Fy, Fz (N), Mx, My, Mz (N·m) in global axes, on fixed and spring DOFs; 0 on free DOFs.</summary>
    public IReadOnlyDictionary<string, double[]> Reactions { get; }
    /// <summary>|K u − f| / |f| on the free DOFs (0 when there is no load).</summary>
    public double RelativeResidual { get; }
    /// <summary>
    /// Upper bound on peak axial plus bending stress (Pa). Tubes use resultant bending.
    /// NaN if any member lacks area or either section modulus.
    /// </summary>
    public double MaxStressPa { get; }
    /// <summary>Conservative circular-section transverse plus torsional shear screen (Pa).</summary>
    public double MaxShearPa => frame.ShearBound(this);
    /// <summary>Member with <see cref="MaxStressPa"/>, or null.</summary>
    public string? MaxStressMember { get; }

    /// <summary>Translation (m) and rotation (rad) of a model node.</summary>
    public (double X, double Y, double Z, double Rx, double Ry, double Rz) Node(string nodeId)
    {
        var i = frame.NodeIndex(nodeId) * 6;
        return (U[i], U[i + 1], U[i + 2], U[i + 3], U[i + 4], U[i + 5]);
    }

    /// <summary>End forces of <paramref name="memberId"/> (member local axes, force on the member).</summary>
    public MemberEndForces EndForces(string memberId)
    {
        var (first, last) = frame.MemberElements(memberId);
        return new MemberEndForces(EndF[first][..6], EndF[last][6..]);
    }

    internal PreparedFrame Frame => frame;

    internal static double Norm(double x, double y, double z) => Math.Sqrt(x * x + y * y + z * z);
}

/// <summary>
/// Linear elastic 3D Euler–Bernoulli frame, prepared once: DOF map, element matrices, Cholesky factor and the
/// self-weight solution. <see cref="Solve"/> reuses the factor for every new load case, so a new robot state does not
/// rebuild the stiffness. Self-weight uses consistent equivalent nodal loads. A <see cref="MemberWrench"/> is mapped to
/// the element nodes by the transpose of the element interpolation (energy-consistent). Member end connections
/// (releases and springs) are statically condensed into the end elements. Support springs add to the diagonal.
/// Small displacements and rotations, no shear deformation, no buckling.
/// </summary>
public sealed partial class PreparedFrame
{
    sealed class Elem
    {
        public int A, B, Member;
        public (double X, double Y, double Z) Start, End;
        public double L, EA, EIy, EIz, GJ;
        public FrameSection Section = null!;
        public double[,] T = null!;      // 12×12 rotation, global → local
        public double[,] Kl = null!;     // element-side local stiffness
        public double[,] Kc = null!;     // node-side local stiffness (condensed)
        public double[,] Kg = null!;     // node-side global stiffness
        public double[]? SelfQ;          // local uniform self-weight load
        public double[]? SelfFe;         // element-side equivalent self-weight load
        public int[]? Idx;               // element-side DOF → augmented index (null = rigid ends)
        public double[,]? AiiInv, Ain, P; // condensation data, P = A_ni A_ii⁻¹
    }

    readonly Dictionary<string, int> nodeIndex = new(StringComparer.Ordinal);
    readonly Dictionary<string, int> memberIndex = new(StringComparer.Ordinal);
    readonly List<(double X, double Y, double Z)> pos = new();
    readonly List<Elem> elements = new();
    readonly int[] map;
    readonly int freeCount;
    readonly StiffnessFactor? factor;
    readonly double[] springs;
    readonly bool[] reportDof;
    readonly int ne;
    readonly string[] nodeKeys;
    /// <summary>Locked-in state that replaces self-weight (a stage of a <see cref="StagedFrame"/>), or null.</summary>
    readonly FrameSolution? lockedIn;

    PreparedFrame(FrameModel model)
    {
        ArgumentNullException.ThrowIfNull(model);
        Model = model;
        ne = model.ElementsPerMember;
        if (ne is < 1 or > 256) throw new ArgumentOutOfRangeException(nameof(model), "ElementsPerMember must be 1..256");
        var (gx, gy, gz) = model.Gravity;
        if (!double.IsFinite(gx) || !double.IsFinite(gy) || !double.IsFinite(gz)) throw new ArgumentOutOfRangeException(nameof(model), "gravity must be finite");

        var keys = new List<string>();
        foreach (var n in model.Nodes)
        {
            keys.Add(n.Id);
            if (!double.IsFinite(n.X) || !double.IsFinite(n.Y) || !double.IsFinite(n.Z)) throw new ArgumentOutOfRangeException(nameof(model), $"node '{n.Id}' is not finite");
            if (!nodeIndex.TryAdd(n.Id, pos.Count)) throw new ArgumentException($"duplicate node '{n.Id}'", nameof(model));
            pos.Add((n.X, n.Y, n.Z));
        }
        for (var mi = 0; mi < model.Members.Count; mi++)
        {
            var m = model.Members[mi];
            if (!memberIndex.TryAdd(m.Id, elements.Count)) throw new ArgumentException($"duplicate member '{m.Id}'", nameof(model));
            m.Section.Validate(m.Id);
            m.EndA?.Validate(m.Id);
            m.EndB?.Validate(m.Id);
            int a = NodeIndex(m.NodeA), b = NodeIndex(m.NodeB);
            var span = FrameSolution.Norm(pos[b].X - pos[a].X, pos[b].Y - pos[a].Y, pos[b].Z - pos[a].Z);
            StructuralInputs.Limit(m.PhysicalLengthM, nameof(m.PhysicalLengthM), true);
            var length = m.PhysicalLengthM ?? span;
            if (!(span > 1e-9) || length > span + 1e-9)
                throw new ArgumentException($"member '{m.Id}': invalid span or physical length exceeds node spacing");
            var arm = Math.Max(0, (span - length) / 2);
            (double X, double Y, double Z) Point(int k)
            {
                if (arm == 0 && k == 0) return pos[a];
                if (arm == 0 && k == ne) return pos[b];
                var t = arm == 0 ? (double)k / ne : (arm + length * k / ne) / span;
                return (pos[a].X + t * (pos[b].X - pos[a].X), pos[a].Y + t * (pos[b].Y - pos[a].Y), pos[a].Z + t * (pos[b].Z - pos[a].Z));
            }
            var chain = new List<int> { a };
            for (var k = 1; k < ne; k++)
            {
                pos.Add(Point(k));
                chain.Add(pos.Count - 1);
                keys.Add($"{m.Id}#{k}");
            }
            chain.Add(b);
            var s = m.Section;
            for (var k = 0; k < ne; k++)
            {
                var (kl, T, L) = FrameKernel.Element(Point(k), Point(k + 1), s.EA, s.EIy, s.EIz, s.GJ, m.RollRad);
                // Local displacement of a rigid end offset is u + rotation cross (offset,0,0).
                // T-transpose transfers the corresponding force and moment back to the joint.
                if (arm > 0)
                    for (var j = 0; j < 3; j++)
                    {
                        if (k == 0) { T[1, 3+j] += arm * T[5, 3+j]; T[2, 3+j] -= arm * T[4, 3+j]; }
                        if (k == ne - 1) { T[7, 9+j] -= arm * T[11, 9+j]; T[8, 9+j] += arm * T[10, 9+j]; }
                    }
                var e = new Elem { Start = Point(k), End = Point(k+1), A = chain[k], B = chain[k + 1], Member = mi, L = L, EA = s.EA, EIy = s.EIy, EIz = s.EIz, GJ = s.GJ, Section = s, T = T, Kl = kl };
                Condense(e, k == 0 ? m.EndA : null, k == ne - 1 ? m.EndB : null, m.Id);
                e.Kg = FrameKernel.Multiply(FrameKernel.Transpose(T), FrameKernel.Multiply(e.Kc, T));
                if (s.MassPerMetre > 0)
                {
                    var ql = Rotate(T, s.MassPerMetre * gx, s.MassPerMetre * gy, s.MassPerMetre * gz);
                    double h = L / 2, m12 = L * L / 12;
                    var fl = new double[12];
                    fl[0] = fl[6] = ql[0] * h;
                    fl[1] = fl[7] = ql[1] * h; fl[5] = ql[1] * m12; fl[11] = -ql[1] * m12;
                    fl[2] = fl[8] = ql[2] * h; fl[4] = -ql[2] * m12; fl[10] = ql[2] * m12;
                    e.SelfQ = ql;
                    e.SelfFe = fl;
                }
                elements.Add(e);
            }
        }

        nodeKeys = keys.ToArray();
        var n6 = pos.Count * 6;
        var fixedDof = new bool[n6];
        springs = new double[n6];
        reportDof = new bool[n6];
        foreach (var sup in model.Supports)
        {
            var i = NodeIndex(sup.NodeId);
            if (sup.Springs is { } sp && (sp.Length != 6 || sp.Any(v => !(v >= 0) || !double.IsFinite(v))))
                throw new ArgumentException($"support '{sup.NodeId}': springs must be six non-negative finite values", nameof(model));
            for (var d = 0; d < 6; d++)
            {
                if (((int)sup.Fixed & (1 << d)) != 0) { fixedDof[i * 6 + d] = true; reportDof[i * 6 + d] = true; }
                else if (sup.Springs is { } k && k[d] > 0) { springs[i * 6 + d] += k[d]; reportDof[i * 6 + d] = true; }
            }
        }
        map = new int[n6];
        for (var d = 0; d < n6; d++) map[d] = fixedDof[d] ? -1 : freeCount++;

        var K = new StiffnessFactor(freeCount, model.Storage);
        foreach (var e in elements)
            for (var r = 0; r < 12; r++)
            {
                var gr = map[(r < 6 ? e.A : e.B) * 6 + r % 6];
                if (gr < 0) continue;
                for (var c = 0; c < 12; c++)
                {
                    var gc = map[(c < 6 ? e.A : e.B) * 6 + c % 6];
                    if (gc >= 0) K.Add(gr, gc, e.Kg[r, c]);
                }
            }
        for (var d = 0; d < n6; d++) if (map[d] >= 0) K.Add(map[d], map[d], springs[d]);
        // Pivot check against each DOF's own diagonal term, so translation and rotation units do not mix.
        var bad = K.Factorise(out var minRatio);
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
        SelfWeight = SolveCore(Array.Empty<MemberWrench>(), _ => true);
    }

    /// <summary>The same prepared structure with <paramref name="state"/> as its locked-in state (shares the factor).</summary>
    PreparedFrame(PreparedFrame src, FrameSolution state)
    {
        nodeIndex = src.nodeIndex; memberIndex = src.memberIndex; pos = src.pos; elements = src.elements; map = src.map;
        freeCount = src.freeCount; factor = src.factor; springs = src.springs; reportDof = src.reportDof; ne = src.ne;
        nodeKeys = src.nodeKeys; Model = src.Model; Status = src.Status; Note = src.Note; MinPivotRatio = src.MinPivotRatio;
        lockedIn = state.Frame == src ? new FrameSolution(this, state.U, new(state.Reactions), state.RelativeResidual, state.Ue, state.EndF, state.Points, state.Q)
            : throw new ArgumentException("state belongs to another frame", nameof(state));
        SelfWeight = lockedIn;
    }

    /// <summary>
    /// A view of this frame whose "self-weight" state is <paramref name="state"/> (a solution of this frame).
    /// <see cref="Solve"/> with self-weight then adds the new loads to that state. The factor is shared.
    /// </summary>
    internal PreparedFrame WithLockedIn(FrameSolution state) => new(this, state);

    /// <summary>Identity of the stiffness factor. Locked-in views of one frame share it.</summary>
    internal object FactorKey => (object?)factor ?? this;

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
    public FrameSolution Solve(IReadOnlyList<MemberWrench> loads, bool includeSelfWeight = true) =>
        includeSelfWeight && lockedIn is not null ? Sum(lockedIn, SolveCore(loads, _ => false))
        : SolveCore(loads, includeSelfWeight ? _ => true : _ => false);

    /// <summary>Element-wise sum of two solutions of this frame (linear superposition).</summary>
    internal FrameSolution Sum(FrameSolution a, FrameSolution b)
    {
        var n = elements.Count;
        var u = new double[a.U.Length];
        for (var i = 0; i < u.Length; i++) u[i] = a.U[i] + b.U[i];
        var ue = new double[n][]; var ef = new double[n][];
        var pts = new List<(double Xi, double[] F, double[] M)>?[n]; var q = new double[]?[n];
        for (var e = 0; e < n; e++)
        {
            ue[e] = new double[12]; ef[e] = new double[12];
            for (var i = 0; i < 12; i++) { ue[e][i] = a.Ue[e][i] + b.Ue[e][i]; ef[e][i] = a.EndF[e][i] + b.EndF[e][i]; }
            if (a.Points[e] is not null || b.Points[e] is not null) pts[e] = (a.Points[e] ?? new()).Concat(b.Points[e] ?? new()).ToList();
            if (a.Q[e] is not null || b.Q[e] is not null)
                q[e] = Enumerable.Range(0, 3).Select(i => (a.Q[e]?[i] ?? 0) + (b.Q[e]?[i] ?? 0)).ToArray();
        }
        var r = new Dictionary<string, double[]>(StringComparer.Ordinal);
        foreach (var src in new[] { a.Reactions, b.Reactions })
            foreach (var (k, v) in src)
            {
                var t = r.TryGetValue(k, out var have) ? have : r[k] = new double[6];
                for (var d = 0; d < 6; d++) t[d] += v[d];
            }
        return new FrameSolution(this, u, r, Math.Max(a.RelativeResidual, b.RelativeResidual), ue, ef, pts, q);
    }

    /// <summary>
    /// <paramref name="s"/> (a solution of another frame on the same model nodes, for example an earlier stage) put onto
    /// this frame by node and element keys. New members inherit joint geometry without inheriting strain.
    /// </summary>
    internal FrameSolution MapFrom(FrameSolution s, IReadOnlySet<string>? released = null)
    {
        var src = s.Frame;
        if (src.ne != ne) throw new ArgumentException("frames must use the same ElementsPerMember");
        var srcNode = new Dictionary<string, int>(StringComparer.Ordinal);
        for (var i = 0; i < src.nodeKeys.Length; i++) srcNode[src.nodeKeys[i]] = i;
        var u = new double[pos.Count * 6];
        for (var i = 0; i < nodeKeys.Length; i++)
            if (srcNode.TryGetValue(nodeKeys[i], out var j))
                for (var d = 0; d < 6; d++) u[i * 6 + d] = s.U[j * 6 + d];
        var n = elements.Count;
        var ue = new double[n][]; var ef = new double[n][];
        var pts = new List<(double Xi, double[] F, double[] M)>?[n]; var q = new double[]?[n];
        for (var e = 0; e < n; e++) { ue[e] = new double[12]; ef[e] = new double[12]; }
        foreach (var (id, first) in memberIndex)
        {
            if (!src.memberIndex.TryGetValue(id, out var sf))
            {
                // Install on the displaced joints. Interpolate the reference offset with the same
                // Hermite field at any mesh density. End forces stay zero until a new load acts.
                var start = elements[first];
                var end = elements[first + ne - 1];
                var joint = new double[12];
                Array.Copy(u, start.A * 6, joint, 0, 6);
                Array.Copy(u, end.B * 6, joint, 6, 6);
                var local = FrameKernel.MultiplyVec(start.T, joint);
                Array.Copy(FrameKernel.MultiplyVec(end.T, joint), 6, local, 6, 6);
                for (var k = 1; k < ne; k++)
                {
                    var (shape, slope) = Shape((double)k / ne, start.L * ne);
                    var t = FrameKernel.MultiplyVec(shape, local);
                    var r0 = FrameKernel.MultiplyVec(slope, local);
                    var offset = elements[first + k].A * 6;
                    RotateBack(start.T, t[0], t[1], t[2]).CopyTo(u, offset);
                    RotateBack(start.T, r0[0], r0[1], r0[2]).CopyTo(u, offset + 3);
                }
                for (var k = 0; k < ne; k++)
                {
                    var el = elements[first + k];
                    Array.Copy(u, el.A * 6, joint, 0, 6);
                    Array.Copy(u, el.B * 6, joint, 6, 6);
                    ue[first + k] = FrameKernel.MultiplyVec(el.T, joint);
                }
                continue;
            }
            for (var k = 0; k < ne; k++)
            {
                ue[first + k] = (double[])s.Ue[sf + k].Clone();
                ef[first + k] = (double[])s.EndF[sf + k].Clone();
                pts[first + k] = s.Points[sf + k]?.ToList();
                q[first + k] = s.Q[sf + k];
            }
        }
        var r = new Dictionary<string, double[]>(StringComparer.Ordinal);
        foreach (var (k, v) in s.Reactions) if (nodeIndex.ContainsKey(k) && released?.Contains(k) != true) r[k] = (double[])v.Clone();
        foreach (var sup in Model.Supports) if (!r.ContainsKey(sup.NodeId)) r[sup.NodeId] = new double[6];
        return new FrameSolution(this, u, r, s.RelativeResidual, ue, ef, pts, q);
    }

    /// <summary>Solve with the self-weight of only the members in <paramref name="selfWeightMembers"/>.</summary>
    internal FrameSolution Solve(IReadOnlyList<MemberWrench> loads, IReadOnlySet<string> selfWeightMembers) =>
        SolveCore(loads, mi => selfWeightMembers.Contains(Model.Members[mi].Id));

    /// <summary>Reference and deformed point and frame on <paramref name="memberId"/> at parameter <paramref name="t"/> (0..1).</summary>
    public MemberPoint EvaluateMember(FrameSolution solution, string memberId, double t)
    {
        ArgumentNullException.ThrowIfNull(solution);
        var (ei, xi) = Locate(memberId, t);
        var e = elements[ei];
        var l = LocalField(solution, ei, xi);
        var dg = RotateBack(e.T, l[0], l[1], l[2]);
        var rg = RotateBack(e.T, l[3], l[4], l[5]);
        var p = e.Start; var q = e.End;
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

    /// <summary>Local u, v, w, θx, θy, θz at ξ of element <paramref name="ei"/>: end interpolation plus clamped in-element response.</summary>
    double[] LocalField(FrameSolution s, int ei, double xi)
    {
        var e = elements[ei];
        var ul = s.Ue[ei];
        var (n, dn) = Shape(xi, e.L);
        var o = new double[6];
        for (var i = 0; i < 12; i++)
        {
            o[0] += n[0, i] * ul[i]; o[1] += n[1, i] * ul[i]; o[2] += n[2, i] * ul[i];
            o[3] += dn[0, i] * ul[i]; o[4] += dn[1, i] * ul[i]; o[5] += dn[2, i] * ul[i];
        }
        var x = xi * e.L;
        if (s.Points[ei] is { } pts)
            foreach (var (pxi, f, m) in pts) ClampedPoint(e, pxi * e.L, f, m, x, o);
        if (s.Q[ei] is { } q) ClampedUniform(e, q, x, o);
        return o;
    }

    /// <summary>Clamped–clamped response at x to a point force f and moment m (local) at a: exact for two Hermite segments.</summary>
    static void ClampedPoint(Elem e, double a, double[] f, double[] m, double x, double[] o)
    {
        double L = e.L, b = L - a;
        if (a <= 1e-12 * L || b <= 1e-12 * L) return;
        double ua = f[0] / (e.EA / a + e.EA / b), ta = m[0] / (e.GJ / a + e.GJ / b);
        o[0] += x <= a ? ua * x / a : ua * (L - x) / b;
        o[3] += x <= a ? ta * x / a : ta * (L - x) / b;
        var (v, sv) = Bend(e.EIz, a, b, f[1], m[2], x);
        o[1] += v; o[5] += sv;
        // w plane: the slope is w′ = −θy, so the load conjugate to w′ is −my.
        var (w, sw) = Bend(e.EIy, a, b, f[2], -m[1], x);
        o[2] += w; o[4] -= sw;
    }

    static (double V, double S) Bend(double ei, double a, double b, double p, double m, double x)
    {
        double k11 = 12 * ei / (a * a * a) + 12 * ei / (b * b * b);
        double k12 = -6 * ei / (a * a) + 6 * ei / (b * b);
        double k22 = 4 * ei / a + 4 * ei / b;
        var det = k11 * k22 - k12 * k12;
        double v = (p * k22 - m * k12) / det, t = (k11 * m - k12 * p) / det;
        if (x <= a)
        {
            var z = x / a;
            double h3 = 3 * z * z - 2 * z * z * z, h4 = -z * z + z * z * z, d3 = (6 * z - 6 * z * z) / a, d4 = -2 * z + 3 * z * z;
            return (h3 * v + a * h4 * t, d3 * v + d4 * t);
        }
        else
        {
            var z = (x - a) / b;
            double h1 = 1 - 3 * z * z + 2 * z * z * z, h2 = z - 2 * z * z + z * z * z, d1 = (-6 * z + 6 * z * z) / b, d2 = 1 - 4 * z + 3 * z * z;
            return (h1 * v + b * h2 * t, d1 * v + d2 * t);
        }
    }

    static void ClampedUniform(Elem e, double[] q, double x, double[] o)
    {
        var L = e.L;
        double c2 = x * x * (L - x) * (L - x) / 24, c1 = x * (L - x) * (L - 2 * x) / 12;
        o[0] += q[0] * x * (L - x) / (2 * e.EA);
        o[1] += q[1] * c2 / e.EIz; o[5] += q[1] * c1 / e.EIz;
        o[2] += q[2] * c2 / e.EIy; o[4] -= q[2] * c1 / e.EIy;
    }

    internal int NodeIndex(string id) =>
        nodeIndex.TryGetValue(id, out var i) ? i : throw new ArgumentException($"unknown node '{id}'");

    internal (int First, int Last) MemberElements(string memberId) =>
        memberIndex.TryGetValue(memberId, out var first) ? (first, first + ne - 1) : throw new ArgumentException($"unknown member '{memberId}'");

    (int Ei, double Xi) Locate(string memberId, double t)
    {
        var (first, _) = MemberElements(memberId);
        if (!(t >= 0 && t <= 1)) throw new ArgumentOutOfRangeException(nameof(t), "member parameter must be in 0..1");
        var k = Math.Min((int)Math.Floor(t * ne), ne - 1);
        return (first + k, t * ne - k);
    }

    /// <summary>
    /// Static condensation of the end connections. Augmented DOFs: 12 node-side local DOFs, then one element-side DOF for
    /// each connection DOF that is not rigid. K_c = A_nn − A_ni A_ii⁻¹ A_in.
    /// </summary>
    static void Condense(Elem e, FrameEndConnection? endA, FrameEndConnection? endB, string memberId)
    {
        var idx = new int[12];
        var stiff = new List<double>();
        for (var j = 0; j < 12; j++)
        {
            var c = j < 6 ? endA : endB;
            var s = c?[j % 6] ?? double.PositiveInfinity;
            if (double.IsPositiveInfinity(s)) idx[j] = j;
            else { idx[j] = 12 + stiff.Count; stiff.Add(s); }
        }
        var m = stiff.Count;
        if (m == 0) { e.Kc = e.Kl; return; }
        var A = new double[12 + m, 12 + m];
        for (var r = 0; r < 12; r++) for (var c = 0; c < 12; c++) A[idx[r], idx[c]] += e.Kl[r, c];
        for (var j = 0; j < 12; j++)
        {
            if (idx[j] < 12) continue;
            var s = stiff[idx[j] - 12];
            A[j, j] += s; A[idx[j], idx[j]] += s; A[j, idx[j]] -= s; A[idx[j], j] -= s;
        }
        var aii = new double[m, m];
        var ain = new double[m, 12];
        var ani = new double[12, m];
        for (var r = 0; r < m; r++)
        {
            for (var c = 0; c < m; c++) aii[r, c] = A[12 + r, 12 + c];
            for (var c = 0; c < 12; c++) { ain[r, c] = A[12 + r, c]; ani[c, r] = A[c, 12 + r]; }
        }
        var inv = new double[m, m];
        for (var c = 0; c < m; c++)
        {
            var col = new double[m];
            col[c] = 1;
            var x = FrameKernel.SolveDense((double[,])aii.Clone(), col)
                ?? throw new ArgumentException($"member '{memberId}': the end connections leave the member unstable (for example torsion released at both ends)");
            for (var r = 0; r < m; r++) inv[r, c] = x[r];
        }
        var p = FrameKernel.Multiply(ani, inv);
        var pa = FrameKernel.Multiply(p, ain);
        var kc = new double[12, 12];
        for (var r = 0; r < 12; r++) for (var c = 0; c < 12; c++) kc[r, c] = A[r, c] - pa[r, c];
        e.Kc = kc; e.Idx = idx; e.AiiInv = inv; e.Ain = ain; e.P = p;
    }

    /// <summary>Node-side equivalent load of an element-side load vector.</summary>
    static double[] CondenseLoad(Elem e, double[] fe)
    {
        if (e.Idx is null) return fe;
        var m = e.AiiInv!.GetLength(0);
        var fa = new double[12 + m];
        for (var j = 0; j < 12; j++) fa[e.Idx[j]] += fe[j];
        var fc = new double[12];
        for (var r = 0; r < 12; r++)
        {
            var s = fa[r];
            for (var c = 0; c < m; c++) s -= e.P![r, c] * fa[12 + c];
            fc[r] = s;
        }
        return fc;
    }

    /// <summary>Element-side end displacements from node-side local displacements.</summary>
    static double[] Recover(Elem e, double[] un, double[]? fe)
    {
        if (e.Idx is null) return un;
        var m = e.AiiInv!.GetLength(0);
        var fi = new double[m];
        if (fe is not null) for (var j = 0; j < 12; j++) if (e.Idx[j] >= 12) fi[e.Idx[j] - 12] += fe[j];
        var rhs = new double[m];
        for (var r = 0; r < m; r++)
        {
            var s = fi[r];
            for (var c = 0; c < 12; c++) s -= e.Ain![r, c] * un[c];
            rhs[r] = s;
        }
        var ui = FrameKernel.MultiplyVec(e.AiiInv, rhs);
        var ue = new double[12];
        for (var j = 0; j < 12; j++) ue[j] = e.Idx[j] < 12 ? un[e.Idx[j]] : ui[e.Idx[j] - 12];
        return ue;
    }

    FrameSolution SolveCore(IReadOnlyList<MemberWrench> loads, Func<int, bool> selfWeightOf, double[]? preload = null)
    {
        ArgumentNullException.ThrowIfNull(loads);
        if (factor is null) throw new InvalidOperationException(Note);
        var count = elements.Count;
        var fe = new double[]?[count];
        var pts = new List<(double Xi, double[] F, double[] M)>?[count];
        var q = new double[]?[count];
        for (var ei = 0; ei < count; ei++)
        {
            var e = elements[ei];
            if (e.SelfFe is null || !selfWeightOf(e.Member)) continue;
            fe[ei] = (double[])e.SelfFe.Clone();
            q[ei] = e.SelfQ;
        }
        foreach (var w in loads)
        {
            foreach (var v in new[] { w.Fx, w.Fy, w.Fz, w.Mx, w.My, w.Mz })
                if (!double.IsFinite(v)) throw new ArgumentOutOfRangeException(nameof(loads), $"wrench on '{w.MemberId}' is not finite");
            var (ei, xi) = Locate(w.MemberId, w.T);
            var e = elements[ei];
            var fl = Rotate(e.T, w.Fx, w.Fy, w.Fz);
            var ml = Rotate(e.T, w.Mx, w.My, w.Mz);
            // Element load = Bᵀ w, with B the end interpolation (rows: u, v, w and θx, θy, θz).
            var (n, dn) = Shape(xi, e.L);
            var le = fe[ei] ??= new double[12];
            for (var i = 0; i < 12; i++)
                le[i] += n[0, i] * fl[0] + n[1, i] * fl[1] + n[2, i] * fl[2] + dn[0, i] * ml[0] + dn[1, i] * ml[1] + dn[2, i] * ml[2];
            (pts[ei] ??= new()).Add((xi, fl, ml));
        }

        var n6 = pos.Count * 6;
        var f = new double[n6];
        var fc = new double[]?[count];
        for (var ei = 0; ei < count; ei++)
        {
            if (fe[ei] is not { } l) continue;
            fc[ei] = CondenseLoad(elements[ei], l);
            Scatter(f, elements[ei].A, elements[ei].B, FrameKernel.MultiplyTransposeVec(elements[ei].T, fc[ei]!));
        }
        if (preload is not null)
            for (var d = 0; d < n6; d++) f[d] += preload[d];
        var ff = new double[freeCount];
        for (var d = 0; d < n6; d++) if (map[d] >= 0) ff[map[d]] = f[d];
        var uf = factor.Solve(ff);
        var u = new double[n6];
        for (var d = 0; d < n6; d++) if (map[d] >= 0) u[d] = uf[map[d]];

        // r = K_elements u − f: reactions on fixed and spring DOFs; with the spring term, the residual on free DOFs.
        var r = new double[n6];
        var ue = new double[count][];
        var endF = new double[count][];
        for (var ei = 0; ei < count; ei++)
        {
            var e = elements[ei];
            var ug = new double[12];
            for (var d = 0; d < 6; d++) { ug[d] = u[e.A * 6 + d]; ug[6 + d] = u[e.B * 6 + d]; }
            var un = FrameKernel.MultiplyVec(e.T, ug);
            var rn = FrameKernel.MultiplyVec(e.Kc, un);
            if (fc[ei] is { } c) for (var i = 0; i < 12; i++) rn[i] -= c[i];
            Scatter(r, e.A, e.B, FrameKernel.MultiplyTransposeVec(e.T, rn));
            ue[ei] = Recover(e, un, fe[ei]);
            var ef = FrameKernel.MultiplyVec(e.Kl, ue[ei]);
            if (fe[ei] is { } l) for (var i = 0; i < 12; i++) ef[i] -= l[i];
            endF[ei] = ef;
        }
        double res = 0, fn = 0;
        for (var d = 0; d < n6; d++)
        {
            if (map[d] < 0) continue;
            var rd = r[d] + springs[d] * u[d] - (preload?[d] ?? 0);
            res += rd * rd; fn += f[d] * f[d];
        }
        var reactions = new Dictionary<string, double[]>(StringComparer.Ordinal);
        foreach (var sup in Model.Supports)
        {
            var i = NodeIndex(sup.NodeId);
            var rv = reactions.TryGetValue(sup.NodeId, out var have) ? have : reactions[sup.NodeId] = new double[6];
            for (var d = 0; d < 6; d++) if (reportDof[i * 6 + d]) rv[d] = r[i * 6 + d];
        }
        return new FrameSolution(this, u, reactions, fn > 0 ? Math.Sqrt(res / fn) : 0, ue, endF, pts, q);
    }

    /// <summary>Largest |N|/A + |My|/Wy + |Mz|/Wz over element ends, mid-points and point-load positions.</summary>
    internal double ShearBound(FrameSolution s)
    {
        double peak = 0;
        for (var ei = 0; ei < elements.Count; ei++)
        {
            var e = elements[ei];
            var section = e.Section;
            if (!section.Circular || !section.HasCompleteStressData) return double.NaN;
            foreach (var (a, b) in Spans(s, ei, 0, 1))
            {
                // Resultant shear is affine and torsion constant inside this span.
                var end = s.EndF[ei];
                double y = end[1], z = end[2], torque = end[3];
                if (s.Points[ei] is { } points)
                    foreach (var (xi, force, moment) in points)
                        if (xi <= a) { y += force[1]; z += force[2]; torque += moment[0]; }
                double At(double t)
                {
                    var q = s.Q[ei];
                    var shear = double.Hypot(y + (q?[1] ?? 0) * t * e.L, z + (q?[2] ?? 0) * t * e.L);
                    // 2V/A bounds the neutral-axis beam shear of a circular annulus.
                    return 2 * shear / section.AreaM2 + Math.Abs(torque) / (2 * section.Wy);
                }
                peak = Math.Max(peak, Math.Max(At(a), At(b)));
            }
        }
        return peak;
    }

    internal (double Max, string? Member) MaxStress(FrameSolution s)
    {
        double best = double.NaN;
        string? member = null;
        for (var ei = 0; ei < elements.Count; ei++)
        {
            var e = elements[ei];
            if (!e.Section.HasCompleteStressData) return (double.NaN, Model.Members[e.Member].Id);
            foreach (var (a, b) in Spans(s, ei, 0, 1))
            {
                // N is linear and bending moments are quadratic between load jumps.
                Vector At(double t, bool after)
                {
                    var (n, y, z) = SectionForces(e, s, ei, t * e.L, after);
                    return new Vector(n / e.Section.AreaM2, y / e.Section.Wy, z / e.Section.Wz);
                }
                var left = At(a, true);
                var right = At(b, false);
                var control = 2 * At((a + b) / 2, false) - 0.5 * (left + right);
                var v = StressBound(left, control, right, e.Section.Circular, 0);
                if (double.IsNaN(best) || v > best) { best = v; member = Model.Members[e.Member].Id; }
            }
        }
        return (best, member);
    }

    // Convex stress measure on a quadratic Bezier segment. The control polygon
    // bounds the entire span, including extrema between the sampling stations.
    static double StressBound(Vector a, Vector b, Vector c, bool circular, int depth)
    {
        double Stress(Vector v) => Math.Abs(v.X) + (circular
            ? double.Hypot(v.Y, v.Z) : Math.Abs(v.Y) + Math.Abs(v.Z));
        var end = Math.Max(Stress(a), Stress(c));
        var upper = Math.Max(end, Stress(b));
        if (!double.IsFinite(upper)) throw new ArithmeticException("non-finite stress");
        if (depth >= 24 || upper <= end * (1 + 1e-10) + 1e-8) return upper;
        var l = 0.5 * (a + b);
        var r = 0.5 * (b + c);
        var mid = 0.5 * (l + r);
        return Math.Max(StressBound(a, l, mid, circular, depth + 1),
                        StressBound(mid, r, c, circular, depth + 1));
    }

    static (double N, double My, double Mz) SectionForces(Elem e, FrameSolution s, int ei, double x, bool includeAtX)
    {
        // Free body [0, x]: end force at 0, loads inside, uniform load; the section action is −(sum).
        var p = s.EndF[ei];
        double fx = p[0], fy = p[1], fz = p[2];
        double my = p[4] + x * p[2], mz = p[5] - x * p[1]; // moment of the end force about the section: r = (−x, 0, 0)
        if (s.Points[ei] is { } pts)
            foreach (var (xi, f, m) in pts)
            {
                var a = xi * e.L;
                if (a < x || (includeAtX && a <= x))
                {
                    var d = a - x;
                    fx += f[0]; fy += f[1]; fz += f[2];
                    my += m[1] - d * f[2]; mz += m[2] + d * f[1];
                }
            }
        if (s.Q[ei] is { } q)
        {
            fx += q[0] * x; fy += q[1] * x; fz += q[2] * x;
            var d = -x / 2;
            my += -d * q[2] * x; mz += d * q[1] * x;
        }
        return (-fx, -my, -mz);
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
