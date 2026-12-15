using Motus.Construction.Structures;

namespace Motus.Construction;

/// <summary>
/// Static check of a partial structure: the placed members as a linear-elastic 3D Euler–Bernoulli frame with rigid
/// connectors and fully fixed anchor nodes, loaded by self-weight (gravity along viewer −Y) and, optionally, the robot
/// clamped on one member. Answers "does the partial structure stand, and how far does it sag" so the build search can
/// drop or demote build states that would not (<see cref="BambooBuildSearch.Options.Stability"/>).
/// <para>
/// Approximate by design (it is a feasibility filter, not a structural design check): small displacements, no
/// buckling, uniform tube section, connectors treated as rigid and infinitely strong, self-weight lumped at element
/// nodes, robot weight as one vertical point load (its centre-of-mass moment is not modelled), and the robot load
/// placed at the worst interior point of the clamped member rather than at the exact clamp (at its end nodes when
/// <see cref="Settings.ElementsPerMember"/> is 1). For the general solver with the full robot wrench see
/// <see cref="Structures.PreparedFrame"/>.
/// </para>
/// </summary>
public static class BambooFrameStability
{
    const double Gravity = 9.81;
    const double Poisson = 0.3;

    public sealed record Settings
    {
        /// <summary>Young's modulus of the cane along the fibre (Pa); bamboo culm ≈ 10–20 GPa.</summary>
        public double YoungModulusPa { get; init; } = 15e9;
        /// <summary>Cane density (kg/m³); bamboo culm ≈ 600–800.</summary>
        public double DensityKgM3 { get; init; } = 700;
        /// <summary>Cane outer radius (m); default the cell's strut radius.</summary>
        public double OuterRadiusM { get; init; } = BambooIcdCell.StrutRadius;
        /// <summary>Cane wall thickness (m); at least the outer radius means a solid rod.</summary>
        public double WallM { get; init; } = 0.002;
        /// <summary>Robot weight carried by the member it clamps (kg); the URDF has no masses, so set the real value.</summary>
        public double RobotMassKg { get; init; } = 1.0;
        /// <summary>Reject a build state whose largest node displacement exceeds this (m).</summary>
        public double MaxDeflectionM { get; init; } = 0.005;
        /// <summary>Reject a build state whose largest axial + bending stress exceeds this (Pa); bamboo bending strength ≈ 100–200 MPa.</summary>
        public double MaxStressPa { get; init; } = 50e6;
        /// <summary>Ranking term: added to a candidate's rank per metre of self-weight sag (0 = filter only).</summary>
        public double RankPerMetre { get; init; } = 10;
        /// <summary>Beam elements per member.</summary>
        public int ElementsPerMember { get; init; } = 8;

        internal Settings Validate()
        {
            if (!(YoungModulusPa > 0) || !double.IsFinite(YoungModulusPa)) throw new ArgumentOutOfRangeException(nameof(YoungModulusPa));
            if (!(DensityKgM3 >= 0) || !double.IsFinite(DensityKgM3)) throw new ArgumentOutOfRangeException(nameof(DensityKgM3));
            if (!(OuterRadiusM > 0) || !double.IsFinite(OuterRadiusM)) throw new ArgumentOutOfRangeException(nameof(OuterRadiusM));
            if (!(WallM > 0) || !double.IsFinite(WallM)) throw new ArgumentOutOfRangeException(nameof(WallM));
            if (!(RobotMassKg >= 0) || !double.IsFinite(RobotMassKg)) throw new ArgumentOutOfRangeException(nameof(RobotMassKg));
            if (!(MaxDeflectionM > 0)) throw new ArgumentOutOfRangeException(nameof(MaxDeflectionM));
            if (!(MaxStressPa > 0)) throw new ArgumentOutOfRangeException(nameof(MaxStressPa));
            if (!(RankPerMetre >= 0) || !double.IsFinite(RankPerMetre)) throw new ArgumentOutOfRangeException(nameof(RankPerMetre));
            if (ElementsPerMember is < 1 or > 64) throw new ArgumentOutOfRangeException(nameof(ElementsPerMember));
            return this;
        }

        internal double Area => Math.PI * (OuterRadiusM * OuterRadiusM - Math.Pow(Math.Max(0, OuterRadiusM - WallM), 2));
        internal double I => Math.PI / 4 * (Math.Pow(OuterRadiusM, 4) - Math.Pow(Math.Max(0, OuterRadiusM - WallM), 4));
        /// <summary>Cane mass per metre (kg/m).</summary>
        public double MassPerMetre => DensityKgM3 * Area;
    }

    /// <param name="Ok">Every placed member reaches an anchor and both limits hold.</param>
    /// <param name="MaxDeflectionM">Largest node displacement (m), worst over the robot-load positions.</param>
    /// <param name="MaxStressPa">Largest |N|/A + |M|·r/I over the element ends (Pa).</param>
    /// <param name="Note">One-line summary, with the failed limit when not ok.</param>
    public sealed record Report(bool Ok, double MaxDeflectionM, double MaxStressPa, string Note);

    /// <summary>
    /// Check the frame of <paramref name="placed"/> under self-weight; with <paramref name="clampedMember"/>, also under
    /// the robot (<see cref="Settings.RobotMassKg"/> + <paramref name="payloadKg"/>) at every interior element node of
    /// that member, reporting the worst case.
    /// </summary>
    public static Report Check(BambooStructureGraph graph, IEnumerable<string> placed, Settings? settings = null,
        string? clampedMember = null, double payloadKg = 0)
    {
        ArgumentNullException.ThrowIfNull(graph);
        var s = (settings ?? new Settings()).Validate();
        var ids = placed.ToHashSet(StringComparer.Ordinal);
        var edges = graph.Edges.Where(e => ids.Contains(e.Id)).ToList();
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
        var pos = new List<(double X, double Y, double Z)>();
        var index = new Dictionary<string, int>(StringComparer.Ordinal);
        int NodeOf(string name)
        {
            if (index.TryGetValue(name, out var i)) return i;
            var n = graph.Nodes.First(x => x.Name == name);
            index[name] = pos.Count; pos.Add((n.X, n.Y, n.Z));
            return pos.Count - 1;
        }
        var ne = s.ElementsPerMember;
        var elements = new List<(int A, int B)>();
        var interior = new Dictionary<string, List<int>>(StringComparer.Ordinal);
        foreach (var e in edges)
        {
            int a = NodeOf(e.A), b = NodeOf(e.B);
            var chain = new List<int> { a };
            for (var k = 1; k < ne; k++)
            {
                var t = (double)k / ne;
                pos.Add((pos[a].X + t * (pos[b].X - pos[a].X), pos[a].Y + t * (pos[b].Y - pos[a].Y), pos[a].Z + t * (pos[b].Z - pos[a].Z)));
                chain.Add(pos.Count - 1);
            }
            chain.Add(b);
            // One element has no interior node: then use the member end nodes, so the robot load is never dropped.
            interior[e.Id] = ne > 1 ? chain.Skip(1).Take(ne - 1).ToList() : new List<int> { a, b };
            for (var k = 0; k < ne; k++) elements.Add((chain[k], chain[k + 1]));
        }

        var n6 = pos.Count * 6;
        var fixedDof = new bool[n6];
        foreach (var name in graph.Anchors)
            if (index.TryGetValue(name, out var i)) for (var d = 0; d < 6; d++) fixedDof[i * 6 + d] = true;
        var free = Enumerable.Range(0, n6).Where(d => !fixedDof[d]).ToArray();
        var map = new int[n6];
        Array.Fill(map, -1);
        for (var i = 0; i < free.Length; i++) map[free[i]] = i;

        double E = s.YoungModulusPa, G = E / (2 * (1 + Poisson)), A = s.Area, I = s.I, J = 2 * I;
        var K = new double[free.Length, free.Length];
        var selfWeight = new double[free.Length];
        var locals = new List<(double[,] K, double[,] T)>();
        foreach (var (a, b) in elements)
        {
            var (kl, T, L) = FrameKernel.Element(pos[a], pos[b], E * A, E * I, E * I, G * J);
            locals.Add((kl, T));
            var kg = FrameKernel.Multiply(FrameKernel.Transpose(T), FrameKernel.Multiply(kl, T));
            for (var r = 0; r < 12; r++)
            {
                var gr = map[(r < 6 ? a : b) * 6 + r % 6];
                if (gr < 0) continue;
                for (var c = 0; c < 12; c++)
                {
                    var gc = map[(c < 6 ? a : b) * 6 + c % 6];
                    if (gc >= 0) K[gr, gc] += kg[r, c];
                }
            }
            var half = s.MassPerMetre * L * Gravity / 2;   // lumped self-weight, −Y
            if (map[a * 6 + 1] >= 0) selfWeight[map[a * 6 + 1]] -= half;
            if (map[b * 6 + 1] >= 0) selfWeight[map[b * 6 + 1]] -= half;
        }

        var scale = 0.0;
        for (var i = 0; i < free.Length; i++) scale = Math.Max(scale, Math.Abs(K[i, i]));
        if (FrameKernel.Cholesky(K, (_, _) => 1e-12 * scale, out _) >= 0)
            return new Report(false, double.PositiveInfinity, double.PositiveInfinity, "mechanism (singular stiffness)");

        var cases = new List<double[]> { selfWeight };
        if (clampedMember is not null && interior.TryGetValue(clampedMember, out var spots))
        {
            var w = (s.RobotMassKg + Math.Max(0, payloadKg)) * Gravity;
            foreach (var node in spots)
            {
                var f = (double[])selfWeight.Clone();
                if (map[node * 6 + 1] >= 0) f[map[node * 6 + 1]] -= w;
                cases.Add(f);
            }
        }

        double maxD = 0, maxS = 0;
        var ro = s.OuterRadiusM;
        foreach (var f in cases)
        {
            var uf = FrameKernel.Solve(K, f);
            var u = new double[n6];
            for (var i = 0; i < free.Length; i++) u[free[i]] = uf[i];
            for (var i = 0; i < pos.Count; i++)
                maxD = Math.Max(maxD, Math.Sqrt(u[i * 6] * u[i * 6] + u[i * 6 + 1] * u[i * 6 + 1] + u[i * 6 + 2] * u[i * 6 + 2]));
            for (var k = 0; k < elements.Count; k++)
            {
                var (a, b) = elements[k];
                var ue = new double[12];
                for (var d = 0; d < 6; d++) { ue[d] = u[a * 6 + d]; ue[6 + d] = u[b * 6 + d]; }
                var fl = FrameKernel.MultiplyVec(locals[k].K, FrameKernel.MultiplyVec(locals[k].T, ue));
                for (var end = 0; end < 2; end++)
                {
                    var o = end * 6;
                    var stress = Math.Abs(fl[o]) / A + Math.Sqrt(fl[o + 4] * fl[o + 4] + fl[o + 5] * fl[o + 5]) * ro / I;
                    maxS = Math.Max(maxS, stress);
                }
            }
        }
        var ok = maxD <= s.MaxDeflectionM && maxS <= s.MaxStressPa;
        var note = $"sag {maxD * 1000:F2} mm, stress {maxS / 1e6:F1} MPa" + (clampedMember is null ? "" : $" (robot on {clampedMember})");
        if (!ok) note += maxD > s.MaxDeflectionM ? $" — sag over {s.MaxDeflectionM * 1000:F1} mm" : $" — stress over {s.MaxStressPa / 1e6:F0} MPa";
        return new Report(ok, maxD, maxS, note);
    }
}
