namespace Motus.Construction.Structures;

/// <summary>Result of <see cref="PreparedFrame.LinearBuckling"/>.</summary>
/// <param name="LoadFactor">
/// Estimated critical load factor λ: the load case times λ gives linear (bifurcation) buckling. +∞ when no member is in
/// compression. A negative value means that the smallest-magnitude mode needs the load reversed.
/// </param>
/// <param name="Converged">True when the inverse iteration met its tolerance.</param>
/// <param name="Iterations">Inverse iterations used.</param>
/// <param name="Mode">Buckling mode on the element nodes (6 per node, global axes, unit max), or null.</param>
public sealed record BucklingResult(double LoadFactor, bool Converged, int Iterations, double[]? Mode);

public sealed partial class PreparedFrame
{
    /// <summary>
    /// Linear buckling estimate for the axial forces of <paramref name="solution"/>: smallest-magnitude λ of
    /// (K + λ K_G) φ = 0 by inverse iteration on the prepared Cholesky factor. K_G is the consistent geometric stiffness
    /// of each element from its axial force at the element mid-point (bending terms only; no torsional or lateral–torsional buckling).
    /// End connections are condensed into K_G with the same element-side map as K. An estimate for screening, not a
    /// design check: imperfections, nonlinear pre-buckling and member-level codes are not included.
    /// </summary>
    public BucklingResult LinearBuckling(FrameSolution solution, int maxIterations = 500, double relativeTolerance = 1e-10)
    {
        ArgumentNullException.ThrowIfNull(solution);
        if (factor is null) throw new InvalidOperationException(Note);
        if (solution.Frame != this && solution.Frame.factor != factor) throw new ArgumentException("solution belongs to another frame", nameof(solution));
        StructuralInputs.Iterations(maxIterations, nameof(maxIterations));
        StructuralInputs.Limit(relativeTolerance, nameof(relativeTolerance), true);

        // −K_G per element in global node DOFs (positive for compression).
        var kgn = new double[elements.Count][,];
        var any = false;
        for (var ei = 0; ei < elements.Count; ei++)
        {
            var e = elements[ei];
            var n = MidAxialForce(e, solution, ei); // tension positive
            if (n == 0) continue;
            any |= n < 0;
            var g = Geometric(e.L, -n);
            if (e.Idx is not null)
            {
                var r = SideMap(e);
                g = FrameKernel.Multiply(FrameKernel.Transpose(r), FrameKernel.Multiply(g, r));
            }
            kgn[ei] = FrameKernel.Multiply(FrameKernel.Transpose(e.T), FrameKernel.Multiply(g, e.T));
        }
        if (!any) return new BucklingResult(double.PositiveInfinity, true, 0, null);

        var n6 = pos.Count * 6;
        var x = new double[freeCount];
        for (var i = 0; i < x.Length; i++) x[i] = 1 + 0.01 * (i % 7); // generic start: not orthogonal to the first mode
        double lambda = double.NaN;
        for (var it = 1; it <= maxIterations; it++)
        {
            var full = new double[n6];
            for (var d = 0; d < n6; d++) if (map[d] >= 0) full[d] = x[map[d]];
            var y = new double[n6];
            for (var ei = 0; ei < elements.Count; ei++)
            {
                if (kgn[ei] is not { } g) continue;
                var e = elements[ei];
                var ue = new double[12];
                for (var d = 0; d < 6; d++) { ue[d] = full[e.A * 6 + d]; ue[6 + d] = full[e.B * 6 + d]; }
                Scatter(y, e.A, e.B, FrameKernel.MultiplyVec(g, ue));
            }
            var yf = new double[freeCount];
            for (var d = 0; d < n6; d++) if (map[d] >= 0) yf[map[d]] = y[d];
            var z = FrameKernel.Solve(factor, yf);
            // z = K⁻¹(−K_G) x ≈ x / λ: Rayleigh-type estimate in the K inner product, xᵀ(−K_G)x / xᵀ(−K_G)z.
            double num = 0, den = 0, zmax = 0;
            for (var i = 0; i < z.Length; i++) { num += x[i] * yf[i]; zmax = Math.Max(zmax, Math.Abs(z[i])); }
            var full2 = new double[n6];
            for (var d = 0; d < n6; d++) if (map[d] >= 0) full2[d] = z[map[d]];
            var y2 = new double[n6];
            for (var ei = 0; ei < elements.Count; ei++)
            {
                if (kgn[ei] is not { } g) continue;
                var e = elements[ei];
                var ue = new double[12];
                for (var d = 0; d < 6; d++) { ue[d] = full2[e.A * 6 + d]; ue[6 + d] = full2[e.B * 6 + d]; }
                Scatter(y2, e.A, e.B, FrameKernel.MultiplyVec(g, ue));
            }
            for (var d = 0; d < n6; d++) if (map[d] >= 0) den += x[map[d]] * y2[d];
            if (zmax == 0 || den == 0) return new BucklingResult(double.PositiveInfinity, true, it, null);
            var next = num / den;
            for (var i = 0; i < x.Length; i++) x[i] = z[i] / zmax;
            if (Math.Abs(next - lambda) <= relativeTolerance * Math.Abs(next))
            {
                var mode = new double[n6];
                for (var d = 0; d < n6; d++) if (map[d] >= 0) mode[d] = x[map[d]];
                return new BucklingResult(next, true, it, mode);
            }
            lambda = next;
        }
        return new BucklingResult(lambda, false, maxIterations, null);
    }

    /// <summary>Consistent geometric stiffness for a compressive force P (P &gt; 0 = compression gives −K_G).</summary>
    static double[,] Geometric(double L, double p)
    {
        var g = new double[12, 12];
        var c = p / (30 * L);
        // v plane: v1 = 1, θz1 = 5, v2 = 7, θz2 = 11.
        int[] v = { 1, 5, 7, 11 };
        double[,] kv = { { 36, 3 * L, -36, 3 * L }, { 3 * L, 4 * L * L, -3 * L, -L * L }, { -36, -3 * L, 36, -3 * L }, { 3 * L, -L * L, -3 * L, 4 * L * L } };
        // w plane: w1 = 2, θy1 = 4, w2 = 8, θy2 = 10 (θy = −w′ flips the coupling signs).
        int[] w = { 2, 4, 8, 10 };
        double[] sw = { 1, -1, 1, -1 };
        for (var r = 0; r < 4; r++)
            for (var k = 0; k < 4; k++)
            {
                g[v[r], v[k]] = c * kv[r, k];
                g[w[r], w[k]] = c * kv[r, k] * sw[r] * sw[k];
            }
        // Sign: −K_G = −(N/30L)[…] with N = −p, so the matrix is +p/(30L)[…].
        return g;
    }

    /// <summary>Element-side displacements from node-side ones without element loads: u_e = R u_n.</summary>
    static double[,] SideMap(Elem e)
    {
        var r = new double[12, 12];
        var m = e.AiiInv!.GetLength(0);
        var x = FrameKernel.Multiply(e.AiiInv, e.Ain!); // u_i = −A_ii⁻¹ A_in u_n
        for (var j = 0; j < 12; j++)
        {
            if (e.Idx![j] < 12) { r[j, e.Idx[j]] = 1; continue; }
            var p = e.Idx[j] - 12;
            for (var c = 0; c < 12; c++) r[j, c] = -x[p, c];
        }
        _ = m;
        return r;
    }
}
