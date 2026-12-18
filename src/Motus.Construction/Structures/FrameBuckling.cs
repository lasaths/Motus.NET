namespace Motus.Construction.Structures;

/// <summary>Result of <see cref="PreparedFrame.LinearBuckling"/>.</summary>
/// <param name="LoadFactor">
/// Estimated critical load factor λ: the load case times λ gives linear (bifurcation) buckling. +∞ when no member is in
/// compression. NaN with Converged=false means the mode is unresolved.
/// </param>
/// <param name="Converged">True when the Jacobi iteration met its tolerance.</param>
/// <param name="Iterations">Inverse iterations used.</param>
/// <param name="Mode">Buckling mode on the element nodes (6 per node, global axes, unit max), or null.</param>
public sealed record BucklingResult(double LoadFactor, bool Converged, int Iterations, double[]? Mode);

public sealed partial class PreparedFrame
{
    /// <summary>
    /// Linear buckling estimate for the axial forces of <paramref name="solution"/>: first positive λ of
    /// (K + λ K_G) φ = 0 by Jacobi iteration on the prepared Cholesky factor. K_G is the consistent geometric stiffness
    /// integrated on each load interval (bending terms only; no torsional or lateral–torsional buckling).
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

        var n = freeCount;
        var (h, compression, unresolved) = GeometricStiffness(solution);
        if (unresolved) return new BucklingResult(double.NaN, false, 0, null);
        if (!compression) return new BucklingResult(double.PositiveInfinity, true, 0, null);
        if (n == 0) return new BucklingResult(double.NaN, false, 0, null);

        // Symmetric reduction H = L^-1 (-KG) L^-T. Its largest positive eigenvalue
        // is the reciprocal of the first forward load factor, even under mixed loads.
        var v = new double[n, n];
        for (var i = 0; i < n; i++)
        {
            v[i, i] = 1;
            for (var j = 0; j < n; j++)
            {
                for (var k = 0; k < i; k++) h[i, j] -= factor[i, k] * h[k, j];
                h[i, j] /= factor[i, i];
            }
        }
        for (var j = 0; j < n; j++)
            for (var i = 0; i < n; i++)
            {
                for (var k = 0; k < j; k++) h[i, j] -= h[i, k] * factor[j, k];
                h[i, j] /= factor[j, j];
            }

        for (var sweep = 0; sweep <= maxIterations; sweep++)
        {
            var best = 0;
            double error = 0;
            for (var i = 0; i < n; i++)
            {
                if (h[i, i] > h[best, best]) best = i;
                double row = 0;
                for (var j = 0; j < n; j++) if (i != j) row += Math.Abs(h[i, j]);
                error = Math.Max(error, row);
            }
            var mu = h[best, best];
            if (!double.IsFinite(mu) || !double.IsFinite(error) || mu + error <= 0)
                return new BucklingResult(double.NaN, false, sweep, null);
            if (mu > 0 && error <= relativeTolerance * mu && double.IsFinite(1 / mu))
            {
                var x = new double[n];
                for (var i = n - 1; i >= 0; i--)
                {
                    x[i] = v[i, best];
                    for (var k = i + 1; k < n; k++) x[i] -= factor[k, i] * x[k];
                    x[i] /= factor[i, i];
                }
                var scale = x.Max(Math.Abs);
                var mode = new double[map.Length];
                for (var d = 0; d < map.Length; d++) if (map[d] >= 0) mode[d] = x[map[d]] / scale;
                return new BucklingResult(1 / mu, true, sweep, mode);
            }
            if (sweep == maxIterations) break;
            for (var i = 0; i < n; i++)
                for (var j = i + 1; j < n; j++)
                {
                    var off = h[i, j];
                    if (off == 0) continue;
                    var tau = (h[j, j] - h[i, i]) / (2 * off);
                    var t = Math.CopySign(1, tau) / (Math.Abs(tau) + double.Hypot(1, tau));
                    var c = 1 / Math.Sqrt(1 + t * t);
                    var s = c * t;
                    h[i, i] -= t * off;
                    h[j, j] += t * off;
                    h[i, j] = h[j, i] = 0;
                    for (var k = 0; k < n; k++)
                    {
                        (v[k, i], v[k, j]) = (c * v[k, i] - s * v[k, j], s * v[k, i] + c * v[k, j]);
                        if (k == i || k == j) continue;
                        var a = h[k, i];
                        var b = h[k, j];
                        h[i, k] = h[k, i] = c * a - s * b;
                        h[j, k] = h[k, j] = s * a + c * b;
                    }
                }
        }
        return new BucklingResult(double.NaN, false, maxIterations, null);
    }

    (double[,] Matrix, bool Compression, bool Unresolved) GeometricStiffness(FrameSolution solution)
    {
        // −K_G per element in global node DOFs (positive for compression).
        var n = freeCount;
        var h = new double[n, n];
        var compression = false;
        for (var ei = 0; ei < elements.Count; ei++)
        {
            var e = elements[ei];
            var compressed = false;
            var g = new double[12, 12];
            foreach (var (a, b) in Spans(solution, ei, 0, 1))
            {
                var left = -SectionForces(e, solution, ei, a * e.L, true).N;
                var right = -SectionForces(e, solution, ei, b * e.L, false).N;
                compressed |= Math.Max(left, right) > 0;
                // Cubic Hermite slopes squared times linear axial force have degree five.
                for (var k = -1; k <= 1; k++)
                {
                    var t = (1 + k * Math.Sqrt(0.6)) / 2;
                    var weight = (k == 0 ? 8 : 5) / 18.0 * e.L * (b - a);
                    var p = weight * ((1 - t) * left + t * right);
                    var (_, d) = Shape(a + t * (b - a), e.L);
                    for (var i = 0; i < 12; i++)
                        for (var j = 0; j < 12; j++)
                            g[i, j] += p * (d[1, i] * d[1, j] + d[2, i] * d[2, j]);
                }
            }
            var transform = e.Idx is null ? e.T : FrameKernel.Multiply(SideMap(e), e.T);
            compression |= compressed;
            // A one-element column with fixed transverse translations and condensed
            // end rotations can lose all curvature in a bending plane. Another
            // member supplying a global mode cannot resolve that missing mode.
            if (compressed && ne == 1)
            {
                for (var axis = 1; axis <= 2; axis++)
                {
                    var bending = false;
                    for (var j = 0; j < 12; j++)
                    {
                        if (Index(j) < 0) continue;
                        var chord = (transform[axis + 6, j] - transform[axis, j]) / e.L;
                        var sign = axis == 1 ? 1 : -1;
                        var rotation = 6 - axis;
                        if (Math.Abs(sign * transform[rotation, j] - chord) > 1e-10 ||
                            Math.Abs(sign * transform[rotation + 6, j] - chord) > 1e-10)
                        { bending = true; break; }
                    }
                    if (!bending) return (h, true, true);
                }
            }
            var global = FrameKernel.Multiply(FrameKernel.Transpose(transform), FrameKernel.Multiply(g, transform));
            int Index(int i) => map[(i < 6 ? e.A : e.B) * 6 + i % 6];
            for (var i = 0; i < 12; i++)
                for (var j = 0; j < 12; j++)
                    if (Index(i) >= 0 && Index(j) >= 0) h[Index(i), Index(j)] += global[i, j];
        }
        return (h, compression, false);
    }

    /// <summary>Small-displacement P-delta screen with axial forces held at their linear values.
    /// Returns null if the tangent is unstable or there are insufficient elements.
    /// This does not update grip sharing, staged preload or collision geometry.</summary>
    public (double TranslationM, double RotationRad)? SecondOrderDrift(FrameSolution solution)
    {
        ArgumentNullException.ThrowIfNull(solution);
        if (factor is null || solution.Frame.FactorKey != FactorKey)
            throw new ArgumentException("expected a solution of this prepared frame", nameof(solution));
        var (g, compression, unresolved) = GeometricStiffness(solution);
        if (unresolved) return null;
        if (!compression) return (solution.MaxTranslationM, solution.MaxRotationRad);
        if (ne < 2 || freeCount == 0) return null;
        // (K - G) du = G u. Recover the incremental elastic field with
        // the same condensed end maps as the original load case.
        var rhs = new double[freeCount];
        var tangent = new double[freeCount, freeCount];
        var u = new double[freeCount];
        for (var d = 0; d < map.Length; d++) if (map[d] >= 0) u[map[d]] = solution.U[d];
        for (var i = 0; i < freeCount; i++)
            for (var j = 0; j < freeCount; j++)
            {
                rhs[i] += g[i, j] * u[j];
                if (j > i) continue;
                var entry = -g[i, j];
                for (var k = 0; k <= j; k++) entry += factor[i, k] * factor[j, k];
                tangent[i, j] = entry;
            }
        if (FrameKernel.Cholesky(tangent, (_, diag) => 1e-10 * Math.Abs(diag), out _) >= 0) return null;
        var delta = FrameKernel.Solve(tangent, rhs);
        var full = new double[map.Length];
        for (var d = 0; d < map.Length; d++) if (map[d] >= 0) full[d] = delta[map[d]];
        var sides = new double[elements.Count][];
        var forces = new double[elements.Count][];
        for (var i = 0; i < elements.Count; i++)
        {
            var e = elements[i];
            var ends = new double[12];
            Array.Copy(full, e.A * 6, ends, 0, 6);
            Array.Copy(full, e.B * 6, ends, 6, 6);
            sides[i] = Recover(e, FrameKernel.MultiplyVec(e.T, ends), null);
            forces[i] = FrameKernel.MultiplyVec(e.Kl, sides[i]);
        }
        var increment = new FrameSolution(this, full, new(), 0, sides, forces,
            new List<(double Xi, double[] F, double[] M)>?[elements.Count], new double[]?[elements.Count]);
        var amplified = Sum(solution, increment);
        return (amplified.MaxTranslationM, amplified.MaxRotationRad);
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
