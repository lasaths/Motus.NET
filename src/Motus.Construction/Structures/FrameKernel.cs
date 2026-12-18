namespace Motus.Construction.Structures;

/// <summary>
/// Dense numerical kernel of the linear 3D Euler–Bernoulli frame: element stiffness, element transform and Cholesky.
/// Shared by <see cref="PreparedFrame"/> and <see cref="BambooFrameStability"/>.
/// </summary>
internal static class FrameKernel
{
    /// <summary>
    /// Local 12×12 stiffness, global→local transform (rows of each 3×3 block are local x, y, z) and length of a straight
    /// prismatic element from <paramref name="p"/> to <paramref name="q"/>. Local x points p→q; local z = x × global Y
    /// (× global X when the element is near Y); local y = z × x. <paramref name="eiy"/> is the bending stiffness about local
    /// y (deflection w along z), <paramref name="eiz"/> about local z (deflection v along y). DOF order at each end:
    /// ux, uy, uz, rx, ry, rz.
    /// </summary>
    internal static (double[,] K, double[,] T, double L) Element((double X, double Y, double Z) p, (double X, double Y, double Z) q,
        double ea, double eiy, double eiz, double gj, double rollRad = 0)
    {
        double dx = q.X - p.X, dy = q.Y - p.Y, dz = q.Z - p.Z;
        var L = Math.Sqrt(dx * dx + dy * dy + dz * dz);
        if (!(L > 1e-9)) throw new ArgumentException("zero-length member element");
        double[] ex = { dx / L, dy / L, dz / L };
        double[] refAxis = Math.Abs(ex[1]) < 0.9 ? new[] { 0.0, 1, 0 } : new[] { 1.0, 0, 0 };
        var ez = Normalize(Cross(ex, refAxis));
        var ey = Cross(ez, ex);
        if (!double.IsFinite(rollRad)) throw new ArgumentOutOfRangeException(nameof(rollRad));
        if (rollRad != 0)
        {
            var (sin, cos) = Math.SinCos(rollRad);
            for (var i = 0; i < 3; i++)
                (ey[i], ez[i]) = (cos * ey[i] + sin * ez[i], cos * ez[i] - sin * ey[i]);
        }
        var T = new double[12, 12];
        for (var blk = 0; blk < 4; blk++)
            for (var c = 0; c < 3; c++)
            {
                T[blk * 3 + 0, blk * 3 + c] = ex[c];
                T[blk * 3 + 1, blk * 3 + c] = ey[c];
                T[blk * 3 + 2, blk * 3 + c] = ez[c];
            }
        var k = new double[12, 12];
        void Set(int r, int c, double v) { k[r, c] += v; if (r != c) k[c, r] += v; }
        double a = ea / L, t = gj / L;
        double z3 = 12 * eiz / (L * L * L), z2 = 6 * eiz / (L * L), z1 = 4 * eiz / L, z0 = 2 * eiz / L;
        double y3 = 12 * eiy / (L * L * L), y2 = 6 * eiy / (L * L), y1 = 4 * eiy / L, y0 = 2 * eiy / L;
        Set(0, 0, a); Set(6, 6, a); Set(0, 6, -a);
        Set(3, 3, t); Set(9, 9, t); Set(3, 9, -t);
        // v / θz (bending in the local x–y plane, EIz)
        Set(1, 1, z3); Set(7, 7, z3); Set(1, 7, -z3);
        Set(1, 5, z2); Set(1, 11, z2); Set(5, 7, -z2); Set(7, 11, -z2);
        Set(5, 5, z1); Set(11, 11, z1); Set(5, 11, z0);
        // w / θy (bending in the local x–z plane, EIy; θy = −dw/dx)
        Set(2, 2, y3); Set(8, 8, y3); Set(2, 8, -y3);
        Set(2, 4, -y2); Set(2, 10, -y2); Set(4, 8, y2); Set(8, 10, y2);
        Set(4, 4, y1); Set(10, 10, y1); Set(4, 10, y0);
        return (k, T, L);
    }

    internal static double[] Cross(double[] a, double[] b) => new[] { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };
    internal static double[] Normalize(double[] v) { var n = Math.Sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); return new[] { v[0] / n, v[1] / n, v[2] / n }; }

    internal static double[,] Transpose(double[,] m)
    {
        var t = new double[m.GetLength(1), m.GetLength(0)];
        for (var r = 0; r < m.GetLength(0); r++) for (var c = 0; c < m.GetLength(1); c++) t[c, r] = m[r, c];
        return t;
    }

    internal static double[,] Multiply(double[,] a, double[,] b)
    {
        int n = a.GetLength(0), m = b.GetLength(1), inner = a.GetLength(1);
        var r = new double[n, m];
        for (var i = 0; i < n; i++) for (var k = 0; k < inner; k++) { var v = a[i, k]; if (v == 0) continue; for (var j = 0; j < m; j++) r[i, j] += v * b[k, j]; }
        return r;
    }

    internal static double[] MultiplyVec(double[,] a, double[] x)
    {
        var r = new double[a.GetLength(0)];
        for (var i = 0; i < r.Length; i++) for (var j = 0; j < x.Length; j++) r[i] += a[i, j] * x[j];
        return r;
    }

    internal static double[] MultiplyTransposeVec(double[,] a, double[] x)
    {
        var r = new double[a.GetLength(1)];
        for (var i = 0; i < x.Length; i++) { var v = x[i]; if (v == 0) continue; for (var j = 0; j < r.Length; j++) r[j] += a[i, j] * v; }
        return r;
    }

    /// <summary>
    /// In-place lower Cholesky. Returns the index of the first pivot that is not above <c>floor[j]</c> (the matrix is not
    /// numerically positive definite there), or −1 on success. <paramref name="minRatio"/> is the smallest pivot² / original
    /// diagonal ratio seen.
    /// </summary>
    internal static int Cholesky(double[,] a, Func<int, double, double> floor, out double minRatio)
    {
        var n = a.GetLength(0);
        minRatio = 1;
        for (var j = 0; j < n; j++)
        {
            var diag = a[j, j];
            var d = diag;
            for (var k = 0; k < j; k++) d -= a[j, k] * a[j, k];
            if (diag > 0) minRatio = Math.Min(minRatio, d / diag);
            if (!(d > floor(j, diag))) return j;
            a[j, j] = Math.Sqrt(d);
            for (var i = j + 1; i < n; i++)
            {
                var v = a[i, j];
                for (var k = 0; k < j; k++) v -= a[i, k] * a[j, k];
                a[i, j] = v / a[j, j];
            }
        }
        return -1;
    }

    internal static double[] Solve(double[,] l, double[] b)
    {
        var n = b.Length;
        var y = new double[n];
        for (var i = 0; i < n; i++) { var v = b[i]; for (var k = 0; k < i; k++) v -= l[i, k] * y[k]; y[i] = v / l[i, i]; }
        var x = new double[n];
        for (var i = n - 1; i >= 0; i--) { var v = y[i]; for (var k = i + 1; k < n; k++) v -= l[k, i] * x[k]; x[i] = v / l[i, i]; }
        return x;
    }

    /// <summary>Dense Gaussian elimination with partial pivoting; null when a pivot is below 1e-12 of its row scale (singular).</summary>
    internal static double[]? SolveDense(double[,] a, double[] b)
    {
        var n = b.Length;
        var m = (double[,])a.Clone();
        var x = (double[])b.Clone();
        var scale = new double[n];
        for (var i = 0; i < n; i++) for (var j = 0; j < n; j++) scale[i] = Math.Max(scale[i], Math.Abs(m[i, j]));
        for (var c = 0; c < n; c++)
        {
            var p = c;
            for (var r = c + 1; r < n; r++) if (Math.Abs(m[r, c]) > Math.Abs(m[p, c])) p = r;
            if (!(Math.Abs(m[p, c]) > 1e-12 * scale[p])) return null;
            if (p != c)
            {
                for (var j = 0; j < n; j++) (m[c, j], m[p, j]) = (m[p, j], m[c, j]);
                (x[c], x[p]) = (x[p], x[c]);
                (scale[c], scale[p]) = (scale[p], scale[c]);
            }
            for (var r = c + 1; r < n; r++)
            {
                var f = m[r, c] / m[c, c];
                if (f == 0) continue;
                for (var j = c; j < n; j++) m[r, j] -= f * m[c, j];
                x[r] -= f * x[c];
            }
        }
        for (var r = n - 1; r >= 0; r--)
        {
            var v = x[r];
            for (var j = r + 1; j < n; j++) v -= m[r, j] * x[j];
            x[r] = v / m[r, r];
        }
        return x;
    }
}
