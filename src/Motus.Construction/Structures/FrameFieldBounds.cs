namespace Motus.Construction.Structures;

/// <summary>Upper bound and largest sampled norm. Position is a fraction from end A.
/// A flat field can have multiple maximisers. The bound applies to magnitude, not position.</summary>
public readonly record struct MemberPeak(double UpperBound, double SampleValue, double Position);

/// <summary>Member centreline extrema in metres and radians, including between element nodes.</summary>
public sealed record MemberPeaks(MemberPeak TranslationM, MemberPeak RotationRad, MemberPeak ChordDeviationM);

public sealed partial class PreparedFrame
{
    // Between point loads, uniform and concentrated loading produce polynomials of degree
    // at most four. The Bernstein control polygon bounds the norm by convexity.
    readonly record struct Vector(double X, double Y, double Z)
    {
        public static Vector operator +(Vector a, Vector b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
        public static Vector operator -(Vector a, Vector b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
        public static Vector operator *(double k, Vector a) => new(k * a.X, k * a.Y, k * a.Z);
        public double Norm => FrameSolution.Norm(X, Y, Z);
    }

    // Recover the five Bernstein controls from the values at 0, 1/4, 1/2, 3/4 and 1.
    static double Bound(Vector a, Vector b, Vector c, Vector d, Vector e,
        Action<double, double>? observe = null, double lo = 0, double hi = 1)
    {
        var p = (1.0 / 12) * (48 * b - 13 * a - 36 * c + 16 * d - 3 * e);
        var r = (1.0 / 12) * (48 * d - 13 * e - 36 * c + 16 * b - 3 * a);
        var q = (1.0 / 6) * (16 * c - a - e - 4 * (p + r));
        return Refine(a, p, q, r, e, 0, 0, observe, lo, hi);
    }

    // de Casteljau subdivision. Return the upper bound even at the depth cap. Endpoints
    // and previously visited intervals allow pruning to an absolute tolerance of 1e-12 SI.
    static double Refine(Vector a, Vector b, Vector c, Vector d, Vector e, double best, int depth,
        Action<double, double>? observe, double lo, double hi)
    {
        observe?.Invoke(lo, a.Norm);
        observe?.Invoke(hi, e.Norm);
        var endpoints = Math.Max(a.Norm, e.Norm);
        var upper = Math.Max(endpoints, Math.Max(b.Norm, Math.Max(c.Norm, d.Norm)));
        if (!double.IsFinite(upper)) throw new ArithmeticException("non-finite structural field");
        if (depth >= 20 || upper <= Math.Max(best, endpoints) + 1e-12) return upper;
        var ab = 0.5 * (a + b);
        var bc = 0.5 * (b + c);
        var cd = 0.5 * (c + d);
        var de = 0.5 * (d + e);
        var abc = 0.5 * (ab + bc);
        var bcd = 0.5 * (bc + cd);
        var cde = 0.5 * (cd + de);
        var left = 0.5 * (abc + bcd);
        var right = 0.5 * (bcd + cde);
        var mid = 0.5 * (left + right);
        var centre = (lo + hi) / 2;
        var first = Refine(a, ab, abc, left, mid, Math.Max(best, endpoints), depth + 1, observe, lo, centre);
        return Math.Max(first, Refine(mid, right, cde, de, e, Math.Max(best, first), depth + 1, observe, centre, hi));
    }

    static IEnumerable<(double Start, double End)> Spans(FrameSolution s, int ei, double start, double end)
    {
        if (s.Points[ei] is { } loads)
            foreach (var t in loads.Select(p => p.Xi).Order())
                if (t > start && t < end)
                {
                    yield return (start, t);
                    start = t;
                }
        if (end > start) yield return (start, end);
    }

    internal (double Translation, double Rotation) FieldBounds(FrameSolution s) =>
        FieldBounds(s, 0, elements.Count, s.MaxNodeTranslationM, s.MaxNodeRotationRad);

    (double Translation, double Rotation) FieldBounds(FrameSolution s, int start, int end,
        double t, double r, Action<double, double>? translation = null, Action<double, double>? rotation = null)
    {
        for (var ei = start; ei < end; ei++)
            foreach (var (a, b) in Spans(s, ei, 0, 1))
            {
                var values = new double[5][];
                for (var k = 0; k <= 4; k++) values[k] = LocalField(s, ei, a + (b - a) * k / 4);
                Vector V(int k, int d) => new(values[k][d], values[k][d + 1], values[k][d + 2]);
                double Peak(int d) => Bound(V(0, d), V(1, d), V(2, d), V(3, d), V(4, d),
                    d == 0 ? translation : rotation, (ei - start + a) / ne, (ei - start + b) / ne);
                t = Math.Max(t, Peak(0));
                r = Math.Max(r, Peak(3));
            }
        return (t, r);
    }

    sealed class Sample
    {
        double largest = -1;
        double position;
        public void Visit(double t, double norm)
        {
            if (norm <= largest) return;
            largest = norm;
            position = t;
        }

        public MemberPeak Result(double bound) => new(bound, largest, position);
    }

    /// <summary>Find peaks of the solved field over one member, including interior point loads.
    /// Use UpperBound for checks. Position identifies the sample, not a certified unique maximum.</summary>
    public MemberPeaks EvaluateMemberPeaks(FrameSolution solution, string memberId)
    {
        ArgumentNullException.ThrowIfNull(solution);
        if (!ReferenceEquals(solution.Frame, this))
            throw new ArgumentException("Solution belongs to another frame.", nameof(solution));
        var (first, _) = MemberElements(memberId);
        var translation = new Sample();
        var rotation = new Sample();
        var chord = new Sample();
        var bounds = FieldBounds(solution, first, first + ne, 0, 0, translation.Visit, rotation.Visit);
        var deviation = ChordDeviation(solution, memberId, 0, 1,
            EvaluateMember(solution, memberId, 0), EvaluateMember(solution, memberId, 1), chord.Visit);
        return new(translation.Result(bounds.Translation), rotation.Result(bounds.Rotation), chord.Result(deviation));
    }

    // Subtract the interpolated chord at matching parameters. The reference centreline
    // is straight, so only the displacement difference contributes to the deviation.
    internal double ChordDeviation(FrameSolution s, string member, double a, double b, MemberPoint p, MemberPoint q,
        Action<double, double>? observe = null)
    {
        var first = MemberElements(member).First;
        var start = new Vector(p.Displacement.X, p.Displacement.Y, p.Displacement.Z);
        var end = new Vector(q.Displacement.X, q.Displacement.Y, q.Displacement.Z);
        var bound = 0.0;
        for (var i = (int)Math.Floor(a * ne); i < Math.Ceiling(b * ne); i++)
        {
            var ei = first + i;
            foreach (var (lo, hi) in Spans(s, ei, Math.Max(0, a * ne - i), Math.Min(1, b * ne - i)))
            {
                Vector Offset(int k)
                {
                    var xi = lo + (hi - lo) * k / 4;
                    var u = LocalField(s, ei, xi);
                    var g = RotateBack(elements[ei].T, u[0], u[1], u[2]);
                    var fraction = ((i + xi) / ne - a) / (b - a);
                    return new Vector(g[0], g[1], g[2]) - (start + fraction * (end - start));
                }
                bound = Math.Max(bound, Bound(Offset(0), Offset(1), Offset(2), Offset(3), Offset(4),
                    observe, (i + lo) / ne, (i + hi) / ne));
            }
        }
        return bound;
    }
}
