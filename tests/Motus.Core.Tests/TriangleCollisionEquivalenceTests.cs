using Motus.Core;
using Motus.Geometry;

namespace Motus.Core.Tests;

public sealed class TriangleCollisionEquivalenceTests
{
    [Fact]
    public void CrossingAndSeparatedTrianglesKeepExpectedVerdicts()
    {
        Frame a0 = new(-1, -1, 0), a1 = new(1, -1, 0), a2 = new(0, 1, 0);
        Frame b0 = new(0, -.25, -1), b1 = new(0, -.25, 1), b2 = new(0, .3, 0);
        Assert.True(TriangleCollision.TriangleTriangleOverlap(a0, a1, a2, Frame.Identity, b0, b1, b2, Frame.Identity));
        Assert.False(TriangleCollision.TriangleTriangleOverlap(a0, a1, a2, Frame.Identity, b0, b1, b2, new Frame(0, 0, 3)));
        Frame t0 = new(0, 1, 0), t1 = new(0, 2, 1), t2 = new(0, 2, -1);
        Assert.True(TriangleCollision.TriangleTriangleOverlap(a0, a1, a2, Frame.Identity, t0, t1, t2, Frame.Identity));
    }

    [Fact]
    public void PreservesOriginalSatAcrossScalesTransformsAndDegeneracies()
    {
        var rng = new Random(39409);
        var contacts = 0;
        var count = 0;
        double R() => 2 * rng.NextDouble() - 1;
        Frame Vertex(double scale) => new(R() * scale, R() * scale, R() * scale, R(), R(), R(), R());
        Frame Pose(double scale) => new(R() * scale, R() * scale, R() * scale, R(), R(), R(), R());
        foreach (var scale in new[] { 1e-6, 8e-6, 1e-5, 1e-3, 1d, 1e3 })
        {
            for (var i = 0; i < 1800; i++)
            {
                Frame aa = i % 4 == 0 ? Frame.Identity : Pose(scale);
                Frame bb = i % 7 == 0 ? aa : Pose(scale);
                Frame a0 = Vertex(scale), a1 = Vertex(scale), a2 = i % 11 == 0 ? a1 : Vertex(scale);
                Frame b0 = Vertex(scale), b1 = Vertex(scale), b2 = i % 13 == 0 ? b0 : Vertex(scale);
                if (i % 7 == 0) { b0 = a0; b1 = a1; b2 = a2; }
                var expected = Reference(a0, a1, a2, aa, b0, b1, b2, bb);
                Assert.Equal(expected, TriangleCollision.TriangleTriangleOverlap(a0, a1, a2, aa, b0, b1, b2, bb));
                contacts += expected ? 1 : 0;
                count++;
            }
        }
        Assert.InRange(contacts, 500, count - 500);
    }

    // Deliberately allocate and collect the axes before any projection, as v2.3.0 did.
    private static bool Reference(Frame a0, Frame a1, Frame a2, Frame af, Frame b0, Frame b1, Frame b2, Frame bf)
    {
        var a = new[] { World(a0, af), World(a1, af), World(a2, af) };
        var b = new[] { World(b0, bf), World(b1, bf), World(b2, bf) };
        var axes = new List<double[]>();
        foreach (var v in new[] { a, b })
            for (var i = 0; i < 3; i++)
            {
                var f = v[(i + 1) % 3];
                axes.Add(Normalize(Cross(Sub(v[i], f), Sub(v[(i + 2) % 3], f))));
            }
        for (var i = 0; i < 3; i++)
            for (var j = 0; j < 3; j++)
            {
                var x = Cross(Sub(a[(i + 1) % 3], a[i]), Sub(b[(j + 1) % 3], b[j]));
                if (Length(x) > 1e-10) axes.Add(Normalize(x));
            }
        foreach (var axis in axes)
        {
            double a0p = Dot(a[0], axis), a1p = Dot(a[1], axis), a2p = Dot(a[2], axis);
            double b0p = Dot(b[0], axis), b1p = Dot(b[1], axis), b2p = Dot(b[2], axis);
            if (Math.Max(a0p, Math.Max(a1p, a2p)) < Math.Min(b0p, Math.Min(b1p, b2p)) ||
                Math.Max(b0p, Math.Max(b1p, b2p)) < Math.Min(a0p, Math.Min(a1p, a2p)))
                return false;
        }
        return true;
    }
    private static Frame World(Frame point, Frame basis) =>
        Transforms.ToFrame(Transforms.Multiply(Transforms.FromFrame(basis), Transforms.FromFrame(point)));
    private static double[] Sub(Frame a, Frame b) => [a.X - b.X, a.Y - b.Y, a.Z - b.Z];
    private static double[] Cross(double[] a, double[] b) =>
        [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    private static double Dot(Frame p, double[] a) => p.X * a[0] + p.Y * a[1] + p.Z * a[2];
    private static double Length(double[] a) => Math.Sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    private static double[] Normalize(double[] a)
    {
        var len = Length(a);
        if (len > 1e-10) { a[0] /= len; a[1] /= len; a[2] /= len; }
        return a;
    }
}
