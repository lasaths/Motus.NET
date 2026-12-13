using Motus.Core;
using Motus.Geometry;

namespace Motus.Core.Tests;

public sealed class SphereTriangleEquivalenceTests
{
    [Fact]
    public void ContactAtRadiusIsKeptButNextRepresentableSeparationIsClear()
    {
        Frame a = new(-2, -2, 0), b = new(2, -2, 0), c = new(0, 3, 0);
        Assert.True(TriangleCollision.SphereTriangleOverlap(new Frame(0, 0, .5), .5, a, b, c, Frame.Identity));
        Assert.False(TriangleCollision.SphereTriangleOverlap(new Frame(0, 0, Math.BitIncrement(.5)), .5, a, b, c, Frame.Identity));
    }

    [Fact]
    public void ProjectsTheSameLocalCenterAndPreservesTheExistingFourAxes()
    {
        var rng = new Random(43109);
        double R() => 2 * rng.NextDouble() - 1;
        Frame Pose(double scale) => new(R() * scale, R() * scale, R() * scale, R(), R(), R(), R());
        var hits = 0;
        var cases = 0;
        foreach (var scale in new[] { 1e-12, 1e-8, 1e-4, .1, 1d, 1e4 })
        {
            for (var i = 0; i < 1400; i++)
            {
                var basis = i % 4 == 0 ? Frame.Identity : Pose(scale);
                var center = i % 9 == 0 ? basis : Pose(scale);
                var a = Pose(scale);
                var b = i % 7 == 0 ? a : Pose(scale);
                var c = i % 11 == 0 ? b : Pose(scale);
                var radius = Math.Abs(R()) * scale;
                var m = Transforms.FromFrame(basis);
                var p = Transforms.ToFrame(Transforms.Multiply(Transforms.Inverse(m), Transforms.FromFrame(center)));
                var local = TriangleCollision.SphereInTriangleFrame(center, basis, out var normal);
                Assert.Equal(BitConverter.DoubleToInt64Bits(p.X), BitConverter.DoubleToInt64Bits(local.X));
                Assert.Equal(BitConverter.DoubleToInt64Bits(p.Y), BitConverter.DoubleToInt64Bits(local.Y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(p.Z), BitConverter.DoubleToInt64Bits(local.Z));
                var expected = Legacy(p, radius, a, b, c, [m[2], m[6], m[10]]);
                Assert.Equal(expected, TriangleCollision.SphereTriangleOverlapLocal(local, radius, a, b, c, normal));
                Assert.Equal(expected, TriangleCollision.SphereTriangleOverlap(center, radius, a, b, c, basis));
                hits += expected ? 1 : 0;
                cases++;
            }
        }
        Assert.InRange(hits, 500, cases - 500);
    }

    private static bool Legacy(Frame p, double radius, Frame a, Frame b, Frame c, double[] normal)
    {
        bool Axis(double[] v)
        {
            double Dot(Frame f) => f.X * v[0] + f.Y * v[1] + f.Z * v[2];
            var x = Dot(a); var y = Dot(b); var z = Dot(c); var s = Dot(p);
            return !(s + radius < Math.Min(x, Math.Min(y, z)) || Math.Max(x, Math.Max(y, z)) < s - radius);
        }

        if (!Axis(normal)) return false;
        foreach (var f in new[] { a, b, c })
        {
            double[] v = [f.X - p.X, f.Y - p.Y, f.Z - p.Z];
            var len = Math.Sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
            if (len > 1e-10) { v[0] /= len; v[1] /= len; v[2] /= len; }
            if (!Axis(v)) return false;
        }
        return true;
    }
}
