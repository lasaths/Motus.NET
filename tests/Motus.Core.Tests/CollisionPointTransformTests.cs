using Motus.Core;
using Motus.Geometry;

namespace Motus.Core.Tests;

public sealed class CollisionPointTransformTests
{
    [Fact]
    public void RigidInverseProjectionMatchesMatrixPathBitForBit()
    {
        var rng = new Random(64187);
        double Next() => 2 * rng.NextDouble() - 1;
        Frame Pose(double scale) => new(Next() * scale, Next() * scale, Next() * scale,
            Next(), Next(), Next(), Next());

        void Check(Frame point, Frame pose)
        {
            var inverse = Transforms.Inverse(Transforms.FromFrame(pose));
            Transforms.TransformPointInto(inverse, point.X, point.Y, point.Z, out var x, out var y, out var z);
            var result = CollisionGeometry.WorldToLocal(point, pose);
            Assert.Equal(BitConverter.DoubleToInt64Bits(x), BitConverter.DoubleToInt64Bits(result.X));
            Assert.Equal(BitConverter.DoubleToInt64Bits(y), BitConverter.DoubleToInt64Bits(result.Y));
            Assert.Equal(BitConverter.DoubleToInt64Bits(z), BitConverter.DoubleToInt64Bits(result.Z));
        }

        foreach (var scale in new[] { 1e-10, 1e-4, 1.0, 1e4, 1e10 })
        for (var i = 0; i < 1600; i++)
        {
            var pose = i % 17 == 0 ? new Frame(0.0, -0.0, 0.0, 0, 0, 0, 0) : Pose(scale);
            var point = i % 7 == 0 ? pose : Pose(scale);
            Check(point, pose);
        }
        Check(new Frame(-0.0, 0.0, -0.0), Frame.Identity);
    }

    [Fact]
    public void SphereBoxRetainsStrictTangencyBoundary()
    {
        var box = CollisionObject.Box("box", new Frame(.5, 0, 0), .125, .125, .125);
        var bvh = new Dictionary<int, BvhNode>();
        bool Hit(double x) => CollisionGeometry.Intersects(CollisionObject.Sphere("probe", new Frame(x, 0, 0), .125), box, bvh);
        Assert.True(Hit(Math.BitDecrement(.75)));
        Assert.False(Hit(.75));
        Assert.False(Hit(Math.BitIncrement(.75)));
    }
}
