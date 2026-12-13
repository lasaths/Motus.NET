using Motus.Core;
using Motus.Geometry;

namespace Motus.Core.Tests;

public sealed class MeshSphereScanTests
{
    [Theory]
    [InlineData(0)] // face
    [InlineData(1)] // sliver
    [InlineData(2)] // segment
    [InlineData(3)] // single point
    public void ScanIncludesExactTangencyButNotOneUlpBelowRadius(int geometry)
    {
        List<double[]> vertices = geometry switch
        {
            0 => [new double[] { -1, -1, 0 }, new double[] { 1, -1, 0 }, new double[] { 0, 1, 0 }],
            1 => [new double[] { -1, 0, 0 }, new double[] { 1, 0, 0 }, new double[] { 0, 1e-14, 0 }],
            2 => [new double[] { -1, 0, 0 }, new double[] { 1, 0, 0 }, new double[] { 0, 0, 0 }],
            _ => [new double[3], new double[3], new double[3]]
        };
        // Include an unused vertex above the plane so the inherited world-AABB prefilter
        // does not decide the just-below-radius case before the triangle test.
        vertices.Add(new double[] { 0, 0, 2 });
        var mesh = CollisionObject.Mesh("link", Frame.Identity, vertices, [0, 1, 2]);
        var world = Transforms.Identity();
        var cache = new Dictionary<int, BvhNode>();
        var scratch = new CollisionQueryScratch();
        bool Hits(double radius) => CollisionGeometry.IntersectsAtPose(mesh, world,
            CollisionObject.Sphere("sphere", new Frame(0, 0, 1), radius), cache, scratch);

        Assert.False(Hits(Math.BitDecrement(1)));
        Assert.True(Hits(1));
        Assert.True(Hits(Math.BitIncrement(1)));
    }

    [Fact]
    public void ScanReadsMutableTriangleIndicesAndVerticesOnEveryQuery()
    {
        var vertices = new List<double[]>
        {
            new[] { -1.0, -1.0, 0.0 }, new[] { 1.0, -1.0, 0.0 },
            new[] { 0.0, 1.0, 0.0 }, new[] { 0.0, 0.0, 2.0 }
        };
        var indices = new List<int> { 0, 1, 2 };
        var mesh = CollisionObject.Mesh("link", Frame.Identity, vertices, indices);
        var sphere = CollisionObject.Sphere("sphere", new Frame(0, 0, 0.125), 0.25);
        var world = Transforms.Identity();
        var cache = new Dictionary<int, BvhNode>();
        var scratch = new CollisionQueryScratch();
        bool Hits() => CollisionGeometry.IntersectsAtPose(mesh, world, sphere, cache, scratch);

        Assert.True(Hits());
        indices[2] = 1;
        Assert.False(Hits());
        indices[2] = 2;
        Assert.True(Hits());
        vertices[2][1] = -0.75;
        Assert.False(Hits());
        vertices[2][1] = 1;
        Assert.True(Hits());
    }
}
