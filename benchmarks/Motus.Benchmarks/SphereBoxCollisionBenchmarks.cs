using BenchmarkDotNet.Attributes;
using Motus.Core;
using Motus.Geometry;

namespace Motus.Benchmarks;

/// <summary>Actual sphere–box collision queries with varied world poses and a known mix of hits and misses.</summary>
[MemoryDiagnoser]
public class SphereBoxCollisionBenchmarks
{
    private const int Cases = 256;
    private readonly Dictionary<int, BvhNode> _bvh = new();
    private readonly (CollisionObject Sphere, CollisionObject Box)[] _pairs =
        new (CollisionObject, CollisionObject)[Cases];

    [GlobalSetup]
    public void Setup()
    {
        for (var i = 0; i < Cases; i++)
        {
            var angle = i * .013;
            var pose = new Frame(1 + i * .001, -2 + i * .002, .3,
                Math.Cos(angle), .2 * Math.Sin(angle), .3 * Math.Sin(angle), .6 * Math.Sin(angle));
            var box = CollisionObject.Box("box", pose, .1, .08, .075);
            var alongX = (i & 1) == 0 ? .11 : .14;
            var transform = Transforms.FromFrame(pose);
            Transforms.TransformPointInto(transform, alongX, .02, -.03, out var x, out var y, out var z);
            _pairs[i] = (CollisionObject.Sphere("sphere", new Frame(x, y, z), .02), box);
        }
        if (Check256SphereBoxPairs() != Cases / 2)
            throw new InvalidOperationException("Sphere–box fixture must have exactly 128 hits.");
    }

    [Benchmark]
    public int Check256SphereBoxPairs()
    {
        var hits = 0;
        foreach (var (sphere, box) in _pairs)
            if (CollisionGeometry.Intersects(sphere, box, _bvh)) hits++;
        return hits;
    }
}
