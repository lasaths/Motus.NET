using System.Collections.Concurrent;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using Motus.Core;

namespace Motus.Geometry;

/// <summary>Reusable buffers for hot-path collision queries (one per checker).</summary>
internal sealed class CollisionQueryScratch
{
    public readonly List<int> TriangleHits = new(64);
    public readonly double[] WorldAabbMin = new double[3];
    public readonly double[] WorldAabbMax = new double[3];
    public readonly double[] WorldAabbMinB = new double[3];
    public readonly double[] WorldAabbMaxB = new double[3];
    public readonly double[] Obb = new double[19];
}

public static class CollisionGeometry
{
    private const double ObbPad = 1e-6;

    /// <summary>
    /// Prefilter: true only when the oriented bounding box of <paramref name="local"/> (a box, or a mesh's local AABB)
    /// at <paramref name="worldM"/> and the one of the mesh or box <paramref name="obstacle"/> are separated (both padded by
    /// 1 µm). Every exact test only reports contact inside these boxes, so true means the exact test says clear.
    /// False means "maybe": the exact test decides.
    /// </summary>
    internal static bool ObbApart(CollisionObject local, double[] worldM, CollisionObject obstacle, CollisionQueryScratch scratch)
    {
        var b = obstacle.WorldObbSlot;
        if (b is null)
        {
            if (obstacle.Shape == CollisionShape.Box)
                b = ObbInto(new double[19], Transforms.FromFrame(obstacle.Pose), new[] { -obstacle.ExtentX, -obstacle.ExtentY, -obstacle.ExtentZ }, new[] { obstacle.ExtentX, obstacle.ExtentY, obstacle.ExtentZ });
            else if (obstacle.Shape == CollisionShape.Mesh && obstacle.MeshAabbMin is { } bMin && obstacle.MeshAabbMax is { } bMax)
                b = ObbInto(new double[19], Transforms.FromFrame(obstacle.Pose), bMin, bMax);
            else b = Array.Empty<double>();
            obstacle.WorldObbSlot = b;
        }
        if (b.Length == 0) return false;
        if (local.Shape == CollisionShape.Box)
            return !ExactNarrowPhase.ObbObb(worldM, local.ExtentX + ObbPad, local.ExtentY + ObbPad, local.ExtentZ + ObbPad, b, b[16], b[17], b[18]);
        if (local.Shape != CollisionShape.Mesh || local.MeshAabbMin is not { } aMin || local.MeshAabbMax is not { } aMax) return false;
        var a = ObbInto(scratch.Obb, worldM, aMin, aMax);
        return !ExactNarrowPhase.ObbObb(a, a[16], a[17], a[18], b, b[16], b[17], b[18]);
    }

    /// <summary>World OBB of a local AABB [mn, mx] under m: axes of m, centre m·c, half extents + pad (r[16..18]).</summary>
    private static double[] ObbInto(double[] r, double[] m, double[] mn, double[] mx)
    {
        Array.Copy(m, r, 16);
        double cx = (mn[0] + mx[0]) / 2, cy = (mn[1] + mx[1]) / 2, cz = (mn[2] + mx[2]) / 2;
        r[3] = m[0] * cx + m[1] * cy + m[2] * cz + m[3];
        r[7] = m[4] * cx + m[5] * cy + m[6] * cz + m[7];
        r[11] = m[8] * cx + m[9] * cy + m[10] * cz + m[11];
        for (var k = 0; k < 3; k++) r[16 + k] = (mx[k] - mn[k]) / 2 + ObbPad;
        return r;
    }

    internal static CollisionObject Transform(CollisionObject local, double[] linkWorldMatrix)
    {
        var worldM = ComposeWorldMatrix(linkWorldMatrix, local.Pose);
        var worldFrame = Transforms.ToFrame(worldM);
        return local.Shape switch
        {
            CollisionShape.Sphere => CollisionObject.Sphere(local.Name, worldFrame, local.ExtentX),
            CollisionShape.Box => CollisionObject.Box(local.Name, worldFrame, local.ExtentX, local.ExtentY, local.ExtentZ),
            CollisionShape.Capsule => CollisionObject.Capsule(local.Name, worldFrame, local.ExtentX, local.ExtentY),
            // Mesh: pose only — verts stay local. Prefer IntersectsAtPose on the hot path.
            CollisionShape.Mesh when local.MeshVertices is not null && local.MeshIndices is not null =>
                CollisionObject.Mesh(local.Name, worldFrame, local.MeshVertices, local.MeshIndices),
            _ => local
        };
    }

    internal static double[] ComposeWorldMatrix(double[] linkWorldMatrix, Frame localPose) =>
        Transforms.Multiply(linkWorldMatrix, Transforms.FromFrame(localPose));

    internal static bool Intersects(CollisionObject robot, CollisionObject obstacle, Dictionary<int, BvhNode> bvhCache) =>
        Intersects(robot, obstacle, bvhCache, null);

    internal static bool Intersects(
        CollisionObject robot,
        CollisionObject obstacle,
        Dictionary<int, BvhNode> bvhCache,
        CollisionQueryScratch? scratch)
    {
        return robot.Shape switch
        {
            CollisionShape.Sphere => SphereIntersectsObject(robot.Pose, robot.ExtentX, obstacle, bvhCache, scratch),
            CollisionShape.Capsule => CapsuleIntersectsObject(robot, obstacle, bvhCache, scratch),
            CollisionShape.Box => BoxIntersectsObject(robot, obstacle, bvhCache, scratch),
            CollisionShape.Mesh => MeshIntersectsObject(robot, obstacle, bvhCache, scratch),
            CollisionShape.Plane => false, // planes are scene obstacles only
            _ => false
        };
    }

    /// <summary>Test local geometry posed by <paramref name="worldM"/> against an obstacle without copying mesh verts.</summary>
    internal static bool IntersectsAtPose(
        CollisionObject local,
        double[] worldM,
        CollisionObject obstacle,
        Dictionary<int, BvhNode> bvhCache,
        CollisionQueryScratch scratch)
    {
        return local.Shape switch
        {
            CollisionShape.Sphere => SphereIntersectsObject(Transforms.ToFrame(worldM), local.ExtentX, obstacle, bvhCache, scratch),
            CollisionShape.Capsule => CapsuleIntersectsObject(
                CollisionObject.Capsule(local.Name, Transforms.ToFrame(worldM), local.ExtentX, local.ExtentY),
                obstacle, bvhCache, scratch),
            CollisionShape.Box => BoxIntersectsObject(
                CollisionObject.Box(local.Name, Transforms.ToFrame(worldM), local.ExtentX, local.ExtentY, local.ExtentZ),
                obstacle, bvhCache, scratch),
            CollisionShape.Mesh => LocalMeshIntersectsObject(local, worldM, obstacle, bvhCache, scratch),
            _ => false
        };
    }

    /// <summary>Mesh–mesh with both geometries in local space + world matrices.</summary>
    internal static bool IntersectsMeshesAtPoses(
        CollisionObject meshA,
        double[] worldMA,
        CollisionObject meshB,
        double[] worldMB,
        BvhNode? localBvhB,
        CollisionQueryScratch scratch)
    {
        if (meshA.MeshVertices is null || meshA.MeshIndices is null ||
            meshB.MeshVertices is null || meshB.MeshIndices is null)
            return false;

        TransformLocalAabbToWorld(meshA, worldMA, scratch.WorldAabbMin, scratch.WorldAabbMax);
        TransformLocalAabbToWorld(meshB, worldMB, scratch.WorldAabbMinB, scratch.WorldAabbMaxB);
        if (!AabbAabbOverlap(scratch.WorldAabbMin, scratch.WorldAabbMax, scratch.WorldAabbMinB, scratch.WorldAabbMaxB))
            return false;

        var bvhB = localBvhB ?? CollisionMeshCache.GetOrBuild(meshB);
        var invB = Transforms.Inverse(worldMB);
        var indicesA = meshA.MeshIndices;
        var vertsA = meshA.MeshVertices;
        var indicesB = meshB.MeshIndices;
        var vertsB = meshB.MeshVertices;

        for (var tri = 0; tri < indicesA.Count / 3; tri++)
        {
            var bi = tri * 3;
            TransformVertex(worldMA, vertsA, indicesA[bi], out var a0x, out var a0y, out var a0z);
            TransformVertex(worldMA, vertsA, indicesA[bi + 1], out var a1x, out var a1y, out var a1z);
            TransformVertex(worldMA, vertsA, indicesA[bi + 2], out var a2x, out var a2y, out var a2z);

            var cx = (a0x + a1x + a2x) / 3;
            var cy = (a0y + a1y + a2y) / 3;
            var cz = (a0z + a1z + a2z) / 3;
            var radius = Math.Max(
                Distance(cx, cy, cz, a0x, a0y, a0z),
                Math.Max(Distance(cx, cy, cz, a1x, a1y, a1z), Distance(cx, cy, cz, a2x, a2y, a2z)));

            Transforms.TransformPointInto(invB, cx, cy, cz, out var lx, out var ly, out var lz);
            var localSphere = new Frame(lx, ly, lz);
            bvhB.GetPotentialTriangles(localSphere, radius, scratch.TriangleHits);

            var a0 = new Frame(a0x, a0y, a0z);
            var a1 = new Frame(a1x, a1y, a1z);
            var a2 = new Frame(a2x, a2y, a2z);

            foreach (var oTri in scratch.TriangleHits)
            {
                var ob = oTri * 3;
                if (ob + 2 >= indicesB.Count) continue;
                TransformVertex(worldMB, vertsB, indicesB[ob], out var b0x, out var b0y, out var b0z);
                TransformVertex(worldMB, vertsB, indicesB[ob + 1], out var b1x, out var b1y, out var b1z);
                TransformVertex(worldMB, vertsB, indicesB[ob + 2], out var b2x, out var b2y, out var b2z);
                if (TriangleCollision.TriangleTriangleOverlap(
                        a0, a1, a2, Frame.Identity,
                        new Frame(b0x, b0y, b0z), new Frame(b1x, b1y, b1z), new Frame(b2x, b2y, b2z),
                        Frame.Identity))
                    return true;
            }
        }

        return false;
    }

    internal static double MeshEnvelopeRadius(CollisionObject mesh)
    {
        if (mesh.MeshAabbMin is null || mesh.MeshAabbMax is null) return 0.01;
        var dx = mesh.MeshAabbMax[0] - mesh.MeshAabbMin[0];
        var dy = mesh.MeshAabbMax[1] - mesh.MeshAabbMin[1];
        var dz = mesh.MeshAabbMax[2] - mesh.MeshAabbMin[2];
        return 0.5 * Math.Sqrt(dx * dx + dy * dy + dz * dz);
    }

    internal static void MeshEnvelopeCenterLocal(CollisionObject mesh, out double x, out double y, out double z)
    {
        if (mesh.MeshAabbMin is null || mesh.MeshAabbMax is null)
        {
            x = y = z = 0;
            return;
        }
        x = 0.5 * (mesh.MeshAabbMin[0] + mesh.MeshAabbMax[0]);
        y = 0.5 * (mesh.MeshAabbMin[1] + mesh.MeshAabbMax[1]);
        z = 0.5 * (mesh.MeshAabbMin[2] + mesh.MeshAabbMax[2]);
    }

    internal static bool EnvelopeMayHit(
        CollisionObject local,
        double[] worldM,
        double envelopeRadius,
        CollisionObject obstacle,
        Dictionary<int, BvhNode> bvhCache,
        CollisionQueryScratch scratch)
    {
        if (local.Shape == CollisionShape.Mesh)
        {
            MeshEnvelopeCenterLocal(local, out var lx, out var ly, out var lz);
            Transforms.TransformPointInto(worldM, lx, ly, lz, out var wx, out var wy, out var wz);
            return SphereIntersectsObject(new Frame(wx, wy, wz), envelopeRadius, obstacle, bvhCache, scratch);
        }

        // worldM already includes local pose — sphere at frame origin with conservative radius
        var frame = Transforms.ToFrame(worldM);
        return SphereIntersectsObject(frame, envelopeRadius, obstacle, bvhCache, scratch);
    }

    internal static IEnumerable<(Frame center, double radius)> SampleCapsule(CollisionObject capsule, int samples = 5)
    {
        var r = capsule.ExtentX;
        var halfLen = capsule.ExtentY;
        var m = Transforms.FromFrame(capsule.Pose);
        for (var s = 0; s <= samples; s++)
        {
            var t = (double)s / samples;
            var z = -halfLen + t * (2 * halfLen);
            var p = Transforms.TransformPoint(m, 0.0, 0.0, z);
            yield return (new Frame(p[0], p[1], p[2]), r);
        }
    }

    private static bool LocalMeshIntersectsObject(
        CollisionObject mesh,
        double[] worldM,
        CollisionObject obstacle,
        Dictionary<int, BvhNode> bvhCache,
        CollisionQueryScratch scratch)
    {
        if (mesh.MeshVertices is null || mesh.MeshIndices is null) return false;

        TransformLocalAabbToWorld(mesh, worldM, scratch.WorldAabbMin, scratch.WorldAabbMax);
        if (!WorldAabbMayHitObstacle(scratch.WorldAabbMin, scratch.WorldAabbMax, obstacle))
            return false;

        if (obstacle.Shape == CollisionShape.Mesh &&
            obstacle.MeshVertices is not null &&
            obstacle.MeshIndices is not null &&
            TryGetMeshBvh(bvhCache, obstacle, out var obstacleBvh))
        {
            return LocalMeshIntersectsMesh(mesh, worldM, obstacle, obstacleBvh, scratch);
        }

        // Primitive obstacles: exact per-triangle narrow phase (no vertex-sphere sampling).
        return LocalMeshIntersectsPrimitive(mesh, worldM, obstacle);
    }

    private static bool LocalMeshIntersectsPrimitive(CollisionObject mesh, double[] worldM, CollisionObject obstacle)
    {
        var verts = mesh.MeshVertices!;
        var idx = mesh.MeshIndices!;
        switch (obstacle.Shape)
        {
            case CollisionShape.Plane:
            {
                // Polyhedron vs half-space: any vertex strictly on the occupied side.
                var pm = Transforms.FromFrame(obstacle.Pose);
                double nx = pm[0], ny = pm[4], nz = pm[8];
                foreach (var v in verts)
                {
                    Transforms.TransformPointInto(worldM, v[0], v[1], v[2], out var wx, out var wy, out var wz);
                    var signed = (wx - obstacle.Pose.X) * nx + (wy - obstacle.Pose.Y) * ny + (wz - obstacle.Pose.Z) * nz;
                    if (signed < 0) return true;
                }
                return false;
            }
            case CollisionShape.Box:
            {
                var toBox = Transforms.Multiply(Transforms.Inverse(Transforms.FromFrame(obstacle.Pose)), worldM);
                double hx = obstacle.ExtentX, hy = obstacle.ExtentY, hz = obstacle.ExtentZ;
                for (var t = 0; t + 2 < idx.Count; t += 3)
                {
                    TransformVertex(toBox, verts, idx[t], out var ax, out var ay, out var az);
                    TransformVertex(toBox, verts, idx[t + 1], out var bx, out var by, out var bz);
                    TransformVertex(toBox, verts, idx[t + 2], out var cx, out var cy, out var cz);
                    if (ExactNarrowPhase.TriangleAabbLocal(ax, ay, az, bx, by, bz, cx, cy, cz, hx, hy, hz))
                        return true;
                }
                return false;
            }
            case CollisionShape.Sphere:
                return MeshHitsSingleSphereLocal(verts, idx, worldM, obstacle.Pose, obstacle.ExtentX);
            case CollisionShape.Capsule:
            {
                // Exact: capsule axis segment vs each triangle (mesh-local), distance ≤ radius; OR legacy sphere chain.
                CapsuleSegment(obstacle, out var px, out var py, out var pz, out var qx, out var qy, out var qz);
                var inv = Transforms.Inverse(worldM);
                Transforms.TransformPointInto(inv, px, py, pz, out var lpx, out var lpy, out var lpz);
                Transforms.TransformPointInto(inv, qx, qy, qz, out var lqx, out var lqy, out var lqz);
                if (SegmentHitsTriangles(lpx, lpy, lpz, lqx, lqy, lqz, obstacle.ExtentX, verts, idx, null)) return true;
                return MeshHitsSpheresLocal(verts, idx, worldM,
                    SampleCapsule(obstacle, ExactNarrowPhase.DenseCapsuleSamples(obstacle.ExtentX, obstacle.ExtentY)));
            }
            default:
                return false;
        }
    }

    private static bool MeshHitsSingleSphereLocal(
        List<double[]> verts, List<int> idx, double[] worldM, Frame center, double radius)
    {
        var inv = Transforms.Inverse(worldM);
        Transforms.TransformPointInto(inv, center.X, center.Y, center.Z, out var px, out var py, out var pz);
        var r2 = radius * radius;
        // Read the current lists on each query; never retain their storage or cache derived bounds here.
        var vertices = CollectionsMarshal.AsSpan(verts);
        var indices = CollectionsMarshal.AsSpan(idx);
        for (var t = 0; t + 2 < indices.Length; t += 3)
        {
            var a = vertices[indices[t]];
            var b = vertices[indices[t + 1]];
            var c = vertices[indices[t + 2]];
            if (ExactNarrowPhase.PointTriangleDistanceSq(px, py, pz, a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]) <= r2)
                return true;
        }
        return false;
    }

    private static bool MeshHitsSpheresLocal(
        List<double[]> verts, List<int> idx, double[] worldM, IEnumerable<(Frame center, double radius)> spheres)
    {
        var inv = Transforms.Inverse(worldM);
        foreach (var (c, r) in spheres)
        {
            Transforms.TransformPointInto(inv, c.X, c.Y, c.Z, out var px, out var py, out var pz);
            var r2 = r * r;
            for (var t = 0; t + 2 < idx.Count; t += 3)
            {
                var a = verts[idx[t]]; var b = verts[idx[t + 1]]; var d = verts[idx[t + 2]];
                if (ExactNarrowPhase.PointTriangleDistanceSq(px, py, pz, a[0], a[1], a[2], b[0], b[1], b[2], d[0], d[1], d[2]) <= r2)
                    return true;
            }
        }
        return false;
    }

    /// <summary>Box (world pose) vs triangle mesh obstacle: BVH cull then exact triangle–OBB SAT.</summary>
    private static bool BoxMeshOverlap(
        CollisionObject box, double[] boxM, CollisionObject mesh, Dictionary<int, BvhNode> bvhCache, CollisionQueryScratch? scratch)
    {
        if (mesh.MeshVertices is null || mesh.MeshIndices is null) return false;
        if (!TryGetMeshBvh(bvhCache, mesh, out var bvh)) return false;
        var meshM = Transforms.FromFrame(mesh.Pose);
        var invMesh = Transforms.Inverse(meshM);
        Transforms.TransformPointInto(invMesh, boxM[3], boxM[7], boxM[11], out var lx, out var ly, out var lz);
        double hx = box.ExtentX, hy = box.ExtentY, hz = box.ExtentZ;
        var rad = Math.Sqrt(hx * hx + hy * hy + hz * hz);
        var local = new Frame(lx, ly, lz);
        if (!bvh.OverlapsSphere(local, rad)) return false;
        scratch ??= new CollisionQueryScratch();
        bvh.GetPotentialTriangles(local, rad, scratch.TriangleHits);
        var toBox = Transforms.Multiply(Transforms.Inverse(boxM), meshM);
        var verts = mesh.MeshVertices;
        var idx = mesh.MeshIndices;
        foreach (var tri in scratch.TriangleHits)
        {
            var b = tri * 3;
            if (b + 2 >= idx.Count) continue;
            TransformVertex(toBox, verts, idx[b], out var ax, out var ay, out var az);
            TransformVertex(toBox, verts, idx[b + 1], out var bx, out var by, out var bz);
            TransformVertex(toBox, verts, idx[b + 2], out var cx, out var cy, out var cz);
            if (ExactNarrowPhase.TriangleAabbLocal(ax, ay, az, bx, by, bz, cx, cy, cz, hx, hy, hz))
                return true;
        }
        return false;
    }

    private static bool LocalMeshIntersectsMesh(
        CollisionObject robot,
        double[] robotWorldM,
        CollisionObject obstacle,
        BvhNode obstacleBvh,
        CollisionQueryScratch scratch)
    {
        var robotIndices = robot.MeshIndices!;
        var robotVerts = robot.MeshVertices!;
        var obsVerts = obstacle.MeshVertices!;
        var obsIndices = obstacle.MeshIndices!;
        var invObs = Transforms.Inverse(Transforms.FromFrame(obstacle.Pose));

        for (var tri = 0; tri < robotIndices.Count / 3; tri++)
        {
            var bi = tri * 3;
            TransformVertex(robotWorldM, robotVerts, robotIndices[bi], out var a0x, out var a0y, out var a0z);
            TransformVertex(robotWorldM, robotVerts, robotIndices[bi + 1], out var a1x, out var a1y, out var a1z);
            TransformVertex(robotWorldM, robotVerts, robotIndices[bi + 2], out var a2x, out var a2y, out var a2z);

            var cx = (a0x + a1x + a2x) / 3;
            var cy = (a0y + a1y + a2y) / 3;
            var cz = (a0z + a1z + a2z) / 3;
            var radius = Math.Max(
                Distance(cx, cy, cz, a0x, a0y, a0z),
                Math.Max(Distance(cx, cy, cz, a1x, a1y, a1z), Distance(cx, cy, cz, a2x, a2y, a2z)));

            Transforms.TransformPointInto(invObs, cx, cy, cz, out var lx, out var ly, out var lz);
            obstacleBvh.GetPotentialTriangles(new Frame(lx, ly, lz), radius, scratch.TriangleHits);

            var a0 = new Frame(a0x, a0y, a0z);
            var a1 = new Frame(a1x, a1y, a1z);
            var a2 = new Frame(a2x, a2y, a2z);

            foreach (var oTri in scratch.TriangleHits)
            {
                var ob = oTri * 3;
                if (ob + 2 >= obsIndices.Count) continue;
                var b0 = Vertex(obsVerts, obsIndices[ob]);
                var b1 = Vertex(obsVerts, obsIndices[ob + 1]);
                var b2 = Vertex(obsVerts, obsIndices[ob + 2]);
                if (TriangleCollision.TriangleTriangleOverlap(a0, a1, a2, Frame.Identity, b0, b1, b2, obstacle.Pose))
                    return true;
            }
        }

        return false;
    }

    private static bool MeshIntersectsObject(
        CollisionObject mesh,
        CollisionObject obstacle,
        Dictionary<int, BvhNode> bvhCache,
        CollisionQueryScratch? scratch)
    {
        if (mesh.MeshVertices is null || mesh.MeshIndices is null) return false;
        scratch ??= new CollisionQueryScratch();

        // Verts already in mesh.Pose frame (identity or world). Use FromFrame(pose) as worldM.
        var worldM = Transforms.FromFrame(mesh.Pose);
        // If pose is Identity and verts are world-space (legacy TransformVertices path), Pose=Identity works.
        // If Mesh() was created with worldFrame pose + local verts (new Transform), worldM applies pose.
        return LocalMeshIntersectsObject(mesh, worldM, obstacle, bvhCache, scratch);
    }

    /// <summary>
    /// Capsule vs object: exact segment-distance test against the true capsule (swept sphere), OR-ed with the legacy
    /// sphere-chain test so the verdict is never less conservative than before (the chain lies inside the capsule).
    /// </summary>
    private static bool CapsuleIntersectsObject(
        CollisionObject capsule, CollisionObject obstacle, Dictionary<int, BvhNode> bvhCache, CollisionQueryScratch? scratch)
    {
        if (CapsuleIntersectsObjectExact(capsule, obstacle, bvhCache, scratch)) return true;
        foreach (var (center, radius) in SampleCapsule(capsule, ExactNarrowPhase.DenseCapsuleSamples(capsule.ExtentX, capsule.ExtentY)))
            if (SphereIntersectsObjectLegacy(center, radius, obstacle, bvhCache, scratch))
                return true;
        return false;
    }

    /// <summary>World endpoints of a capsule's axis segment (local ±Z half-length).</summary>
    internal static void CapsuleSegment(CollisionObject c, out double px, out double py, out double pz, out double qx, out double qy, out double qz)
    {
        var m = Transforms.FromFrame(c.Pose);
        Transforms.TransformPointInto(m, 0, 0, -c.ExtentY, out px, out py, out pz);
        Transforms.TransformPointInto(m, 0, 0, c.ExtentY, out qx, out qy, out qz);
    }

    internal static bool CapsuleIntersectsObjectExact(
        CollisionObject capsule, CollisionObject obj, Dictionary<int, BvhNode> bvhCache, CollisionQueryScratch? scratch)
    {
        CapsuleSegment(capsule, out var px, out var py, out var pz, out var qx, out var qy, out var qz);
        var r = capsule.ExtentX;
        switch (obj.Shape)
        {
            case CollisionShape.Sphere:
            {
                var rr = r + obj.ExtentX;
                return SegmentDistance.PointSegmentSq(obj.Pose.X, obj.Pose.Y, obj.Pose.Z, px, py, pz, qx, qy, qz) < rr * rr;
            }
            case CollisionShape.Capsule:
            {
                CapsuleSegment(obj, out var ax, out var ay, out var az, out var bx, out var by, out var bz);
                var rr = r + obj.ExtentX;
                return SegmentDistance.SegmentSegmentSq(px, py, pz, qx, qy, qz, ax, ay, az, bx, by, bz) < rr * rr;
            }
            case CollisionShape.Box:
                return SegmentBoxDistanceSq(px, py, pz, qx, qy, qz, obj) < r * r;
            case CollisionShape.Plane:
            {
                var m = Transforms.FromFrame(obj.Pose);
                double nx = m[0], ny = m[4], nz = m[8];
                var sp = (px - obj.Pose.X) * nx + (py - obj.Pose.Y) * ny + (pz - obj.Pose.Z) * nz;
                var sq = (qx - obj.Pose.X) * nx + (qy - obj.Pose.Y) * ny + (qz - obj.Pose.Z) * nz;
                return Math.Min(sp, sq) < r;
            }
            case CollisionShape.Mesh:
            {
                if (obj.MeshVertices is null || obj.MeshIndices is null) return false;
                if (!TryGetMeshBvh(bvhCache, obj, out var bvh)) return false;
                var inv = Transforms.Inverse(Transforms.FromFrame(obj.Pose));
                Transforms.TransformPointInto(inv, px, py, pz, out var lpx, out var lpy, out var lpz);
                Transforms.TransformPointInto(inv, qx, qy, qz, out var lqx, out var lqy, out var lqz);
                scratch ??= new CollisionQueryScratch();
                var mid = new Frame(0.5 * (lpx + lqx), 0.5 * (lpy + lqy), 0.5 * (lpz + lqz));
                bvh.GetPotentialTriangles(mid, capsule.ExtentY + r + 1e-9, scratch.TriangleHits);
                return SegmentHitsTriangles(lpx, lpy, lpz, lqx, lqy, lqz, r, obj.MeshVertices, obj.MeshIndices, scratch.TriangleHits);
            }
            default:
                return false;
        }
    }

    private static bool SegmentHitsTriangles(double px, double py, double pz, double qx, double qy, double qz, double r,
        List<double[]> verts, List<int> idx, List<int>? tris)
    {
        var r2 = r * r;
        var n = tris?.Count ?? idx.Count / 3;
        for (var k = 0; k < n; k++)
        {
            var t = (tris is null ? k : tris[k]) * 3;
            if (t + 2 >= idx.Count) continue;
            var a = verts[idx[t]]; var b = verts[idx[t + 1]]; var c = verts[idx[t + 2]];
            if (ExactNarrowPhase.SegmentTriangleDistanceSq(px, py, pz, qx, qy, qz, a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]) <= r2)
                return true;
        }
        return false;
    }

    private static double SegmentBoxDistanceSq(double px, double py, double pz, double qx, double qy, double qz, CollisionObject box)
    {
        var inv = Transforms.Inverse(Transforms.FromFrame(box.Pose));
        Transforms.TransformPointInto(inv, px, py, pz, out var lpx, out var lpy, out var lpz);
        Transforms.TransformPointInto(inv, qx, qy, qz, out var lqx, out var lqy, out var lqz);
        return ExactNarrowPhase.SegmentAabbDistanceSqLocal(lpx, lpy, lpz, lqx, lqy, lqz, box.ExtentX, box.ExtentY, box.ExtentZ);
    }

    /// <summary>Pre-fix sphere test (capsule obstacles as a sphere chain); used only inside the OR-ed legacy term.</summary>
    private static bool SphereIntersectsObjectLegacy(
        Frame center, double radius, CollisionObject obj, Dictionary<int, BvhNode> bvhCache, CollisionQueryScratch? scratch)
    {
        if (obj.Shape != CollisionShape.Capsule) return SphereIntersectsObject(center, radius, obj, bvhCache, scratch);
        foreach (var (c, r) in SampleCapsule(obj, ExactNarrowPhase.DenseCapsuleSamples(obj.ExtentX, obj.ExtentY)))
            if (SphereSphereOverlap(center, radius, c, r)) return true;
        return false;
    }

    private static bool SphereIntersectsObject(
        Frame center, double radius, CollisionObject obj, Dictionary<int, BvhNode> bvhCache, CollisionQueryScratch? scratch) =>
        obj.Shape switch
        {
            CollisionShape.Sphere => SphereSphereOverlap(center, radius, obj.Pose, obj.ExtentX),
            CollisionShape.Box => SphereBoxOverlap(center, radius, obj),
            CollisionShape.Capsule => CapsuleIntersectsObject(obj, CollisionObject.Sphere("_", center, radius), bvhCache, scratch),
            CollisionShape.Mesh => SphereMeshOverlap(center, radius, obj, bvhCache, scratch),
            CollisionShape.Plane => SpherePlaneOverlap(center, radius, obj),
            _ => false
        };

    /// <summary>Half-space: Motus local +X is free. Collide when signed distance &lt; radius.</summary>
    private static bool SpherePlaneOverlap(Frame center, double radius, CollisionObject plane)
    {
        var m = Transforms.FromFrame(plane.Pose);
        var nx = m[0]; var ny = m[4]; var nz = m[8];
        var signed = (center.X - plane.Pose.X) * nx + (center.Y - plane.Pose.Y) * ny + (center.Z - plane.Pose.Z) * nz;
        return signed < radius;
    }

    private static bool BoxPlaneOverlap(CollisionObject box, CollisionObject plane)
    {
        var hx = box.ExtentX; var hy = box.ExtentY; var hz = box.ExtentZ;
        var boxM = Transforms.FromFrame(box.Pose);
        Span<(double x, double y, double z)> corners =
        [
            (-hx, -hy, -hz), (hx, -hy, -hz), (-hx, hy, -hz), (hx, hy, -hz),
            (-hx, -hy, hz), (hx, -hy, hz), (-hx, hy, hz), (hx, hy, hz)
        ];
        foreach (var (ox, oy, oz) in corners)
        {
            var w = Transforms.TransformPoint(boxM, ox, oy, oz);
            if (SpherePlaneOverlap(new Frame(w[0], w[1], w[2]), 0, plane))
                return true;
        }
        return false;
    }

    private static bool BoxIntersectsObject(
        CollisionObject box, CollisionObject obstacle, Dictionary<int, BvhNode> bvhCache, CollisionQueryScratch? scratch)
    {
        // O(1) for plane: box vs half-space via 8 corners (still tiny)
        if (obstacle.Shape == CollisionShape.Plane)
            return BoxPlaneOverlap(box, obstacle);

        // Exact narrow phase (previously a corner/centre sphere cloud that over-reported by up to the
        // largest half-extent — a 7 cm tube "hit" things 3.6 cm away).
        var boxM = Transforms.FromFrame(box.Pose);
        switch (obstacle.Shape)
        {
            case CollisionShape.Box:
                return ExactNarrowPhase.ObbObb(
                    boxM, box.ExtentX, box.ExtentY, box.ExtentZ,
                    Transforms.FromFrame(obstacle.Pose), obstacle.ExtentX, obstacle.ExtentY, obstacle.ExtentZ);
            case CollisionShape.Sphere:
                return SphereBoxOverlap(obstacle.Pose, obstacle.ExtentX, box);
            case CollisionShape.Capsule:
                if (CapsuleIntersectsObjectExact(obstacle, box, bvhCache, scratch)) return true;
                foreach (var (c, r) in SampleCapsule(obstacle, ExactNarrowPhase.DenseCapsuleSamples(obstacle.ExtentX, obstacle.ExtentY)))
                    if (SphereBoxOverlap(c, r, box)) return true;
                return false;
            case CollisionShape.Mesh:
                return BoxMeshOverlap(box, boxM, obstacle, bvhCache, scratch);
            default:
                return false;
        }
    }

    private static bool SphereMeshOverlap(
        Frame linkCenter, double linkRadius, CollisionObject mesh, Dictionary<int, BvhNode> bvhCache, CollisionQueryScratch? scratch)
    {
        if (!TryGetMeshBvh(bvhCache, mesh, out var bvh))
            return SphereAabbOverlap(linkCenter, linkRadius, mesh);

        var localSphere = TriangleCollision.SphereInTriangleFrame(linkCenter, mesh.Pose, out var normal);
        if (!bvh.OverlapsSphere(localSphere, linkRadius)) return false;

        if (mesh.MeshIndices is null || mesh.MeshVertices is null) return false;
        scratch ??= new CollisionQueryScratch();
        bvh.GetPotentialTriangles(localSphere, linkRadius, scratch.TriangleHits);
        foreach (var triIdx in scratch.TriangleHits)
        {
            var baseIdx = triIdx * 3;
            if (baseIdx + 2 >= mesh.MeshIndices.Count) continue;
            var v0 = Vertex(mesh.MeshVertices, mesh.MeshIndices[baseIdx]);
            var v1 = Vertex(mesh.MeshVertices, mesh.MeshIndices[baseIdx + 1]);
            var v2 = Vertex(mesh.MeshVertices, mesh.MeshIndices[baseIdx + 2]);
            if (TriangleCollision.SphereTriangleOverlapLocal(localSphere, linkRadius, v0, v1, v2, normal))
                return true;
        }
        return false;
    }

    internal static void TransformLocalAabbToWorld(CollisionObject mesh, double[] worldM, double[] minOut, double[] maxOut)
    {
        if (mesh.MeshAabbMin is null || mesh.MeshAabbMax is null)
        {
            minOut[0] = minOut[1] = minOut[2] = 0;
            maxOut[0] = maxOut[1] = maxOut[2] = 0;
            return;
        }

        var min = mesh.MeshAabbMin;
        var max = mesh.MeshAabbMax;
        minOut[0] = minOut[1] = minOut[2] = double.PositiveInfinity;
        maxOut[0] = maxOut[1] = maxOut[2] = double.NegativeInfinity;

        for (var i = 0; i < 8; i++)
        {
            var x = (i & 1) == 0 ? min[0] : max[0];
            var y = (i & 2) == 0 ? min[1] : max[1];
            var z = (i & 4) == 0 ? min[2] : max[2];
            Transforms.TransformPointInto(worldM, x, y, z, out var wx, out var wy, out var wz);
            if (wx < minOut[0]) minOut[0] = wx;
            if (wy < minOut[1]) minOut[1] = wy;
            if (wz < minOut[2]) minOut[2] = wz;
            if (wx > maxOut[0]) maxOut[0] = wx;
            if (wy > maxOut[1]) maxOut[1] = wy;
            if (wz > maxOut[2]) maxOut[2] = wz;
        }
    }

    internal static bool AabbAabbOverlap(double[] minA, double[] maxA, double[] minB, double[] maxB) =>
        minA[0] <= maxB[0] && maxA[0] >= minB[0] &&
        minA[1] <= maxB[1] && maxA[1] >= minB[1] &&
        minA[2] <= maxB[2] && maxA[2] >= minB[2];

    private static bool WorldAabbMayHitObstacle(double[] min, double[] max, CollisionObject obstacle)
    {
        if (obstacle.Shape == CollisionShape.Mesh &&
            obstacle.MeshAabbMin is not null &&
            obstacle.MeshAabbMax is not null)
        {
            var obsM = Transforms.FromFrame(obstacle.Pose);
            var omin = new double[3];
            var omax = new double[3];
            TransformLocalAabbToWorld(obstacle, obsM, omin, omax);
            return AabbAabbOverlap(min, max, omin, omax);
        }

        if (obstacle.Shape == CollisionShape.Sphere)
        {
            var cx = Math.Clamp(obstacle.Pose.X, min[0], max[0]);
            var cy = Math.Clamp(obstacle.Pose.Y, min[1], max[1]);
            var cz = Math.Clamp(obstacle.Pose.Z, min[2], max[2]);
            var dx = obstacle.Pose.X - cx;
            var dy = obstacle.Pose.Y - cy;
            var dz = obstacle.Pose.Z - cz;
            var r = obstacle.ExtentX;
            return dx * dx + dy * dy + dz * dz <= r * r;
        }

        // Box/capsule: conservative accept (narrowphase decides)
        return true;
    }

    private static void TransformVertex(double[] worldM, List<double[]> verts, int idx, out double x, out double y, out double z)
    {
        var v = verts[idx];
        Transforms.TransformPointInto(worldM, v[0], v[1], v[2], out x, out y, out z);
    }

    private static double Distance(double ax, double ay, double az, double bx, double by, double bz)
    {
        var dx = ax - bx;
        var dy = ay - by;
        var dz = az - bz;
        return Math.Sqrt(dx * dx + dy * dy + dz * dz);
    }

    private static Frame Vertex(List<double[]> vertices, int idx) =>
        new(vertices[idx][0], vertices[idx][1], vertices[idx][2]);

    private static bool SphereAabbOverlap(Frame sphereCenter, double radius, CollisionObject mesh)
    {
        if (mesh.MeshAabbMin is null || mesh.MeshAabbMax is null) return false;
        var local = WorldToLocal(sphereCenter, mesh.Pose);
        var min = mesh.MeshAabbMin; var max = mesh.MeshAabbMax;
        var cx = Math.Clamp(local.X, min[0], max[0]);
        var cy = Math.Clamp(local.Y, min[1], max[1]);
        var cz = Math.Clamp(local.Z, min[2], max[2]);
        var dx = local.X - cx; var dy = local.Y - cy; var dz = local.Z - cz;
        return dx * dx + dy * dy + dz * dz < radius * radius;
    }

    private static bool SphereSphereOverlap(Frame a, double ra, Frame b, double rb)
    {
        var dx = a.X - b.X; var dy = a.Y - b.Y; var dz = a.Z - b.Z;
        var dist = Math.Sqrt(dx * dx + dy * dy + dz * dz);
        return dist < ra + rb;
    }

    private static bool SphereBoxOverlap(Frame center, double radius, CollisionObject box)
    {
        var local = WorldToLocal(center, box.Pose);
        var hx = box.ExtentX; var hy = box.ExtentY; var hz = box.ExtentZ;
        var cx = Math.Clamp(local.X, -hx, hx);
        var cy = Math.Clamp(local.Y, -hy, hy);
        var cz = Math.Clamp(local.Z, -hz, hz);
        var dx = local.X - cx; var dy = local.Y - cy; var dz = local.Z - cz;
        return dx * dx + dy * dy + dz * dz < radius * radius;
    }

    internal static Frame WorldToLocal(Frame point, Frame objectPose)
    {
        Span<double> m = stackalloc double[16];
        Transforms.FromFrameInto(m, objectPose);
        // Evaluate the point against the rows of the rigid inverse without constructing it.
        // Do not rewrite as R^T * (p - t): keep the previous operation order at contacts.
        return new Frame(
            ProjectInverseRow(m, 0, point),
            ProjectInverseRow(m, 1, point),
            ProjectInverseRow(m, 2, point));
    }

    private static double ProjectInverseRow(ReadOnlySpan<double> m, int col, Frame p)
    {
        var a = m[col]; var b = m[col + 4]; var c = m[col + 8];
        var t = -(a * m[3] + b * m[7] + c * m[11]);
        return a * p.X + b * p.Y + c * p.Z + t;
    }

    private static bool TryGetMeshBvh(Dictionary<int, BvhNode> cache, CollisionObject mesh, out BvhNode bvh)
    {
        bvh = null!;
        if (mesh.Shape != CollisionShape.Mesh ||
            mesh.MeshVertices is null ||
            mesh.MeshIndices is null)
            return false;
        var key = CollisionMeshCache.GeometryFingerprint(mesh);
        if (cache.TryGetValue(key, out bvh!))
            return true;
        // Fall back to shared process cache
        bvh = CollisionMeshCache.GetOrBuild(mesh);
        cache[key] = bvh;
        return true;
    }

    private static readonly ConditionalWeakTable<CollisionObject, ConcurrentDictionary<double, CollisionObject>> GrownCache = new();

    /// <summary>
    /// <paramref name="o"/> grown by <paramref name="d"/> metres, for a clearance margin: primitives exactly (box corners
    /// conservatively); meshes by moving each vertex along its normal far enough that every adjacent face plane moves
    /// out by at least d. <paramref name="o"/> itself when d is 0. Cached per object and d (thread-safe), so the same
    /// object comes back for the same input.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">d is not finite or is negative.</exception>
    public static CollisionObject Grow(CollisionObject o, double d)
    {
        if (d == 0)
            return o;
        if (!double.IsFinite(d) || d < 0)
            throw new ArgumentOutOfRangeException(nameof(d), d, "Growth must be a finite value >= 0.");
        return GrownCache.GetValue(o, _ => new()).GetOrAdd(d, dd => GrowCore(o, dd));
    }

    private static CollisionObject GrowCore(CollisionObject o, double d)
    {
        switch (o.Shape)
        {
            case CollisionShape.Sphere: return CollisionObject.Sphere(o.Name, o.Pose, o.ExtentX + d);
            case CollisionShape.Box: return CollisionObject.Box(o.Name, o.Pose, o.ExtentX + d, o.ExtentY + d, o.ExtentZ + d);
            case CollisionShape.Capsule: return CollisionObject.Capsule(o.Name, o.Pose, o.ExtentX + d, o.ExtentY);
            case CollisionShape.Plane:
            {
                var m = Transforms.FromFrame(o.Pose); // free side = local +X
                return CollisionObject.Plane(o.Name, new Frame(o.Pose.X + m[0] * d, o.Pose.Y + m[4] * d, o.Pose.Z + m[8] * d, o.Pose.Qw, o.Pose.Qx, o.Pose.Qy, o.Pose.Qz));
            }
            default:
            {
                var v = o.MeshVertices!; var idx = o.MeshIndices!;
                var faces = new List<int>[v.Count];
                var fn = new List<double[]>();
                for (var i = 0; i + 2 < idx.Count; i += 3)
                {
                    var a = v[idx[i]]; var b = v[idx[i + 1]]; var cc = v[idx[i + 2]];
                    double ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2], wx = cc[0] - a[0], wy = cc[1] - a[1], wz = cc[2] - a[2];
                    double nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx;
                    var l = Math.Sqrt(nx * nx + ny * ny + nz * nz);
                    if (l < 1e-15) continue;
                    fn.Add(new[] { nx / l, ny / l, nz / l });
                    foreach (var j in new[] { idx[i], idx[i + 1], idx[i + 2] }) (faces[j] ??= new()).Add(fn.Count - 1);
                }
                var nv = new List<double[]>(v.Count);
                for (var i = 0; i < v.Count; i++)
                {
                    if (faces[i] is null) { nv.Add(v[i].ToArray()); continue; }
                    double sx = 0, sy = 0, sz = 0;
                    foreach (var f in faces[i]) { sx += fn[f][0]; sy += fn[f][1]; sz += fn[f][2]; }
                    var l = Math.Sqrt(sx * sx + sy * sy + sz * sz);
                    if (l < 1e-12) { nv.Add(v[i].ToArray()); continue; }
                    sx /= l; sy /= l; sz /= l;
                    var minDot = faces[i].Min(f => sx * fn[f][0] + sy * fn[f][1] + sz * fn[f][2]);
                    var s = d / Math.Max(minDot, 1.0 / 3);
                    nv.Add(new[] { v[i][0] + sx * s, v[i][1] + sy * s, v[i][2] + sz * s });
                }
                return CollisionObject.Mesh(o.Name, o.Pose, nv, idx);
            }
        }
    }
}
