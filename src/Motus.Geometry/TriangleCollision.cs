using Motus.Core;

namespace Motus.Geometry;

/// <summary>Separating Axis Theorem (SAT) per-triangle collision detection.</summary>
public static class TriangleCollision
{
    /// <summary>Test sphere-triangle overlap using simplified SAT (face + vertex axes).</summary>
    public static bool SphereTriangleOverlap(
        Frame sphereCenter, double sphereRadius,
        Frame v0, Frame v1, Frame v2, Frame triFrame)
    {
        // PONYTAIL: Transform sphere center to triangle local space
        var localSphereCenter = Transforms.ToFrame(
            Transforms.Multiply(Transforms.Inverse(Transforms.FromFrame(triFrame)),
                              Transforms.FromFrame(sphereCenter)));

        // PONYTAIL: Test axis 1: Triangle face normal
        var normal = ComputeTriangleNormal(triFrame);
        if (!ProjectAndTestOverlap(localSphereCenter, sphereRadius, v0, v1, v2, normal))
            return false;

        // PONYTAIL: Test axes 2-4: Sphere center to triangle vertices
        var axis0 = new double[] { v0.X - localSphereCenter.X, v0.Y - localSphereCenter.Y, v0.Z - localSphereCenter.Z };
        Normalize(axis0);
        if (!ProjectAndTestOverlap(localSphereCenter, sphereRadius, v0, v1, v2, axis0))
            return false;

        var axis1 = new double[] { v1.X - localSphereCenter.X, v1.Y - localSphereCenter.Y, v1.Z - localSphereCenter.Z };
        Normalize(axis1);
        if (!ProjectAndTestOverlap(localSphereCenter, sphereRadius, v0, v1, v2, axis1))
            return false;

        var axis2 = new double[] { v2.X - localSphereCenter.X, v2.Y - localSphereCenter.Y, v2.Z - localSphereCenter.Z };
        Normalize(axis2);
        if (!ProjectAndTestOverlap(localSphereCenter, sphereRadius, v0, v1, v2, axis2))
            return false;

        return true;  // All axes overlap - collision
    }

    /// <summary>Test triangle-triangle overlap using the triangle SAT axes.</summary>
    public static bool TriangleTriangleOverlap(
        Frame a0, Frame a1, Frame a2, Frame frameA,
        Frame b0, Frame b1, Frame b2, Frame frameB)
    {
        // Vertices contribute only position. Compose their translation column in the same
        // order as the general 4x4 product, using one frame matrix per triangle.
        Span<double> matrix = stackalloc double[16];
        Transforms.FromFrameInto(matrix, frameA);
        var a = new Triangle(WorldPosition(a0, matrix), WorldPosition(a1, matrix), WorldPosition(a2, matrix));
        Transforms.FromFrameInto(matrix, frameB);
        var b = new Triangle(WorldPosition(b0, matrix), WorldPosition(b1, matrix), WorldPosition(b2, matrix));

        // Keep the existing six face axes, edge order, normalisation and inclusive contact
        // semantics. Testing each axis as it is generated lets separated pairs exit early.
        if (!FaceAxesOverlap(a, a, b) || !FaceAxesOverlap(b, a, b))
            return false;

        Span<Vec3> edgesA = stackalloc Vec3[3] { Sub(a.V1, a.V0), Sub(a.V2, a.V1), Sub(a.V0, a.V2) };
        Span<Vec3> edgesB = stackalloc Vec3[3] { Sub(b.V1, b.V0), Sub(b.V2, b.V1), Sub(b.V0, b.V2) };
        foreach (var ea in edgesA)
        {
            foreach (var eb in edgesB)
            {
                var axis = Cross(ea, eb);
                var length = axis.Length;
                if (length > AxisTolerance && !AxisOverlaps(ScaleDown(axis, length), a, b))
                    return false;
            }
        }
        return true;
    }

    private const double AxisTolerance = 1e-10;
    private readonly record struct Triangle(Vec3 V0, Vec3 V1, Vec3 V2);

    private static bool FaceAxesOverlap(in Triangle face, in Triangle a, in Triangle b) =>
        AxisOverlaps(Normalized(Cross(Sub(face.V0, face.V1), Sub(face.V2, face.V1))), a, b) &&
        AxisOverlaps(Normalized(Cross(Sub(face.V1, face.V2), Sub(face.V0, face.V2))), a, b) &&
        AxisOverlaps(Normalized(Cross(Sub(face.V2, face.V0), Sub(face.V1, face.V0))), a, b);

    private static bool AxisOverlaps(Vec3 axis, in Triangle a, in Triangle b)
    {
        var a0 = Dot(a.V0, axis); var a1 = Dot(a.V1, axis); var a2 = Dot(a.V2, axis);
        var aMin = Math.Min(a0, Math.Min(a1, a2));
        var aMax = Math.Max(a0, Math.Max(a1, a2));
        var b0 = Dot(b.V0, axis); var b1 = Dot(b.V1, axis); var b2 = Dot(b.V2, axis);
        var bMin = Math.Min(b0, Math.Min(b1, b2));
        var bMax = Math.Max(b0, Math.Max(b1, b2));
        return !(aMax < bMin || bMax < aMin);
    }

    private static Vec3 WorldPosition(Frame p, ReadOnlySpan<double> m) => new(
        TranslationColumn(m, 0, p), TranslationColumn(m, 4, p), TranslationColumn(m, 8, p));

    private static double TranslationColumn(ReadOnlySpan<double> m, int offset, Frame p)
    {
        var sum = 0.0;
        sum += m[offset] * p.X;
        sum += m[offset + 1] * p.Y;
        sum += m[offset + 2] * p.Z;
        sum += m[offset + 3];
        return sum;
    }

    private static Vec3 Sub(Vec3 a, Vec3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    private static double Dot(Vec3 a, Vec3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
    private static Vec3 Cross(Vec3 a, Vec3 b) => new(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
    private static Vec3 ScaleDown(Vec3 axis, double length) => new(axis.X / length, axis.Y / length, axis.Z / length);
    private static Vec3 Normalized(Vec3 axis)
    {
        var length = axis.Length;
        return length > AxisTolerance ? ScaleDown(axis, length) : axis;
    }

    private static bool ProjectAndTestOverlap(
        Frame sphereCenter, double sphereRadius,
        Frame v0, Frame v1, Frame v2, double[] axis)
    {
        // PONYTAIL: Project triangle vertices to axis
        var projV0 = Dot(v0, axis);
        var projV1 = Dot(v1, axis);
        var projV2 = Dot(v2, axis);

        // PONYTAIL: Triangle min and max on axis
        var triMin = Math.Min(projV0, Math.Min(projV1, projV2));
        var triMax = Math.Max(projV0, Math.Max(projV1, projV2));

        // PONYTAIL: Project sphere to axis (point projection ± radius)
        var projSphere = Dot(sphereCenter, axis);
        var sphereMin = projSphere - sphereRadius;
        var sphereMax = projSphere + sphereRadius;

        // PONYTAIL: Check for interval overlap
        return !(sphereMax < triMin || triMax < sphereMin);
    }

    private static double[] ComputeTriangleNormal(Frame triFrame)
    {
        // PONYTAIL: Normal from frame Z axis (simplified - assumes pose Z is normal)
        var m = Transforms.FromFrame(triFrame);
        return new[] { m[2], m[6], m[10] };  // Z column
    }

    private static double Dot(Frame f, double[] axis)
    {
        return f.X * axis[0] + f.Y * axis[1] + f.Z * axis[2];
    }

    private static void Normalize(double[] v)
    {
        var len = Math.Sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        if (len > 1e-10)
        {
            v[0] /= len;
            v[1] /= len;
            v[2] /= len;
        }
    }
}
