using System.Runtime.InteropServices;
using System.Runtime.Intrinsics;
using Motus.Core;

namespace Motus.Geometry;

public static class Transforms
{
    public static double[] Identity() =>
        [1, 0, 0, 0,
         0, 1, 0, 0,
         0, 0, 1, 0,
         0, 0, 0, 1];

    public static void IdentityInto(double[] m)
    {
        m[0] = 1; m[1] = 0; m[2] = 0; m[3] = 0;
        m[4] = 0; m[5] = 1; m[6] = 0; m[7] = 0;
        m[8] = 0; m[9] = 0; m[10] = 1; m[11] = 0;
        m[12] = 0; m[13] = 0; m[14] = 0; m[15] = 1;
    }

    public static double[] FromDh(double theta, double d, double a, double alpha)
    {
        var m = new double[16];
        FromDhInto(m, theta, d, a, alpha);
        return m;
    }

    public static void FromDhInto(double[] m, double theta, double d, double a, double alpha)
    {
        var ct = Math.Cos(theta);
        var st = Math.Sin(theta);
        var ca = Math.Cos(alpha);
        var sa = Math.Sin(alpha);
        m[0] = ct; m[1] = -st * ca; m[2] = st * sa; m[3] = a * ct;
        m[4] = st; m[5] = ct * ca; m[6] = -ct * sa; m[7] = a * st;
        m[8] = 0; m[9] = sa; m[10] = ca; m[11] = d;
        m[12] = 0; m[13] = 0; m[14] = 0; m[15] = 1;
    }

    public static void MultiplyInto(double[] dest, double[] a, double[] b)
    {
        if (Vector256.IsHardwareAccelerated && dest.Length >= 16 && a.Length >= 16 && b.Length >= 16 &&
            !ReferenceEquals(dest, a) && !ReferenceEquals(dest, b))
        {
            // Four output columns per vector. Keep separate multiply/add instructions and
            // exactly the scalar accumulation order, including the first addition to zero.
            ref var right = ref MemoryMarshal.GetArrayDataReference(b);
            ref var output = ref MemoryMarshal.GetArrayDataReference(dest);
            var b0 = Vector256.LoadUnsafe(ref right);
            var b1 = Vector256.LoadUnsafe(ref right, 4);
            var b2 = Vector256.LoadUnsafe(ref right, 8);
            var b3 = Vector256.LoadUnsafe(ref right, 12);
            for (var row = 0; row < 16; row += 4)
            {
                var sum = Vector256<double>.Zero;
                sum += Vector256.Create(a[row]) * b0;
                sum += Vector256.Create(a[row + 1]) * b1;
                sum += Vector256.Create(a[row + 2]) * b2;
                sum += Vector256.Create(a[row + 3]) * b3;
                sum.StoreUnsafe(ref output, (nuint)row);
            }
            return;
        }

        for (var row = 0; row < 4; row++)
        {
            for (var col = 0; col < 4; col++)
            {
                var sum = 0.0;
                for (var k = 0; k < 4; k++)
                    sum += a[row * 4 + k] * b[k * 4 + col];
                dest[row * 4 + col] = sum;
            }
        }
    }

    public static double[] Multiply(double[] a, double[] b)
    {
        var r = new double[16];
        MultiplyInto(r, a, b);
        return r;
    }

    public static double[] TransformPoint(double[] m, double x, double y, double z)
    {
        TransformPointInto(m, x, y, z, out var ox, out var oy, out var oz);
        return [ox, oy, oz, 1];
    }

    public static void TransformPointInto(double[] m, double x, double y, double z, out double ox, out double oy, out double oz)
    {
        ox = m[0] * x + m[1] * y + m[2] * z + m[3];
        oy = m[4] * x + m[5] * y + m[6] * z + m[7];
        oz = m[8] * x + m[9] * y + m[10] * z + m[11];
    }

    public static double[] FromFrame(Frame frame)
    {
        var m = new double[16];
        FromFrameInto(m, frame);
        return m;
    }

    public static void FromFrameInto(double[] m, Frame frame) => FromFrameInto(m.AsSpan(), frame);

    internal static void FromFrameInto(Span<double> m, Frame frame)
    {
        var q = NormalizeQuat(frame.Qw, frame.Qx, frame.Qy, frame.Qz);
        var (w, x, y, z) = (q.w, q.x, q.y, q.z);
        var xx = x * x; var yy = y * y; var zz = z * z;
        var xy = x * y; var xz = x * z; var yz = y * z;
        var wx = w * x; var wy = w * y; var wz = w * z;
        m[0] = 1 - 2 * (yy + zz); m[1] = 2 * (xy - wz); m[2] = 2 * (xz + wy); m[3] = frame.X;
        m[4] = 2 * (xy + wz); m[5] = 1 - 2 * (xx + zz); m[6] = 2 * (yz - wx); m[7] = frame.Y;
        m[8] = 2 * (xz - wy); m[9] = 2 * (yz + wx); m[10] = 1 - 2 * (xx + yy); m[11] = frame.Z;
        m[12] = 0; m[13] = 0; m[14] = 0; m[15] = 1;
    }

    public static Frame ToFrame(double[] m)
    {
        var trace = m[0] + m[5] + m[10];
        double w, x, y, z;
        if (trace > 0)
        {
            var s = Math.Sqrt(trace + 1) * 2;
            w = 0.25 * s;
            x = (m[9] - m[6]) / s;
            y = (m[2] - m[8]) / s;
            z = (m[4] - m[1]) / s;
        }
        else if (m[0] > m[5] && m[0] > m[10])
        {
            var s = Math.Sqrt(1 + m[0] - m[5] - m[10]) * 2;
            w = (m[9] - m[6]) / s;
            x = 0.25 * s;
            y = (m[1] + m[4]) / s;
            z = (m[2] + m[8]) / s;
        }
        else if (m[5] > m[10])
        {
            var s = Math.Sqrt(1 + m[5] - m[0] - m[10]) * 2;
            w = (m[2] - m[8]) / s;
            x = (m[1] + m[4]) / s;
            y = 0.25 * s;
            z = (m[6] + m[9]) / s;
        }
        else
        {
            var s = Math.Sqrt(1 + m[10] - m[0] - m[5]) * 2;
            w = (m[4] - m[1]) / s;
            x = (m[2] + m[8]) / s;
            y = (m[6] + m[9]) / s;
            z = 0.25 * s;
        }
        var q = NormalizeQuat(w, x, y, z);
        return new Frame(m[3], m[7], m[11], q.w, q.x, q.y, q.z);
    }

    public static (double w, double x, double y, double z) NormalizeQuat(double w, double x, double y, double z)
    {
        var n = Math.Sqrt(w * w + x * x + y * y + z * z);
        if (n < 1e-12) return (1, 0, 0, 0);
        return (w / n, x / n, y / n, z / n);
    }

    public static double[] Inverse(double[] m)
    {
        // Read the transpose directly instead of materializing a second array.
        var tx = m[3]; var ty = m[7]; var tz = m[11];
        return
        [
            m[0], m[4], m[8], -(m[0] * tx + m[4] * ty + m[8] * tz),
            m[1], m[5], m[9], -(m[1] * tx + m[5] * ty + m[9] * tz),
            m[2], m[6], m[10], -(m[2] * tx + m[6] * ty + m[10] * tz),
            0, 0, 0, 1
        ];
    }

    public static double[] FromRpy(double x, double y, double z, double roll, double pitch, double yaw)
    {
        var t = new double[16];
        FromRpyInto(t, x, y, z, roll, pitch, yaw);
        return t;
    }

    public static void FromRpyInto(double[] m, double x, double y, double z, double roll, double pitch, double yaw)
    {
        FromRpyRotationInto(m, roll, pitch, yaw);
        m[3] = x; m[7] = y; m[11] = z;
    }

    public static double[] FromRpyRotation(double roll, double pitch, double yaw)
    {
        var m = new double[16];
        FromRpyRotationInto(m, roll, pitch, yaw);
        return m;
    }

    public static void FromRpyRotationInto(double[] m, double roll, double pitch, double yaw)
    {
        var cr = Math.Cos(roll); var sr = Math.Sin(roll);
        var cp = Math.Cos(pitch); var sp = Math.Sin(pitch);
        var cy = Math.Cos(yaw); var sy = Math.Sin(yaw);
        m[0] = cy * cp; m[1] = cy * sp * sr - sy * cr; m[2] = cy * sp * cr + sy * sr; m[3] = 0;
        m[4] = sy * cp; m[5] = sy * sp * sr + cy * cr; m[6] = sy * sp * cr - cy * sr; m[7] = 0;
        m[8] = -sp; m[9] = cp * sr; m[10] = cp * cr; m[11] = 0;
        m[12] = 0; m[13] = 0; m[14] = 0; m[15] = 1;
    }

    public static double[] FromPrismatic(double ax, double ay, double az, double distance)
    {
        var m = new double[16];
        FromPrismaticInto(m, ax, ay, az, distance);
        return m;
    }

    public static void FromPrismaticInto(double[] m, double ax, double ay, double az, double distance)
    {
        var len = Math.Sqrt(ax * ax + ay * ay + az * az);
        IdentityInto(m);
        if (len < 1e-12) return;
        m[3] = ax / len * distance;
        m[7] = ay / len * distance;
        m[11] = az / len * distance;
    }

    public static double[] FromAxisAngle(double ax, double ay, double az, double theta)
    {
        var m = new double[16];
        FromAxisAngleInto(m, ax, ay, az, theta);
        return m;
    }

    public static void FromAxisAngleInto(double[] m, double ax, double ay, double az, double theta)
    {
        var len = Math.Sqrt(ax * ax + ay * ay + az * az);
        if (len < 1e-12)
        {
            IdentityInto(m);
            return;
        }
        ax /= len; ay /= len; az /= len;
        var c = Math.Cos(theta);
        var s = Math.Sin(theta);
        var t = 1 - c;
        m[0] = t * ax * ax + c; m[1] = t * ax * ay - s * az; m[2] = t * ax * az + s * ay; m[3] = 0;
        m[4] = t * ax * ay + s * az; m[5] = t * ay * ay + c; m[6] = t * ay * az - s * ax; m[7] = 0;
        m[8] = t * ax * az - s * ay; m[9] = t * ay * az + s * ax; m[10] = t * az * az + c; m[11] = 0;
        m[12] = 0; m[13] = 0; m[14] = 0; m[15] = 1;
    }

    public static double Distance(double[] a, double[] b)
    {
        var dx = a[3] - b[3];
        var dy = a[7] - b[7];
        var dz = a[11] - b[11];
        return Math.Sqrt(dx * dx + dy * dy + dz * dz);
    }

    public static double[] TcpFromJoints(IFkSolver fk, IReadOnlyList<double> joints, double[] baseM, double[] toolM) =>
        Multiply(Multiply(baseM, fk.ComputeFlangeTransform(joints)), toolM);

    public static bool TcpMatches(double[] actualM, Frame targetTcp, double posTolMeters, double oriTolRad)
    {
        var dx = actualM[3] - targetTcp.X;
        var dy = actualM[7] - targetTcp.Y;
        var dz = actualM[11] - targetTcp.Z;
        if (dx * dx + dy * dy + dz * dz > posTolMeters * posTolMeters) return false;

        var q = QuaternionFromMatrix(actualM);
        var dot = Math.Abs(q.w * targetTcp.Qw + q.x * targetTcp.Qx + q.y * targetTcp.Qy + q.z * targetTcp.Qz);
        var oriErr = 2 * Math.Acos(Math.Clamp(dot, -1, 1));
        return oriErr <= oriTolRad;
    }

    private static (double w, double x, double y, double z) QuaternionFromMatrix(double[] m)
    {
        var trace = m[0] + m[5] + m[10];
        double w, x, y, z;
        if (trace > 0)
        {
            var s = Math.Sqrt(trace + 1) * 2;
            w = 0.25 * s;
            x = (m[9] - m[6]) / s;
            y = (m[2] - m[8]) / s;
            z = (m[4] - m[1]) / s;
        }
        else if (m[0] > m[5] && m[0] > m[10])
        {
            var s = Math.Sqrt(1 + m[0] - m[5] - m[10]) * 2;
            w = (m[9] - m[6]) / s;
            x = 0.25 * s;
            y = (m[1] + m[4]) / s;
            z = (m[2] + m[8]) / s;
        }
        else if (m[5] > m[10])
        {
            var s = Math.Sqrt(1 + m[5] - m[0] - m[10]) * 2;
            w = (m[2] - m[8]) / s;
            x = (m[1] + m[4]) / s;
            y = 0.25 * s;
            z = (m[6] + m[9]) / s;
        }
        else
        {
            var s = Math.Sqrt(1 + m[10] - m[0] - m[5]) * 2;
            w = (m[4] - m[1]) / s;
            x = (m[2] + m[8]) / s;
            y = (m[6] + m[9]) / s;
            z = 0.25 * s;
        }
        return NormalizeQuat(w, x, y, z);
    }
}
