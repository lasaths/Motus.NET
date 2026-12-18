using Motus.Geometry;

namespace Motus.Construction.Structures;

internal static class StructuralInputs
{
    internal static void Limit(double? value, string name, bool positive = false)
    {
        if (value is double x && (!double.IsFinite(x) || (positive ? x <= 0 : x < 0)))
            throw new ArgumentOutOfRangeException(name, positive ? "must be positive and finite" : "must be non-negative and finite");
    }

    internal static void Iterations(int count, string name)
    {
        if (count is < 1 or > 10000) throw new ArgumentOutOfRangeException(name, "must be 1..10000");
    }

    internal static void Validate(CouplingOptions o)
    {
        ArgumentNullException.ThrowIfNull(o);
        Iterations(o.MaxIterations, nameof(o.MaxIterations));
        Limit(o.TranslationTolM, nameof(o.TranslationTolM), true);
        Limit(o.RotationTolRad, nameof(o.RotationTolRad), true);
        Limit(o.SpanDivisor, nameof(o.SpanDivisor), true);
        Limit(o.MaxTranslationM, nameof(o.MaxTranslationM));
        Limit(o.MaxRotationRad, nameof(o.MaxRotationRad));
        Limit(o.MaxShearPa, nameof(o.MaxShearPa));
        Limit(o.MinBucklingFactor, nameof(o.MinBucklingFactor), true);
        Limit(o.MaxStressPa, nameof(o.MaxStressPa));
    }

    internal static void Validate(TrajectoryCheckOptions o)
    {
        ArgumentNullException.ThrowIfNull(o);
        Validate(o.Coupling);
        Limit(o.MaxTcpDriftM, nameof(o.MaxTcpDriftM));
        Limit(o.MaxTcpDriftRad, nameof(o.MaxTcpDriftRad));
        Limit(o.MaxDriverStep, nameof(o.MaxDriverStep), true);
        if (o.MaxDriverEffort is { } limits)
            foreach (var limit in limits) Limit(limit, nameof(o.MaxDriverEffort));
        if (o.GripCapacities is { } caps)
            foreach (var cap in caps)
            {
                ArgumentNullException.ThrowIfNull(cap);
                Limit(cap.MaxForceN, nameof(cap.MaxForceN));
                Limit(cap.MaxMomentNm, nameof(cap.MaxMomentNm));
            }
        Limit(o.MemberRadiusM, nameof(o.MemberRadiusM));
        if (o.CapsulesPerMember is < 1 or > 4096)
            throw new ArgumentOutOfRangeException(nameof(o.CapsulesPerMember), "must be 1..4096");
    }

    internal static void JointValues(TreeForwardKinematics fk, IReadOnlyList<double> q)
    {
        ArgumentNullException.ThrowIfNull(q);
        if (q.Count != fk.Tree.DriverCount || q.Any(x => !double.IsFinite(x)))
            throw new ArgumentException($"expected {fk.Tree.DriverCount} finite joint values", nameof(q));
    }

    internal static void Validate(RobotAttachment attachment)
    {
        ArgumentNullException.ThrowIfNull(attachment);
        Rigid(attachment.MountInMember, nameof(attachment.MountInMember));
        CheckPosition(attachment.T, nameof(attachment.T));
    }

    static void CheckPosition(double t, string name)
    {
        if (!(t >= 0 && t <= 1)) throw new ArgumentOutOfRangeException(name, "member parameter must be in 0..1");
    }

    internal static void Validate(IReadOnlyList<RobotGrip> grips)
    {
        ArgumentNullException.ThrowIfNull(grips);
        if (grips.Count is < 1 or > 64)
            throw new ArgumentOutOfRangeException(nameof(grips), "dense load sharing supports 1..64 grips");
        for (var i = 0; i < grips.Count; i++)
        {
            var g = grips[i] ?? throw new ArgumentNullException($"grips[{i}]");
            Rigid(g.GripInLink, $"grips[{i}].GripInLink");
            CheckPosition(g.T, $"grips[{i}].T");
            var k = g.Stiffness ?? GripStiffness.Rigid;
            for (var d = 0; d < 6; d++)
                if (!(k[d] >= 0)) throw new ArgumentOutOfRangeException($"grips[{i}].Stiffness[{d}]", "must be non-negative or rigid (+infinity)");
        }
    }

    // Row-major SE(3), with a 1e-9 absolute tolerance for accumulated FK roundoff.
    static void Rigid(double[] m, string name)
    {
        const double tol = 1e-9;
        if (m is not { Length: 16 } || m.Any(x => !double.IsFinite(x)) ||
            Math.Abs(m[12]) > tol || Math.Abs(m[13]) > tol || Math.Abs(m[14]) > tol || Math.Abs(m[15] - 1) > tol)
            throw new ArgumentException("expected a finite homogeneous 4x4 transform", name);
        for (var i = 0; i < 3; i++)
            for (var j = 0; j <= i; j++)
            {
                double dot = 0;
                for (var k = 0; k < 3; k++) dot += m[4 * i + k] * m[4 * j + k];
                if (!(Math.Abs(dot - (i == j ? 1 : 0)) <= tol))
                    throw new ArgumentException("expected orthonormal rotation axes", name);
            }
        var det = m[0] * (m[5] * m[10] - m[6] * m[9]) - m[1] * (m[4] * m[10] - m[6] * m[8])
            + m[2] * (m[4] * m[9] - m[5] * m[8]);
        if (det < 0) throw new ArgumentException("expected a right-handed rotation", name);
    }
}
