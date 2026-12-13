namespace Motus.Core;

/// <summary>Checks the cost and inputs of one discrete joint-space edge before sampling it.</summary>
internal static class SegmentSampling
{
    // Bounds work per edge without ever substituting a coarser resolution and calling it clear.
    private const int MaxSubdivisions = 65_536;
    internal const double DefaultConfigurationStep = 1e-3;

    internal static bool CheckDiscrete(
        ICollisionChecker checker, JointState from, JointState to, CollisionScene scene,
        double configurationStep, int? expectedCount = null)
    {
        if (!TryGetSubdivisionCount(from.Positions, to.Positions, configurationStep, out var steps, expectedCount))
            return false;
        var n = from.AxisCount;
        for (var s = 0; s <= steps; s++)
        {
            var alpha = (double)s / steps;
            var q = new double[n];
            for (var i = 0; i < n; i++)
                q[i] = from.Positions[i] + alpha * (to.Positions[i] - from.Positions[i]);
            if (!checker.IsCollisionFree(new JointState(q), scene))
                return false;
        }
        return true;
    }

    internal static bool TryGetSubdivisionCount(
        IReadOnlyList<double> from, IReadOnlyList<double> to, double configurationStep,
        out int steps, int? expectedCount = null)
    {
        steps = 0;
        if (!double.IsFinite(configurationStep) || !TryGetMaximumDelta(from, to, expectedCount, out var maxDelta))
            return false;
        if (configurationStep <= 0) configurationStep = DefaultConfigurationStep;

        var subdivisions = Math.Ceiling(maxDelta / configurationStep);
        if (subdivisions > MaxSubdivisions)
            return false;
        steps = Math.Max(1, (int)subdivisions);
        return true;
    }

    // Endpoint-only checks do not allocate a subdivision budget; their delegates may still sample.
    internal static bool HasFiniteSegment(IReadOnlyList<double> from, IReadOnlyList<double> to, double configurationStep) =>
        double.IsFinite(configurationStep) && TryGetMaximumDelta(from, to, null, out _);

    private static bool TryGetMaximumDelta(
        IReadOnlyList<double> from, IReadOnlyList<double> to, int? expectedCount, out double maxDelta)
    {
        maxDelta = 0;
        var n = from.Count;
        if (n != to.Count || (expectedCount is int expected && n != expected)) return false;
        for (var i = 0; i < n; i++)
        {
            var origin = from[i];
            var delta = to[i] - origin;
            // A non-finite endpoint produces a non-finite delta. Even if the delta is finite,
            // rounding at extreme magnitudes must not let an interpolated sum become infinite.
            if (!double.IsFinite(delta) || !double.IsFinite(origin + delta)) return false;
            maxDelta = Math.Max(maxDelta, Math.Abs(delta));
        }
        return true;
    }
}
