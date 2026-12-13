namespace Motus.Core;

/// <summary>Sample joint state along a planned trajectory at a given time.</summary>
public static class TrajectorySampler
{
    /// <summary>
    /// Sample the stored joint coordinates linearly between waypoints, like the default
    /// discrete joint-space collision check. Coordinates are not wrapped; any angular
    /// unwrapping belongs upstream, before the trajectory is checked.
    /// </summary>
    /// <exception cref="InvalidOperationException">
    /// The trajectory is empty, or the sampled interval has incompatible joint states
    /// or cannot produce a finite configuration.
    /// </exception>
    public static JointState AtTime(Trajectory trajectory, double elapsedSeconds, out int segmentIndex)
    {
        var pts = trajectory.Points;
        if (pts.Count == 0) throw new InvalidOperationException("Empty trajectory.");
        if (pts.Count == 1 || elapsedSeconds <= pts[0].TimeSeconds)
        {
            segmentIndex = 0;
            return pts[0].JointState;
        }

        if (elapsedSeconds >= pts[^1].TimeSeconds)
        {
            segmentIndex = Math.Max(0, pts.Count - 2);
            return pts[^1].JointState;
        }

        for (var i = 0; i < pts.Count - 1; i++)
        {
            var t0 = pts[i].TimeSeconds;
            var t1 = pts[i + 1].TimeSeconds;
            if (elapsedSeconds < t1 || i == pts.Count - 2)
            {
                segmentIndex = i;
                if (t1 <= t0) return pts[i].JointState;
                var alpha = (elapsedSeconds - t0) / (t1 - t0);
                return Lerp(pts[i].JointState, pts[i + 1].JointState, Math.Clamp(alpha, 0, 1));
            }
        }

        segmentIndex = pts.Count - 2;
        return pts[^1].JointState;
    }

    /// <summary>Sample tool state at elapsed time (interpolates numeric parameters between waypoints).</summary>
    public static EndEffectorState? AtTimeToolState(Trajectory trajectory, double elapsedSeconds)
    {
        var pts = trajectory.Points;
        if (pts.Count == 0) return null;
        if (pts.Count == 1 || elapsedSeconds <= pts[0].TimeSeconds)
            return pts[0].ToolState;

        if (elapsedSeconds >= pts[^1].TimeSeconds)
            return pts[^1].ToolState;

        for (var i = 0; i < pts.Count - 1; i++)
        {
            var t0 = pts[i].TimeSeconds;
            var t1 = pts[i + 1].TimeSeconds;
            if (elapsedSeconds < t1 || i == pts.Count - 2)
            {
                var a = pts[i].ToolState;
                var b = pts[i + 1].ToolState;
                if (a is null && b is null) return null;
                if (t1 <= t0 + 1e-12) return a ?? b;
                var alpha = (elapsedSeconds - t0) / (t1 - t0);
                return EndEffectorState.Lerp(a, b, Math.Clamp(alpha, 0, 1));
            }
        }

        return pts[^1].ToolState;
    }

    /// <summary>
    /// Sample <see cref="TrajectoryPoint.BaseFrameOverride"/> at elapsed time (HolonomicSE3 / free-flyer).
    /// Holds first/last; no orientation lerp (piecewise-constant between samples).
    /// </summary>
    public static BaseFrame? AtTimeBaseFrame(Trajectory trajectory, double elapsedSeconds)
    {
        var pts = trajectory.Points;
        if (pts.Count == 0) return null;
        if (pts.Count == 1 || elapsedSeconds <= pts[0].TimeSeconds)
            return pts[0].BaseFrameOverride;
        if (elapsedSeconds >= pts[^1].TimeSeconds)
            return pts[^1].BaseFrameOverride;

        for (var i = 0; i < pts.Count - 1; i++)
        {
            var t1 = pts[i + 1].TimeSeconds;
            if (elapsedSeconds < t1 || i == pts.Count - 2)
            {
                // Prefer the later sample once past the midpoint (hold-friendly for station poses).
                var t0 = pts[i].TimeSeconds;
                var mid = t0 + 0.5 * (t1 - t0);
                return elapsedSeconds >= mid ? pts[i + 1].BaseFrameOverride : pts[i].BaseFrameOverride;
            }
        }

        return pts[^1].BaseFrameOverride;
    }

    private static JointState Lerp(JointState a, JointState b, double alpha)
    {
        var n = a.AxisCount;
        if (b.AxisCount != n)
            throw new InvalidOperationException("Cannot sample a segment with different joint counts.");
        var q = new double[n];
        for (var i = 0; i < n; i++)
        {
            q[i] = a.Positions[i] + alpha * (b.Positions[i] - a.Positions[i]);
            if (!double.IsFinite(q[i]))
                throw new InvalidOperationException($"Cannot sample joint {i + 1}: interpolation returned a non-finite value.");
        }
        return new JointState(q);
    }
}
