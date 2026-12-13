namespace Motus.Core;

public sealed class TrajectoryValidationOptions
{
    public ICollisionChecker? CollisionChecker { get; init; }
    public CollisionScene? CollisionScene { get; init; }
    public bool CheckAcceleration { get; init; } = true;
}

/// <summary>Validate trajectory samples and check joint-space edges with the supplied collision checker.</summary>
/// <remarks>Collision checks inherit the checker's edge semantics. This is not a swept-volume
/// certificate. Trajectories with explicit base poses use a pose-aware checker for recorded
/// samples. Moving segments in these trajectories are not supported by the collision validator.</remarks>
public sealed class TrajectoryValidator : ITrajectoryValidator
{
    public ValidationResult Validate(Trajectory trajectory) =>
        Validate(trajectory, null);

    public ValidationResult Validate(Trajectory trajectory, TrajectoryValidationOptions? options)
    {
        var errors = new List<string>();
        var warnings = new List<string>();
        var limits = trajectory.Robot.Preset.JointLimits;
        var collision = options?.CollisionChecker;
        var scene = options?.CollisionScene ?? new CollisionScene();
        var checkAccel = options?.CheckAcceleration ?? true;

        if (trajectory.Points.Count == 0)
        {
            errors.Add("Trajectory has no points.");
            return ValidationResult.Fail(errors);
        }

        var hasExplicitBase = trajectory.Points.Any(p => p.BaseFrameOverride is not null);
        var baseChecker = collision as IBaseFrameCollisionChecker;
        if (hasExplicitBase && collision is not null && baseChecker is null)
            errors.Add("Explicit base pose collision validation requires an IBaseFrameCollisionChecker.");

        TrajectoryPoint? prevPt = null;
        var prevIsValid = false;
        double[]? prevVel = null;
        for (var i = 0; i < trajectory.Points.Count; i++)
        {
            var pt = trajectory.Points[i];
            var timeIsValid = double.IsFinite(pt.TimeSeconds) && pt.TimeSeconds >= 0;
            if (!timeIsValid)
                errors.Add($"Trajectory point {i + 1} has an invalid timestamp; time must be finite and non-negative.");
            else if (prevPt is not null && double.IsFinite(prevPt.TimeSeconds) && pt.TimeSeconds < prevPt.TimeSeconds)
                errors.Add($"Non-monotonic time at t={pt.TimeSeconds:F4}s.");

            var val = pt.JointState.Validate(limits);
            if (!val.IsValid) errors.AddRange(val.Errors);

            var effectiveBase = pt.BaseFrameOverride ?? trajectory.Robot.Preset.BaseFrame;
            var baseIsValid = !hasExplicitBase || IsValidBasePose(effectiveBase.Frame);
            if (!baseIsValid)
                errors.Add($"Trajectory point {i + 1} has an invalid base pose; coordinates must be finite and orientation must be a unit quaternion.");

            // An empty external scene does not rule out self-collision. Do not send invalid
            // joint states to a checker or use them as endpoints for segment/derivative checks.
            var pointIsValid = timeIsValid && val.IsValid && baseIsValid;
            if (pointIsValid &&
                (hasExplicitBase
                    ? baseChecker is not null && !baseChecker.IsCollisionFree(pt.JointState, scene, effectiveBase)
                    : collision is not null && !collision.IsCollisionFree(pt.JointState, scene)))
                errors.Add($"Collision at t={pt.TimeSeconds:F4}s.");

            if (pointIsValid && prevIsValid && prevPt is not null)
            {
                var dt = pt.TimeSeconds - prevPt.TimeSeconds;
                // SET and WAIT end a dwell, not a joint or base move. Tool state can still change.
                var isDwell = pt.MotionType is MotionPrimitiveType.Set or MotionPrimitiveType.Wait;
                bool IsStationary() =>
                    prevPt.JointState.Positions.AsSpan().SequenceEqual(pt.JointState.Positions) &&
                    SameBasePose(prevPt, pt, trajectory.Robot.Preset.BaseFrame.Frame);
                if ((dt == 0 || (dt > 0 && isDwell)) && !IsStationary())
                {
                    errors.Add(dt == 0
                        ? $"Motion at t={pt.TimeSeconds:F4}s has zero duration."
                        : $"SET/WAIT dwell at t={pt.TimeSeconds:F4}s must hold joint position and base pose.");
                    prevVel = null;
                }
                else if (dt > 0)
                {
                    var n = limits.Count;
                    var vel = new double[n];
                    var velocityIsFinite = true;
                    for (var j = 0; j < n; j++)
                    {
                        vel[j] = (pt.JointState.Positions[j] - prevPt.JointState.Positions[j]) / dt;
                        if (!double.IsFinite(vel[j]))
                        {
                            errors.Add($"Joint {j + 1} segment velocity is not finite at trajectory point {i + 1}.");
                            velocityIsFinite = false;
                            continue;
                        }

                        var maxVel = limits[j].MaxVelocity;
                        if (maxVel is null or <= 0) continue;
                        if (Math.Abs(vel[j]) > maxVel.Value + 1e-9)
                            errors.Add($"Joint {j + 1} velocity {Math.Abs(vel[j]):F4} {limits[j].UnitLabel}/s exceeds limit {maxVel.Value:F4} at t={pt.TimeSeconds:F4}s.");
                    }

                    // Finite endpoints can still yield an overflowing delta. Do not send an
                    // unrepresentable segment to a checker that interpolates those endpoints.
                    if (velocityIsFinite && collision is not null)
                    {
                        if (hasExplicitBase)
                        {
                            // The pose-aware interface checks points only. Its joint-only edge method
                            // would use the checker's configured base and lose the explicit geometry.
                            if (baseChecker is not null && !IsStationary())
                                errors.Add($"Collision validation for a moving segment with explicit base poses is unsupported between t={prevPt.TimeSeconds:F4}s and t={pt.TimeSeconds:F4}s; only its recorded poses were checked.");
                        }
                        else if (!collision.SegmentCollisionFree(prevPt.JointState, pt.JointState, scene, 0.05))
                            errors.Add($"Collision between t={prevPt.TimeSeconds:F4}s and t={pt.TimeSeconds:F4}s.");
                    }

                    if (checkAccel && velocityIsFinite && prevVel is not null)
                    {
                        for (var j = 0; j < n; j++)
                        {
                            var acc = (vel[j] - prevVel[j]) / dt;
                            if (!double.IsFinite(acc))
                            {
                                errors.Add($"Joint {j + 1} segment acceleration is not finite at trajectory point {i + 1}.");
                                continue;
                            }

                            var maxAcc = limits[j].MaxAcceleration;
                            if (maxAcc is null or <= 0) continue;
                            if (Math.Abs(acc) > maxAcc.Value + 1e-9)
                                errors.Add($"Joint {j + 1} acceleration {Math.Abs(acc):F4} {limits[j].UnitLabel}/s² exceeds limit {maxAcc.Value:F4} at t={pt.TimeSeconds:F4}s.");
                        }
                    }
                    prevVel = velocityIsFinite ? vel : null;
                }
                else if (dt < 0)
                    prevVel = null;
            }
            else
                prevVel = null;

            prevPt = pt;
            prevIsValid = pointIsValid;
        }

        if (collision is null)
            warnings.Add("TrajectoryValidator: no collision checker supplied.");
        return errors.Count == 0 ? ValidationResult.Ok(warnings) : ValidationResult.Fail(errors, warnings);
    }

    private static bool IsValidBasePose(Frame frame)
    {
        if (!double.IsFinite(frame.X) || !double.IsFinite(frame.Y) || !double.IsFinite(frame.Z))
            return false;
        var normSquared = frame.Qw * frame.Qw + frame.Qx * frame.Qx + frame.Qy * frame.Qy + frame.Qz * frame.Qz;
        return Math.Abs(normSquared - 1.0) <= 1e-9; // Permit round-off, not a rescaled/undefined orientation.
    }

    private static bool SameBasePose(TrajectoryPoint previous, TrajectoryPoint current, Frame defaultBase)
    {
        var a = previous.BaseFrameOverride?.Frame ?? defaultBase;
        var b = current.BaseFrameOverride?.Frame ?? defaultBase;
        // Unit quaternions q and -q represent the same orientation.
        return a.Equals(b) || (a.X == b.X && a.Y == b.Y && a.Z == b.Z &&
            a.Qw == -b.Qw && a.Qx == -b.Qx && a.Qy == -b.Qy && a.Qz == -b.Qz);
    }
}
