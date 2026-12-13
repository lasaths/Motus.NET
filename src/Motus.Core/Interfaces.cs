namespace Motus.Core;

public interface IPlanner
{
    PlanningResult Plan(PlanningRequest request);
}

public interface ITrajectoryValidator
{
    ValidationResult Validate(Trajectory trajectory);
}

public interface IForwardKinematics
{
    CartesianPose ComputeTcp(JointState state, BaseFrame baseFrame, ToolFrame toolFrame);
}

public interface IInverseKinematics
{
    bool TrySolve(CartesianPose target, JointState seed, out JointState solution);

    /// <summary>
    /// Seed-local IK (stay on the current configuration branch). Return false when
    /// unimplemented; callers fall back to <see cref="TrySolve"/>.
    /// </summary>
    bool TrySolveNear(CartesianPose target, JointState seed, out JointState solution)
    {
        solution = seed;
        return false;
    }
}

public interface ICollisionChecker
{
    bool IsCollisionFree(JointState state, CollisionScene scene);

    /// <summary>
    /// Discrete segment check; default samples intermediate configurations.
    /// <paramref name="configurationStep"/> is in the same units as <see cref="JointState.Positions"/>
    /// (radians for revolute axes, meters for prismatic).
    /// The default sampler returns false for invalid inputs or more than 65,536 subdivisions;
    /// false therefore means the segment was not verified clear. A finite non-positive step
    /// uses the historical 0.001 step.
    /// </summary>
    bool SegmentCollisionFree(JointState from, JointState to, CollisionScene scene, double configurationStep) =>
        SegmentSampling.CheckDiscrete(this, from, to, scene, configurationStep);
}

/// <summary>Collision checker that can name every colliding body pair, not just answer yes/no.</summary>
public interface ICollisionContactReporter
{
    /// <summary>All colliding pairs at <paramref name="state"/> (empty when collision-free).</summary>
    IReadOnlyList<CollisionContact> FindContacts(JointState state, CollisionScene scene, int maxContacts = 64);
}

public interface IBaseFrameCollisionChecker : ICollisionChecker
{
    /// <summary>Evaluate collision with an explicit world base pose for mobile-base planners.</summary>
    bool IsCollisionFree(JointState state, CollisionScene scene, BaseFrame baseFrame);
}

public interface IConstraintChecker
{
    /// <summary>Validate a TCP frame. Position units are meters; orientation tolerances are radians.</summary>
    bool TryValidate(Frame tcp, out string reason);
}
