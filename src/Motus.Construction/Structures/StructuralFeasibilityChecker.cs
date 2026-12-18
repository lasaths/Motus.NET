using Motus.Core;
using Motus.Geometry;

namespace Motus.Construction.Structures;

/// <summary>
/// Opt-in structural feasibility for the existing planners and validators: an <see cref="ICollisionChecker"/> decorator.
/// A joint state is valid only when the structure query of the robot on the flexible structure converges, stays in the
/// structural limits (and the optional TCP drift and reach checks), and the inner checker passes. When the inner
/// checker takes a base frame, it gets the deformed robot base and the scene plus the deformed structure capsules;
/// otherwise it gets the original call. Without this decorator nothing changes. Segment checks use the default
/// sampler of <see cref="ICollisionChecker"/>, so the result holds at the sampled states only.
/// </summary>
public sealed class StructuralFeasibilityChecker : IBaseFrameCollisionChecker
{
    readonly ICollisionChecker inner;
    readonly PreparedFrame frame;
    readonly TreeForwardKinematics fk;
    readonly IReadOnlyList<LinkMass> masses;
    readonly RobotAttachment? attachment;
    readonly IReadOnlyList<RobotGrip>? grips;
    readonly TrajectoryCheckOptions options;
    long checks, structuralRejects;
    string? lastFailure;

    /// <summary>Robot on one rigid attachment.</summary>
    public StructuralFeasibilityChecker(ICollisionChecker inner, PreparedFrame frame, TreeForwardKinematics fk,
        IReadOnlyList<LinkMass> masses, RobotAttachment attachment, TrajectoryCheckOptions? options = null)
        : this(inner, frame, fk, masses, options)
    {
        StructuralInputs.Validate(attachment);
        this.attachment = attachment;
    }

    /// <summary>Robot on several grips (load sharing by stiffness).</summary>
    public StructuralFeasibilityChecker(ICollisionChecker inner, PreparedFrame frame, TreeForwardKinematics fk,
        IReadOnlyList<LinkMass> masses, IReadOnlyList<RobotGrip> grips, TrajectoryCheckOptions? options = null)
        : this(inner, frame, fk, masses, options)
    {
        StructuralInputs.Validate(grips);
        this.grips = grips;
    }

    StructuralFeasibilityChecker(ICollisionChecker inner, PreparedFrame frame, TreeForwardKinematics fk,
        IReadOnlyList<LinkMass> masses, TrajectoryCheckOptions? options)
    {
        this.inner = inner ?? throw new ArgumentNullException(nameof(inner));
        this.frame = frame ?? throw new ArgumentNullException(nameof(frame));
        this.fk = fk ?? throw new ArgumentNullException(nameof(fk));
        this.masses = masses ?? throw new ArgumentNullException(nameof(masses));
        this.options = (options ?? new TrajectoryCheckOptions()) with { Collision = null, StaticScene = null };
        StructuralInputs.Validate(this.options);
        if (this.options.RequireDeformedStructure && (CollisionScope != StructureCollisionScope.DeformedCapsuleScreen
            || this.options.MembersExcludedFromCollision is { Count: > 0 }))
            throw new ArgumentException("deformed collision requires a base-aware checker, positive radius and all members");
        (_, TotalMassKg, Warnings) = StructureMountedRobot.MassList(fk.Tree, masses);
        if (frame.Status != FrameStatus.Success) throw new ArgumentException(frame.Note, nameof(frame));
    }

    public double TotalMassKg { get; }
    public IReadOnlyList<string> Warnings { get; }
    /// <summary>Geometry used when structural checks succeed. Evaluate alone omits the inner checker.</summary>
    public StructureCollisionScope CollisionScope => inner is IBaseFrameCollisionChecker
        ? StructureTrajectoryValidator.Scope(frame, options) : StructureCollisionScope.OriginalScene;

    /// <summary>Number of state checks.</summary>
    public long Checks => Interlocked.Read(ref checks);
    /// <summary>Number of states that the structure check rejected (before the inner checker).</summary>
    public long StructuralRejects => Interlocked.Read(ref structuralRejects);
    /// <summary>Reasons of the last rejected state, or null.</summary>
    public string? LastFailure => Volatile.Read(ref lastFailure);

    public bool IsCollisionFree(JointState state, CollisionScene scene) => Check(state, scene);

    /// <summary>The structure sets the robot base, so <paramref name="baseFrame"/> is not used.</summary>
    public bool IsCollisionFree(JointState state, CollisionScene scene, BaseFrame baseFrame) => Check(state, scene);

    /// <summary>Structure sample of one joint state (no inner check).</summary>
    public TrajectorySample Evaluate(IReadOnlyList<double> q) => Sample(q, options with { RequireDeformedStructure = false });

    TrajectorySample Sample(IReadOnlyList<double> q, TrajectoryCheckOptions o)
    {
        var path = new[] { q };
        var r = attachment is not null
            ? StructureTrajectoryValidator.Validate(frame, fk, masses, path, attachment, o)
            : StructureTrajectoryValidator.Validate(frame, fk, masses, path, grips!, o);
        return r.Samples[0];
    }

    bool Check(JointState state, CollisionScene scene)
    {
        ArgumentNullException.ThrowIfNull(state);
        Interlocked.Increment(ref checks);
        // A base-frame inner checker runs inside the sample, with the deformed base and the deformed structure scene.
        var bc = inner as IBaseFrameCollisionChecker;
        var s = Sample(state.Positions, bc is null ? options : options with { Collision = bc, StaticScene = scene });
        var innerFailed = s.CollisionFree == false;
        var structural = s.Failures.Count - (innerFailed ? 1 : 0) > 0;
        if (structural)
        {
            Interlocked.Increment(ref structuralRejects);
            Volatile.Write(ref lastFailure, string.Join("; ", s.Failures));
            return false;
        }
        var free = bc is null ? inner.IsCollisionFree(state, scene) : !innerFailed;
        if (!free) Volatile.Write(ref lastFailure, "inner collision check failed");
        return free;
    }
}
