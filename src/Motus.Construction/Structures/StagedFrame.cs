namespace Motus.Construction.Structures;

/// <summary>One assembly step: the members that are installed in it, and any spring-only supports released at its end.</summary>
public sealed record AssemblyStage(string Name, IReadOnlyList<string> AddedMembers)
{
    /// <summary>Maximum permitted length mismatch before installation (m). Null assumes an adjustable fit.</summary>
    public double? FitToleranceM { get; init; }

    /// <summary>Spring-only support node IDs released one at a time at the end of this stage. Released supports are never reactivated.</summary>
    public IReadOnlyList<string>? ReleasedSupports { get; init; }
}

/// <summary>How the structural state of a stage is found.</summary>
public enum StagingMode
{
    /// <summary>
    /// Sequential: each stage adds the self-weight of its new members to the state of the previous stage, solved on the
    /// structure of that stage. New members go in stress-free: they carry only the loads of later stages.
    /// </summary>
    Accumulate,
    /// <summary>No history: each stage is the self-weight of all its members on its structure, as if built at once.</summary>
    Reconstruct,
}

/// <summary>
/// Progressive assembly: one <see cref="PreparedFrame"/> per stage (members installed so far, their nodes and the
/// supports on those nodes, excluding any supports released in earlier stages), with the locked-in state of that stage.
/// <see cref="Stage"/> gives a frame view whose self-weight state is the locked-in state, so the robot queries reuse
/// the factor of that stage without a change.
/// Linear superposition on the design geometry: small displacements, so a new member is installed stress-free between the displaced
/// node positions and the summed displacements are relative to the design geometry.
/// </summary>
public sealed class StagedFrame
{
    readonly PreparedFrame[] frames;
    readonly FrameSolution?[] states;

    StagedFrame(FrameModel model, IReadOnlyList<AssemblyStage> stages, StagingMode mode)
    {
        ArgumentNullException.ThrowIfNull(model);
        ArgumentNullException.ThrowIfNull(stages);
        if (stages.Count == 0) throw new ArgumentException("at least one stage is necessary", nameof(stages));
        var byId = new Dictionary<string, FrameMember>(StringComparer.Ordinal);
        foreach (var m in model.Members)
            if (!byId.TryAdd(m.Id, m)) throw new ArgumentException($"duplicate member '{m.Id}'", nameof(model));
        Mode = mode;
        Stages = stages;
        frames = new PreparedFrame[stages.Count];
        states = new FrameSolution?[stages.Count];
        var active = new List<FrameMember>();
        var seen = new HashSet<string>(StringComparer.Ordinal);
        var releasedSupports = new HashSet<string>(StringComparer.Ordinal);
        for (var k = 0; k < stages.Count; k++)
        {
            StructuralInputs.Limit(stages[k].FitToleranceM, nameof(AssemblyStage.FitToleranceM));
            foreach (var id in stages[k].AddedMembers)
            {
                if (!byId.TryGetValue(id, out var m)) throw new ArgumentException($"stage '{stages[k].Name}': unknown member '{id}'", nameof(stages));
                if (!seen.Add(id)) throw new ArgumentException($"stage '{stages[k].Name}': member '{id}' is already installed", nameof(stages));
                if (k > 0 && stages[k].FitToleranceM is { } tol)
                {
                    var mismatch = InstallationMismatch(model, m, states[k - 1]!);
                    if (Math.Abs(mismatch) > tol)
                    {
                        Status = FrameStatus.IncompatibleAttachment;
                        Note = $"stage '{stages[k].Name}', member '{id}': length mismatch {mismatch:G6} m exceeds {tol:G6} m clearance";
                        return;
                    }
                }
                active.Add(m);
            }
            PreparedFrame stageFrame;
            FrameSolution stageState;
            if (stages[k].AddedMembers.Count == 0)
            {
                if (k == 0) throw new ArgumentException($"stage '{stages[k].Name}': first stage must add at least one member", nameof(stages));
                stageFrame = frames[k - 1];
                stageState = states[k - 1]!;
            }
            else
            {
                var used = new HashSet<string>(active.SelectMany(m => new[] { m.NodeA, m.NodeB }), StringComparer.Ordinal);
                var sub = model with
                {
                    Nodes = model.Nodes.Where(n => used.Contains(n.Id)).ToList(),
                    Members = active.ToList(),
                    Supports = model.Supports.Where(s => used.Contains(s.NodeId) && !releasedSupports.Contains(s.NodeId)).ToList(),
                };
                stageFrame = PreparedFrame.Prepare(sub);
                if (stageFrame.Status != FrameStatus.Success) { Status = stageFrame.Status; Note = $"stage '{stages[k].Name}': {stageFrame.Note}"; return; }
                if (mode == StagingMode.Reconstruct || k == 0) stageState = stageFrame.SelfWeight!;
                else
                {
                    var added = new HashSet<string>(stages[k].AddedMembers, StringComparer.Ordinal);
                    var delta = stageFrame.Solve(Array.Empty<MemberWrench>(), added);
                    stageState = stageFrame.Sum(stageFrame.MapFrom(states[k - 1]!), delta);
                }
            }

            if (stages[k].ReleasedSupports is { Count: > 0 } toRelease)
            {
                foreach (var nodeId in toRelease)
                {
                    if (!releasedSupports.Add(nodeId))
                        throw new ArgumentException($"stage '{stages[k].Name}': support '{nodeId}' was already released", nameof(stages));
                    if (!stageFrame.Model.Supports.Any(s => s.NodeId == nodeId))
                        throw new ArgumentException($"stage '{stages[k].Name}': support '{nodeId}' is not active", nameof(stages));
                    if (!PreparedFrame.TryReleaseProps(stageState, new HashSet<string>(StringComparer.Ordinal) { nodeId },
                        out var nextState, out var releaseStatus, out var releaseNote))
                    {
                        Status = releaseStatus;
                        Note = $"stage '{stages[k].Name}' releasing '{nodeId}': {releaseNote}";
                        return;
                    }
                    stageState = nextState!;
                    stageFrame = stageState.Frame;
                }
            }

            frames[k] = stageFrame;
            states[k] = stageState;
        }
        Status = FrameStatus.Success;
        Note = "ok";
    }

    internal static double InstallationMismatch(FrameModel model, FrameMember m, FrameSolution previous)
    {
        var a = model.Nodes.Single(x => x.Id == m.NodeA);
        var b = model.Nodes.Single(x => x.Id == m.NodeB);
        double x = b.X - a.X, y = b.Y - a.Y, z = b.Z - a.Z;
        var span = FrameSolution.Norm(x, y, z);
        var length = m.PhysicalLengthM ?? span;
        var arm = (span - length) / (2 * span);
        (double X, double Y, double Z) Offset(FrameNode node, double scale)
        {
            if (!previous.Frame.Model.Nodes.Any(v => v.Id == node.Id)) return default;
            var u = previous.Node(node.Id);
            return (u.X + scale * (u.Ry * z - u.Rz * y), u.Y + scale * (u.Rz * x - u.Rx * z),
                u.Z + scale * (u.Rx * y - u.Ry * x));
        }
        var ua = Offset(a, arm);
        var ub = Offset(b, -arm);
        return FrameSolution.Norm(x * length / span + ub.X - ua.X, y * length / span + ub.Y - ua.Y,
            z * length / span + ub.Z - ua.Z) - length;
    }

    /// <summary>Prepare all stages. Invalid input throws; the first stage that is a mechanism sets <see cref="Status"/>.</summary>
    public static StagedFrame Prepare(FrameModel model, IReadOnlyList<AssemblyStage> stages, StagingMode mode = StagingMode.Accumulate) =>
        new(model, stages, mode);

    public StagingMode Mode { get; }
    public IReadOnlyList<AssemblyStage> Stages { get; }
    public FrameStatus Status { get; }
    public string Note { get; }

    /// <summary>Locked-in state after stage <paramref name="index"/> (self-weight, with history in Accumulate mode).</summary>
    public FrameSolution StateAfter(int index) => states[Check(index)] ?? throw new InvalidOperationException(Note);

    /// <summary>
    /// The structure of stage <paramref name="index"/> with its locked-in state as the self-weight state. Use it for the
    /// robot queries of that stage (for example the robot that holds or places the stage members).
    /// </summary>
    public PreparedFrame Stage(int index) => frames[Check(index)].WithLockedIn(StateAfter(index));

    int Check(int index)
    {
        if (index < 0 || index >= frames.Length) throw new ArgumentOutOfRangeException(nameof(index));
        if (frames[index] is null) throw new InvalidOperationException(Note);
        return index;
    }
}
