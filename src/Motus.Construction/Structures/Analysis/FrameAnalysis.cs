namespace Motus.Construction.Structures;

/// <summary>Preparation boundary for reusable static and accumulated stage solves.</summary>
public interface IFrameAnalysis
{
    PreparedFrame Prepare(FrameModel model);
    StagedFrame PrepareStages(FrameModel model, IReadOnlyList<AssemblyStage> stages);
}

public sealed class ElasticFrameAnalysis : IFrameAnalysis
{
    public PreparedFrame Prepare(FrameModel model) => PreparedFrame.Prepare(model);
    public StagedFrame PrepareStages(FrameModel model, IReadOnlyList<AssemblyStage> stages) =>
        StagedFrame.Prepare(model, stages);
}

public sealed partial class PreparedFrame
{
    /// <summary>Independent load cases on one immutable factor. Input order is retained.</summary>
    public FrameSolution[] SolveCases(IReadOnlyList<IReadOnlyList<MemberWrench>> cases, int workers = 1,
        CancellationToken cancellation = default)
    {
        ArgumentNullException.ThrowIfNull(cases);
        if (workers < 1) throw new ArgumentOutOfRangeException(nameof(workers));
        var results = new FrameSolution[cases.Count];
        Parallel.For(0, results.Length, new ParallelOptions { MaxDegreeOfParallelism = workers, CancellationToken = cancellation },
            i => results[i] = Solve(cases[i]));
        return results;
    }
}
