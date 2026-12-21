namespace Motus.Construction.Structures;

public sealed partial class PreparedFrame
{
    // Remove whole spring-only supports at unchanged topology and external load.
    internal static FrameSolution ReleaseProps(FrameSolution state, IReadOnlySet<string> nodes)
    {
        var model = state.Frame.Model;
        var ids = nodes.ToHashSet(StringComparer.Ordinal);
        foreach (var id in ids)
        {
            var supports = model.Supports.Where(s => s.NodeId == id).ToArray();
            if (supports.Length == 0 || supports.Any(s => s.Fixed != FrameDofs.None ||
                s.Springs is null || !s.Springs.Any(k => k > 0)))
                throw new ArgumentException("Only spring-only nodes can be released", nameof(nodes));
        }
        var bare = Prepare(model with
        {
            Supports = model.Supports.Where(s => !ids.Contains(s.NodeId)).ToArray()
        });
        if (bare.Status != FrameStatus.Success) throw new InvalidOperationException(bare.Note);
        var imbalance = new double[6 * bare.pos.Count];
        foreach (var id in ids)
            for (var d = 0; d < 6; d++)
                imbalance[6 * bare.NodeIndex(id) + d] = -state.Reactions[id][d];
        var delta = bare.SolveCore(Array.Empty<MemberWrench>(), _ => false, imbalance);
        return bare.Sum(bare.MapFrom(state, ids), delta);
    }
}
