namespace Motus.Construction.Structures;

/// <summary>One elastic restraint to ground in a global translation or rotation.</summary>
internal sealed record TemporarySpring(string NodeId, FrameDofs Axis, double Stiffness, double Rest)
{
    internal int Index => Axis switch
    {
        FrameDofs.Ux => 0, FrameDofs.Uy => 1, FrameDofs.Uz => 2,
        FrameDofs.Rx => 3, FrameDofs.Ry => 4, FrameDofs.Rz => 5,
        _ => throw new ArgumentException("Select one spring axis", nameof(Axis))
    };

    internal static TemporarySpring Install(FrameSolution state, string node, FrameDofs axis, double stiffness)
    {
        var spring = new TemporarySpring(node, axis, stiffness, 0);
        return spring with { Rest = state.U[6 * state.Frame.NodeIndex(node) + spring.Index] };
    }

    internal double Reaction(FrameSolution state) =>
        Stiffness * (Rest - state.U[6 * state.Frame.NodeIndex(NodeId) + Index]);
}

public sealed partial class PreparedFrame
{
    // Rebuild from the permanent model and complete current load set at each event.
    internal static FrameSolution SolveWithTemporarySupports(FrameModel permanent,
        IReadOnlyList<MemberWrench> loads, params TemporarySpring[] active)
    {
        var supports = permanent.Supports.ToList();
        foreach (var spring in active)
        {
            if (!(spring.Stiffness > 0) || !double.IsFinite(spring.Stiffness) ||
                !double.IsFinite(spring.Rest) || !double.IsFinite(spring.Rest * spring.Stiffness))
                throw new ArgumentOutOfRangeException(nameof(active));
            if (permanent.Supports.Any(s => s.NodeId == spring.NodeId && (s.Fixed & spring.Axis) != 0))
                throw new ArgumentException("Spring axis already fixed", nameof(active));
            var k = new double[6];
            k[spring.Index] = spring.Stiffness;
            supports.Add(new FrameSupport(spring.NodeId, FrameDofs.None, k));
        }

        var frame = Prepare(permanent with { Supports = supports });
        if (frame.Status != FrameStatus.Success) throw new InvalidOperationException(frame.Note);
        var preload = new double[frame.pos.Count * 6];
        foreach (var spring in active)
        {
            var i = 6 * frame.NodeIndex(spring.NodeId) + spring.Index;
            preload[i] += spring.Stiffness * spring.Rest;
            if (!double.IsFinite(preload[i])) throw new ArgumentOutOfRangeException(nameof(active));
        }
        return frame.SolveCore(loads, _ => true, preload);
    }
}
