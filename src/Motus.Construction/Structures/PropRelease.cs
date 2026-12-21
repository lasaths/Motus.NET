namespace Motus.Construction.Structures;

/// <summary>Global force and moment equilibrium check about a common origin (SI: N, N·m).</summary>
public sealed record GlobalEquilibrium(
    (double X, double Y, double Z) OriginM,
    (double X, double Y, double Z) ExternalForceN,
    (double X, double Y, double Z) ExternalMomentNm,
    (double X, double Y, double Z) ReactionForceN,
    (double X, double Y, double Z) ReactionMomentNm)
{
    public (double X, double Y, double Z) ForceResidualN =>
        (ExternalForceN.X + ReactionForceN.X, ExternalForceN.Y + ReactionForceN.Y, ExternalForceN.Z + ReactionForceN.Z);

    public (double X, double Y, double Z) MomentResidualNm =>
        (ExternalMomentNm.X + ReactionMomentNm.X, ExternalMomentNm.Y + ReactionMomentNm.Y, ExternalMomentNm.Z + ReactionMomentNm.Z);

    public double ForceResidualNormN => FrameSolution.Norm(ForceResidualN.X, ForceResidualN.Y, ForceResidualN.Z);
    public double MomentResidualNormNm => FrameSolution.Norm(MomentResidualNm.X, MomentResidualNm.Y, MomentResidualNm.Z);
}

public sealed partial class PreparedFrame
{
    // Remove whole spring-only supports at unchanged topology and external load.
    public static FrameSolution ReleaseProps(FrameSolution state, IReadOnlySet<string> nodes)
    {
        if (!TryReleaseProps(state, nodes, out var released, out _, out var note))
            throw new InvalidOperationException(note);
        return released!;
    }

    public static bool TryReleaseProps(FrameSolution state, IReadOnlySet<string> nodes,
        out FrameSolution? released, out FrameStatus status, out string note)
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
        if (bare.Status != FrameStatus.Success)
        {
            released = null;
            status = bare.Status;
            note = bare.Note;
            return false;
        }
        var imbalance = new double[6 * bare.pos.Count];
        foreach (var id in ids)
            for (var d = 0; d < 6; d++)
                imbalance[6 * bare.NodeIndex(id) + d] = -state.Reactions[id][d];
        var delta = bare.SolveCore(Array.Empty<MemberWrench>(), _ => false, imbalance);
        released = bare.Sum(bare.MapFrom(state, ids), delta);
        status = FrameStatus.Success;
        note = "ok";
        return true;
    }

    /// <summary>
    /// Verify global static force and moment equilibrium about <paramref name="origin"/> (default world origin)
    /// comparing total self-weight plus <paramref name="externalLoads"/> against all support reactions in
    /// <paramref name="solution"/>. Reactions follow the convention: force/moment exerted by the support on the structure.
    /// </summary>
    public GlobalEquilibrium CheckGlobalEquilibrium(FrameSolution solution,
        IReadOnlyList<MemberWrench>? externalLoads = null, (double X, double Y, double Z) origin = default)
    {
        ArgumentNullException.ThrowIfNull(solution);
        if (solution.Frame.Model != Model)
            throw new ArgumentException("solution belongs to another frame", nameof(solution));
        double fx = 0, fy = 0, fz = 0, mx = 0, my = 0, mz = 0;
        var (gx, gy, gz) = Model.Gravity;
        for (var ei = 0; ei < elements.Count; ei++)
        {
            var e = elements[ei];
            if (e.Section.MassPerMetre <= 0) continue;
            var mass = e.Section.MassPerMetre * e.L;
            double efx = mass * gx, efy = mass * gy, efz = mass * gz;
            double rx = 0.5 * (e.Start.X + e.End.X) - origin.X;
            double ry = 0.5 * (e.Start.Y + e.End.Y) - origin.Y;
            double rz = 0.5 * (e.Start.Z + e.End.Z) - origin.Z;
            fx += efx; fy += efy; fz += efz;
            mx += ry * efz - rz * efy;
            my += rz * efx - rx * efz;
            mz += rx * efy - ry * efx;
        }
        if (externalLoads is not null)
        {
            foreach (var w in externalLoads)
            {
                var (ei, xi) = Locate(w.MemberId, w.T);
                var e = elements[ei];
                double px = e.Start.X + xi * (e.End.X - e.Start.X) - origin.X;
                double py = e.Start.Y + xi * (e.End.Y - e.Start.Y) - origin.Y;
                double pz = e.Start.Z + xi * (e.End.Z - e.Start.Z) - origin.Z;
                fx += w.Fx; fy += w.Fy; fz += w.Fz;
                mx += py * w.Fz - pz * w.Fy + w.Mx;
                my += pz * w.Fx - px * w.Fz + w.My;
                mz += px * w.Fy - py * w.Fx + w.Mz;
            }
        }
        double rfx = 0, rfy = 0, rfz = 0, rmx = 0, rmy = 0, rmz = 0;
        var nodesById = Model.Nodes.ToDictionary(n => n.Id, StringComparer.Ordinal);
        foreach (var (nodeId, r) in solution.Reactions)
        {
            var n = nodesById[nodeId];
            double rx = n.X - origin.X, ry = n.Y - origin.Y, rz = n.Z - origin.Z;
            rfx += r[0]; rfy += r[1]; rfz += r[2];
            rmx += ry * r[2] - rz * r[1] + r[3];
            rmy += rz * r[0] - rx * r[2] + r[4];
            rmz += rx * r[1] - ry * r[0] + r[5];
        }
        return new GlobalEquilibrium(origin, (fx, fy, fz), (mx, my, mz), (rfx, rfy, rfz), (rmx, rmy, rmz));
    }
}