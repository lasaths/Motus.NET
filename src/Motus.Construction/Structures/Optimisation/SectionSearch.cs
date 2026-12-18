using Motus.Geometry;

namespace Motus.Construction.Structures;

/// <summary>One discrete material, profile and local roll choice for a named member.</summary>
public sealed record SectionChoice(string MemberId, ElasticMaterial Material, SectionProfile Profile, double RollRad = 0);
public sealed record SectionCandidate(string Id, IReadOnlyList<SectionChoice> Choices);
public sealed record StageLoad(int Stage, string Name, IReadOnlyList<MemberWrench> Loads);
public sealed record StageRobotPose(int Stage, string Name, KinematicTree Tree, IReadOnlyList<LinkMass> Masses,
    IReadOnlyList<double> Q, RobotAttachment Mount, CouplingOptions? Limits = null);
public sealed record CaseCheck(int Stage, string Name, DesignCheck Check);

public sealed record SectionEvaluation(string Id, FrameModel Model, double MassKg, IReadOnlyList<CaseCheck> Checks)
{
    public bool Feasible => Checks.Count > 0 && Checks.All(x => x.Check.Status == CheckStatus.Passed);
}

public sealed record SectionStudy(IReadOnlyList<SectionEvaluation> Results)
{
    public SectionEvaluation? Best => Results.Where(r => r.Feasible).MinBy(r => r.MassKg);
}

/// <summary>Minimum physical member mass over an explicit set of staged designs. Stable ties use input order.</summary>
public static class SectionSearch
{
    public static SectionStudy Run(FrameModel model, IReadOnlyList<AssemblyStage> stages,
        IReadOnlyList<SectionCandidate> candidates, IReadOnlyList<StageLoad> cases, DesignCriteria criteria,
        int workers = 1, CancellationToken cancellation = default, IFrameAnalysis? analysis = null,
        IReadOnlyList<StageRobotPose>? robots = null)
    {
        criteria.Validate();
        if (workers < 1) throw new ArgumentOutOfRangeException(nameof(workers));
        if (candidates.Count == 0 || candidates.Select(x => x.Id).Distinct().Count() != candidates.Count)
            throw new ArgumentException("Supply uniquely named designs.", nameof(candidates));
        var nodes = model.Nodes.ToDictionary(n => n.Id);
        var members = model.Members.ToDictionary(m => m.Id);
        if (members.Count == 0 || !members.Keys.ToHashSet().SetEquals(stages.SelectMany(s => s.AddedMembers)))
            throw new ArgumentException("Stages must install every member.", nameof(stages));
        foreach (var load in cases)
        {
            if (load.Stage < 0 || load.Stage >= stages.Count) throw new ArgumentOutOfRangeException(nameof(cases));
            var active = stages.Take(load.Stage + 1).SelectMany(s => s.AddedMembers).ToHashSet();
            if (load.Loads.Any(w => !active.Contains(w.MemberId))) throw new ArgumentException("Load on inactive member.", nameof(cases));
        }
        robots ??= Array.Empty<StageRobotPose>();
        foreach (var pose in robots)
        {
            if (pose.Stage < 0 || pose.Stage >= stages.Count ||
                !stages.Take(pose.Stage + 1).SelectMany(s => s.AddedMembers).Contains(pose.Mount.MemberId))
                throw new ArgumentException("Robot mount requires an active member.", nameof(robots));
            if (pose.Tree.Links.Any(link => !pose.Masses.Any(m => m.Link == link.Name)))
                throw new ArgumentException("Supply every link mass, including explicit zeros.", nameof(robots));
        }
        foreach (var candidate in candidates)
        {
            ArgumentException.ThrowIfNullOrWhiteSpace(candidate.Id);
            var ids = new HashSet<string>();
            foreach (var c in candidate.Choices)
                if (!ids.Add(c.MemberId) || !members.ContainsKey(c.MemberId) || !double.IsFinite(c.RollRad))
                    throw new ArgumentException($"Invalid assignment to '{c.MemberId}'.", nameof(candidates));
        }

        double Mass(FrameMember m)
        {
            var a = nodes[m.NodeA];
            var b = nodes[m.NodeB];
            return (m.PhysicalLengthM ?? FrameSolution.Norm(b.X-a.X, b.Y-a.Y, b.Z-a.Z)) * m.Section.MassPerMetre;
        }

        var solver = analysis ?? new ElasticFrameAnalysis();
        var results = new SectionEvaluation[candidates.Count];
        void Evaluate(int i)
        {
            var candidate = candidates[i];
            var changes = candidate.Choices.ToDictionary(x => x.MemberId);
            var design = model with { Members = model.Members.Select(m => changes.TryGetValue(m.Id, out var c)
                ? m with { Section = c.Profile.WithMaterial(c.Material), RollRad = c.RollRad } : m).ToArray() };
            var staged = solver.PrepareStages(design, stages);
            var checks = new List<CaseCheck>();
            void Check(int k, string name, FrameSolution solution)
            {
                foreach (var check in FrameVerification.Evaluate(solution, criteria))
                    checks.Add(new(k, name, check));
            }
            if (staged.Status != FrameStatus.Success)
                checks.Add(new(-1, "Preparation", new("Staging", staged.Status == FrameStatus.IncompatibleAttachment
                    ? CheckStatus.Failed : CheckStatus.NumericalFailure, null, null, Note: staged.Note)));
            else for (var k = 0; k < stages.Count; k++)
            {
                cancellation.ThrowIfCancellationRequested();
                var frame = staged.Stage(k);
                Check(k, "Self-weight", frame.SelfWeight!);
                foreach (var pose in robots.Where(x => x.Stage == k))
                {
                    var r = StructureMountedRobot.Evaluate(frame, new TreeForwardKinematics(pose.Tree),
                        pose.Masses, pose.Q, pose.Mount, pose.Limits);
                    if (r.Status != FrameStatus.Success || !r.WithinLimits || r.Solution is null)
                        checks.Add(new(k, pose.Name, new("Robot", r.Status == FrameStatus.Success
                            ? CheckStatus.Failed : CheckStatus.NumericalFailure, null, null, pose.Mount.MemberId,
                            string.Join("; ", r.Diagnostics))));
                    else Check(k, pose.Name, r.Solution);
                }
                foreach (var load in cases.Where(x => x.Stage == k)) Check(k, load.Name, frame.Solve(load.Loads));
            }
            var mass = design.Members.Sum(Mass);
            if (!double.IsFinite(mass)) throw new ArithmeticException("Invalid design mass.");
            results[i] = new(candidate.Id, design, mass, checks);
        }

        if (workers == 1)
            for (var i = 0; i < results.Length; i++) { cancellation.ThrowIfCancellationRequested(); Evaluate(i); }
        else Parallel.For(0, results.Length, new ParallelOptions { MaxDegreeOfParallelism = workers, CancellationToken = cancellation }, Evaluate);
        return new(results);
    }
}
