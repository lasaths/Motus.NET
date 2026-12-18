using Motus.Construction.Search;
using Motus.Construction.Structures;
using Key = Motus.Construction.BambooIcdMotion.MotionKey;

namespace Motus.Construction;

public static partial class BambooBuildSearch
{
    /// <summary>Opt-in bounded minimisation over confirmed sequences and motion paths.
    /// Rates, drive loads and normalisation scales are illustrative engineering inputs.</summary>
    public sealed record Objective
    {
        public int MaxPlans { get; init; } = 8;
        public int MotionTrials { get; init; } = 2;
        public double TimeWeight { get; init; } = 1;
        public double UtilisationWeight { get; init; } = 1;
        public double DeflectionWeight { get; init; } = 1;
        public double EnergyWeight { get; init; } = 1;
        public double ReferenceSeconds { get; init; } = 120;
        public double ReferenceJoules { get; init; } = 1200;
        public double JointDegPerSecond { get; init; } = 60;
        public double JawMmPerSecond { get; init; } = 40;
        public double SwapSeconds { get; init; } = 0.6;
        public double IdleWatts { get; init; } = 5;
        public double EquivalentTorqueNm { get; init; } = 1;
        public double JawForceN { get; init; } = 10;

        internal void Validate()
        {
            if (MaxPlans < 1) throw new ArgumentOutOfRangeException(nameof(MaxPlans));
            if (MotionTrials < 1) throw new ArgumentOutOfRangeException(nameof(MotionTrials));
            StructuralInputs.Limit(ReferenceSeconds, nameof(ReferenceSeconds), true);
            StructuralInputs.Limit(ReferenceJoules, nameof(ReferenceJoules), true);
            StructuralInputs.Limit(JointDegPerSecond, nameof(JointDegPerSecond), true);
            StructuralInputs.Limit(JawMmPerSecond, nameof(JawMmPerSecond), true);
            StructuralInputs.Limit(SwapSeconds, nameof(SwapSeconds));
            StructuralInputs.Limit(IdleWatts, nameof(IdleWatts));
            StructuralInputs.Limit(EquivalentTorqueNm, nameof(EquivalentTorqueNm));
            StructuralInputs.Limit(JawForceN, nameof(JawForceN));
            StructuralInputs.Limit(TimeWeight, nameof(TimeWeight));
            StructuralInputs.Limit(UtilisationWeight, nameof(UtilisationWeight));
            StructuralInputs.Limit(DeflectionWeight, nameof(DeflectionWeight));
            StructuralInputs.Limit(EnergyWeight, nameof(EnergyWeight));
            StructuralInputs.Limit(TimeWeight + UtilisationWeight + DeflectionWeight + EnergyWeight, "weight sum", true);
        }

        internal Cost Segment(Key a, Key b)
        {
            double travel = 0, longest = 0;
            for (var j = 0; j < a.Q.Length; j++)
            {
                var degrees = Math.Abs(b.Q[j] - a.Q[j]);
                travel += degrees;
                longest = Math.Max(longest, degrees);
            }
            var left = Math.Abs(b.GL - a.GL);
            var right = Math.Abs(b.GR - a.GR);
            var seconds = Math.Max(longest / JointDegPerSecond, Math.Max(left, right) / JawMmPerSecond);
            if (a.Base != b.Base && a.Base is not null && b.Base is not null) seconds += SwapSeconds;
            var joules = IdleWatts * seconds + EquivalentTorqueNm * travel * Math.PI / 180 + JawForceN * (left + right) / 1000;
            return new(seconds, 0, 0, joules);
        }

        internal double Score(Cost cost, double allowableM)
        {
            var value = (TimeWeight * cost.Seconds / ReferenceSeconds + UtilisationWeight * cost.PeakStressRatio
                + DeflectionWeight * cost.PeakDeflectionM / allowableM + EnergyWeight * cost.Joules / ReferenceJoules)
                / (TimeWeight + UtilisationWeight + DeflectionWeight + EnergyWeight);
            if (!double.IsFinite(value + cost.Seconds + cost.Joules)) throw new ArithmeticException("Non-finite assembly cost");
            return value;
        }
    }

    /// <summary>Estimated execution time and drive work, peak stress utilisation and governing displacement.</summary>
    public readonly record struct Cost(double Seconds, double PeakStressRatio, double PeakDeflectionM, double Joules)
    {
        internal Cost Add(Cost b) => new(Seconds + b.Seconds, Math.Max(PeakStressRatio, b.PeakStressRatio),
            Math.Max(PeakDeflectionM, b.PeakDeflectionM), Joules + b.Joules);
    }

    public sealed record Alternative(IReadOnlyList<Choice> Order, Cost Cost, double Score);
    public sealed record OptimisationReport(Alternative Best, IReadOnlyList<Alternative> Evaluated,
        int Pruned, int ReplayFailures, string StopReason);

    sealed class Peaks(BambooFrameStability.Settings settings)
    {
        public Cost Value { get; private set; }

        public void Observe(FrameSolution? solution)
        {
            if (solution is null) return;
            var ratio = solution.MaxStressPa / settings.MaxStressPa;
            if (settings.MaxShearPa is double limit && limit > 0) ratio = Math.Max(ratio, solution.MaxShearPa / limit);
            Value = Value.Add(new Cost(0, ratio, solution.GoverningDrift(settings.CheckSecondOrderDrift).TranslationM, 0));
        }
    }

    // All four terms are monotone under extension. A prefix cannot improve on its own score.
    static BacktrackSearch<Move, Choice, BambooTrussPlanner.DeepCheckpoint>.Result Optimise(
        Adapter adapter, BambooTrussPlanner p, Options options, int total, Action<string> log, out OptimisationReport? report)
    {
        var objective = options.Optimisation!;
        var order = new List<Choice>();
        var prefix = new List<Choice>();
        var evaluated = new List<Alternative>();
        Alternative? best = null;
        BambooTrussPlanner.DeepCheckpoint? winner = null;
        int confirmed = 0, rejected = 0, pruned = 0, failures = 0;
        string? Limit() => evaluated.Count >= objective.MaxPlans ? "plan limit"
            : confirmed + rejected >= options.MaxConfirmations ? "confirmation limit"
            : rejected >= options.MaxRejected ? "rejection limit" : null;

        void Explore(Choice? pending, Cost cost)
        {
            var score = objective.Score(cost, options.Stability!.MaxDeflectionM);
            if (order.Count == total)
            {
                p.StampTimes();
                var scan = new BambooTrussScan(p.StructuralCell, p.Keys, BambooTrussMotion.CyclesOf(p),
                    BambooTrussLayout.Members, BambooTrussLayout.JawClosedMm, constraints: p.Constraints).RunToEnd();
                if (scan.FirstHit is not null || scan.TrackMiss is not null) { failures++; return; }
                var plan = new Alternative(order.ToArray(), cost, score);
                evaluated.Add(plan);
                log($"plan {evaluated.Count}: score {score:G6}, {cost.Seconds:F2} s, stress ratio {cost.PeakStressRatio:G5}, {cost.PeakDeflectionM * 1000:F3} mm, {cost.Joules:F2} J");
                if (best is null || score < best.Score)
                {
                    best = plan;
                    winner = p.SaveDeep();
                    SaveCheckpoint(options.CheckpointPath, order, true);
                }
                return;
            }
            if (best is not null && score >= best.Score) { pruned++; return; }
            if (Limit() is not null) return;
            var candidates = adapter.For(order, pending, true).OrderByDescending(c => c.Resumed).ThenBy(c => c.Rank).ToList();
            var retry = new List<Candidate<Move>>();
            for (var trial = 0; trial < objective.MotionTrials; trial++)
            {
                foreach (var candidate in trial == 0 ? candidates : retry)
                {
                    if (Limit() is not null) return;
                    if (trial == 0 && !candidate.Pre()) continue;
                    var saved = adapter.Save();
                    p.AdvanceMotionTrial(trial);
                    var start = p.RandomCalls;
                    var first = p.Keys.Count;
                    var result = adapter.Confirm(candidate.Value, order, pending, false);
                    if (trial == 0 && p.RandomCalls > start) retry.Add(candidate);
                    if (result.Verdict == Verdict.Yes)
                    {
                        confirmed++;
                        var next = cost.Add(adapter.LastPeaks);
                        for (var i = Math.Max(first, 1); i < p.Keys.Count; i++)
                            next = next.Add(objective.Segment(p.Keys[i - 1], p.Keys[i]));
                        if (result.Places)
                        {
                            order.Add(result.Choice!);
                            if (order.Count > prefix.Count && order.Count < total)
                            {
                                prefix = order.ToList();
                                if (best is null) SaveCheckpoint(options.CheckpointPath, prefix, false);
                            }
                        }
                        Explore(result.Places ? null : result.Choice, next);
                        if (result.Places) order.RemoveAt(order.Count - 1);
                    }
                    else rejected++;
                    adapter.Restore(saved);
                }
                if (retry.Count == 0) break;
            }
        }

        Explore(null, default);
        var stop = Limit() ?? "candidate search exhausted";
        if (winner is not null) p.RollbackDeep(winner);
        report = best is null ? null : new(best, evaluated.ToArray(), pruned, failures, stop);
        log($"optimisation: {evaluated.Count} feasible, {pruned} pruned, {failures} replay failures, {stop}");
        return new(best is not null, best?.Order.ToList() ?? prefix, confirmed, rejected, 0, stop);
    }
}
