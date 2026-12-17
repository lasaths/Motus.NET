using Motus.Construction.Structures;
using Motus.Geometry;
using K = Motus.Construction.BambooGripKinematics;
using Motus.Core;
using Motus.Construction.Search;

namespace Motus.Construction;

/// <summary>
/// Derives the build order and the walk / relay sequence from the structure graph and the reach map, instead of a
/// hand-ordered task list. Depth-first over build states (placed members + where the robot stands): at each state the
/// frontier members (<see cref="BambooStructureGraph.Frontier"/>) are ranked by the cheapest way the reach map — with
/// the real set of fixed members of that state — allows: direct from where the robot stands, one targeted-landing walk,
/// or one relay (park in a node connector; candidates = the scene check's single-park options). A reach-map pass is
/// necessary, not sufficient: every choice is confirmed with the real planner (Motus-clear, PTP) before it is kept, and
/// rolled back (planner state and random stream) when it or anything after it fails.
/// </summary>
public static class BambooBuildSearch
{
    /// <summary>How a member is built: from where the robot stands, after a targeted landing, via a relay park, or after an
    /// anchor-to-anchor walk (<see cref="Options.AnchorWalks"/>).
    /// <see cref="Mode.Reposition"/> is a walk-only move (<see cref="Options.Reposition"/>); it never appears in
    /// <see cref="Result.Order"/> — it is recorded on the next choice (<see cref="Choice.RepositionTo"/>).</summary>
    public enum Mode { Direct, Land, Relay, Walk, Reposition }

    /// <summary>One confirmed choice. <paramref name="Relay"/>: the relay id (<see cref="Mode.Relay"/>) or the anchor walked to (<see cref="Mode.Walk"/>).</summary>
    public sealed record Choice(string MemberId, Mode Mode, string? Relay, bool WalkToPark, bool WalkToPlace, string Note)
    {
        /// <summary>Walk-only reposition made just before this choice (<see cref="Options.Reposition"/>): the foothold
        /// (anchor name or member id) L walked to, and the clamp parameter on it (null = none).</summary>
        public string? RepositionTo { get; init; }
        public double RepositionF { get; init; }
    }

    public sealed record Result(List<BambooIcdMotion.TaskEdit> Tasks, List<Choice> Order, List<string> Log, bool Complete,
        int Confirmed, int Rejected, double Seconds)
    {
        public int Attempts => Confirmed + Rejected;
        public string StopReason { get; init; } = "";
        /// <summary>Confirmations whose short RRT stage ran out (<see cref="Options.StagedRrtIters"/>): deferred, not rejected.</summary>
        public int Deferred { get; init; }
    }

    public sealed record Options
    {
        /// <summary>Grid for reach-map sites on fixed canes (fraction of half length − 3 cm) and clamp rolls.</summary>
        public IReadOnlyList<double> CaneOffsets { get; init; } = new[] { -1.0, -0.5, 0.0, 0.5, 1.0 };
        public IReadOnlyList<double> Rolls { get; init; } = Enumerable.Range(0, 8).Select(i => i * 45.0).ToArray();
        /// <summary>Stop after this many rejected planner confirmations (the search reports how far it got).</summary>
        public int MaxRejected { get; init; } = 40;
        /// <summary>Total planner confirmations, including successful choices whose continuation reaches a dead end.</summary>
        public int MaxConfirmations { get; init; } = 1000;

        /// <summary>
        /// Staged confirmation (off by default; it changes the order candidates are kept in). Each candidate is first
        /// confirmed with one RRT-Connect attempt of <see cref="StagedRrtIters"/> iterations; the IK, end-pose,
        /// direct-segment and fold-via checks run first, as always.
        /// <list type="bullet">
        /// <item>Short stage succeeds and no transit ran out: kept. The motion is the one the full budget plans (same
        /// random stream, same first attempt), so the replay plans it too.</item>
        /// <item>Short stage fails and no transit ran out: rejected (the full budget fails the same way).</item>
        /// <item>A transit ran out (whether or not a planner fallback then passed): "not yet", neither confirmed nor
        /// rejected, and no full budget in the same confirmation — RRT cannot prove there is no path.</item>
        /// </list>
        /// A "not yet" candidate gets the full budget only while its build state is on the deepest branch (the current
        /// best prefix), after the other candidates of that state. If the search ends exhausted with candidates left
        /// off the deepest branch, one more pass gives every "not yet" candidate the full budget.
        /// A resumed choice (<see cref="ResumeAt"/>) is confirmed at the full budget. Collision checking is unchanged.
        /// </summary>
        public bool StagedConfirm { get; init; }
        /// <summary>RRT-Connect iterations of the short stage (<see cref="StagedConfirm"/>); one attempt.</summary>
        public int StagedRrtIters { get; init; } = 150;
        /// <summary>
        /// Walk-only reposition (off by default): when the robot cannot reach a frontier member from where it stands,
        /// also try walking L to another foothold (an anchor, a fixed member, or any placed member with
        /// <see cref="PlacedFootholds"/>) without placing a cane, then build from there. Targets are prefiltered with
        /// the reach map and ranked by the route length over the foothold graph; at most one reposition between two
        /// placements.
        /// </summary>
        public bool Reposition { get; init; }
        /// <summary>Reposition targets tried per build state (nearest route first).</summary>
        public int MaxRepositions { get; init; } = 3;

        internal Options Validate()
        {
            if (StagedRrtIters < 1) throw new ArgumentOutOfRangeException(nameof(StagedRrtIters));
            if (MaxRepositions < 0) throw new ArgumentOutOfRangeException(nameof(MaxRepositions));
            if (MaxRejected < 0) throw new ArgumentOutOfRangeException(nameof(MaxRejected));
            if (MaxConfirmations < 0) throw new ArgumentOutOfRangeException(nameof(MaxConfirmations));
            if (CaneOffsets is null || CaneOffsets.Count == 0 || CaneOffsets.Count > 64
                || CaneOffsets.Any(f => !double.IsFinite(f) || f < -1 || f > 1))
                throw new ArgumentException("Cane offsets must contain 1–64 finite fractions in [-1, 1].", nameof(CaneOffsets));
            if (Rolls is null || Rolls.Count == 0 || Rolls.Count > 72 || Rolls.Any(r => !double.IsFinite(r)))
                throw new ArgumentException("Clamp rolls must contain 1–72 finite angles in degrees.", nameof(Rolls));
            if (CaneOffsets.Count * Rolls.Count > 512)
                throw new ArgumentException("The grid must contain at most 512 sites per cane.");
            return this;
        }

        /// <summary>
        /// Write the choices made so far (with the layout fingerprint) to this file after every confirmed choice and at
        /// the end, so an interrupted search can resume (<see cref="LoadCheckpoint"/> → <see cref="ResumeAt"/>).
        /// </summary>
        public string? CheckpointPath { get; init; }
        /// <summary>
        /// Choices of an earlier (possibly interrupted) run: at each depth the recorded choice is tried first, so the
        /// recorded prefix is re-confirmed without re-trying the alternatives that were rejected before it.
        /// </summary>
        public IReadOnlyList<Choice>? ResumeAt { get; init; }
        /// <summary>
        /// Physics-aware sequencing (null = off, the default): drop frontier members whose partial structure fails
        /// <see cref="BambooFrameStability.Check"/> under self-weight, demote candidates by their sag
        /// (<see cref="BambooFrameStability.Settings.RankPerMetre"/>), and reject a confirmed choice when a member the
        /// robot clamps on during it fails under the robot load.
        /// </summary>
        public BambooFrameStability.Settings? Stability { get; init; }
        /// <summary>
        /// Task-and-motion search aids (null = off, the default): lazy reach preconditions, failure memory, an outcome
        /// log and a confirm-rate prior from earlier logs. Every kept choice is still confirmed by the planner.
        /// </summary>
        public TampSettings? Tamp { get; init; }
        /// <summary>
        /// Also try walking L from the anchor it stands on to another anchor (<see cref="BambooTrussPlanner.WalkToAnchor"/>)
        /// and building from there, for anchors whose reach-map sites reach the stock and the member. Off by default.
        /// </summary>
        public bool AnchorWalks { get; init; }
        /// <summary>
        /// Rank candidates nearest the robot first (place + stock distance from the stand) instead of farthest from the
        /// start support first. Off by default; helps structures the robot must walk across (grid shells, many stock spots).
        /// </summary>
        public bool NearestFirst { get; init; }
        /// <summary>
        /// Let the grippers land and walk on every placed member, not only on members the rigidity test calls fixed
        /// (<see cref="BambooStructureGraph.Fixed"/>); the planner runs with <see cref="MotionConstraints.FixedMemberRule"/>
        /// off. Off by default. Approximate: with pin joints a placed ring can still be a first-order mechanism (e.g. the
        /// interior of a diagrid grid shell), and this option treats it as a rigid foothold. Collision checking is unchanged.
        /// Replay the result with the same rule (<see cref="AssemblyPlanner"/> does this when the option is on).
        /// </summary>
        public bool PlacedFootholds { get; init; }
        /// <summary>
        /// Before confirming a landing, ask the planner for its one-step landing candidates
        /// (<see cref="BambooTrussPlanner.LandingCandidates"/>, pure IK) and skip the landing when there are none, instead
        /// of counting a rejection. Off by default. The reach-grid precondition is optimistic (any fixed-member site within
        /// two arm reaches); this is the real one-step test, so the skipped landings are the ones the planner would reject
        /// with "0 IK candidates". Collision checking is unchanged.
        /// </summary>
        public bool LandPrecheck { get; init; }
        /// <summary>
        /// Before confirming a relay, skip it (no rejection counted) unless, by IK only, the stand or a one-step landing
        /// (<see cref="BambooTrussPlanner.LandingCandidates"/>) reaches the stock and the park, and the stand or a one-step
        /// landing reaches the member's place. Off by default. The reach-grid relay precondition has no step limit; this is
        /// the one-step test the planner's landings use. Collision checking is unchanged.
        /// </summary>
        public bool RelayPrecheck { get; init; }
        /// <summary>
        /// Most-constrained member first (off by default): rank candidates by how few stand spots (anchors and members
        /// fixed in the finished structure) reach both the member's stock and its place by IK, then by mode and distance
        /// as before. A member that only a few stands can build is placed while the robot is next to one, instead of
        /// after the robot has walked away. Collision checking is unchanged.
        /// </summary>
        public bool ConstrainedFirst { get; init; }
    }

    /// <summary>Settings for <see cref="Options.Tamp"/>.</summary>
    public sealed record TampSettings
    {
        /// <summary>Check a candidate's reach precondition (clamp site, landing, relay) only when it is next to be confirmed, memoised; same choices as the eager check.</summary>
        public bool LazyPreconditions { get; init; } = true;
        /// <summary>Skip a candidate the planner already rejected in the same build state (placed set + stand). Heuristic: the planner's random stream may differ.</summary>
        public bool FailureMemory { get; init; } = true;
        /// <summary>Skip a build state (placed set + stand) already found to be a dead end. Heuristic for the same reason.</summary>
        public bool DeadEndMemory { get; init; } = true;
        /// <summary>Append one JSON line per planner confirmation (candidate, build state, rank, outcome, seconds) to this file.</summary>
        public string? OutcomeLogPath { get; init; }
        /// <summary>Earlier outcome logs; candidates are ordered with their smoothed confirm rate (null = no prior).</summary>
        public IReadOnlyList<string>? PriorLogPaths { get; init; }
        /// <summary>Rank added per unit of −ln p̂ (p̂ = smoothed confirm rate of the member and mode); 0 ignores the logs.</summary>
        public double PriorWeight { get; init; } = 1.0;

        internal TampSettings Validate()
        {
            if (!double.IsFinite(PriorWeight) || PriorWeight < 0) throw new ArgumentOutOfRangeException(nameof(PriorWeight));
            return this;
        }
    }

    /// <summary>A saved search state: the layout it belongs to and the confirmed choices in order.</summary>
    public sealed record Checkpoint(string Fingerprint, List<Choice> Order, bool Complete);

    /// <summary>Choices saved by <see cref="Options.CheckpointPath"/>, or null when missing, unreadable or for another layout.</summary>
    public static List<Choice>? LoadCheckpoint(string path)
    {
        try
        {
            if (!File.Exists(path)) return null;
            var c = System.Text.Json.JsonSerializer.Deserialize<Checkpoint>(File.ReadAllText(path));
            return c is not null && c.Fingerprint == BambooTrussMotion.LayoutFingerprint ? c.Order : null;
        }
        catch (Exception e) when (e is System.Text.Json.JsonException or IOException) { return null; }
    }

    static void SaveCheckpoint(string? path, List<Choice> order, bool complete)
    {
        if (path is null) return;
        var tmp = path + ".tmp";
        File.WriteAllText(tmp, System.Text.Json.JsonSerializer.Serialize(new Checkpoint(BambooTrussMotion.LayoutFingerprint, order.ToList(), complete)));
        File.Move(tmp, path, overwrite: true);
    }

    internal sealed class Grid
    {
        public List<BambooReachMap.ClampSite> Sites = new();
        public List<string> Owner = new();          // anchor column name or member id
        public Dictionary<string, int> Line = new(); // "stock", member id, relay id
        public List<BambooReachMap.TargetLine> Targets = new();
        public BambooReachMap.Reach[,] R = new BambooReachMap.Reach[0, 0];
        public bool?[,]? Lazy;                       // memo when cells are queried on demand
        public bool Ok(int s, string line)
        {
            if (!Line.TryGetValue(line, out var l)) return false;
            if (Lazy is null) return R[s, l].Ik;
            return Lazy[s, l] ??= new BambooReachMap().Query(Sites[s], Targets[l]).Ik;
        }
    }

    public static Result Run(BambooIcdCell cell, Options? options = null, Action<string>? log = null)
    {
        ArgumentNullException.ThrowIfNull(cell);
        var o = (options ?? new Options()).Validate();
        var clock = System.Diagnostics.Stopwatch.StartNew();
        var graph = BambooStructureGraph.FromLayout();
        var lines = new List<string>();
        void Log(string s) { lines.Add(s); log?.Invoke(s); }

        var stability = o.Stability?.Validate();
        var tamp = o.Tamp?.Validate();
        if (o.MaxRejected == 0 || o.MaxConfirmations == 0)
        {
            const string reason = "planner confirmation budget is zero";
            Log($"build search: incomplete — 0/{graph.Edges.Count} placed; {reason}");
            return new Result(new(), new(), lines, false, 0, 0, clock.Elapsed.TotalSeconds) { StopReason = reason };
        }

        // Scene check: optimistic necessary condition, and the relay candidate sets.
        var check = BambooSceneCheck.Run(null, BambooTrussLayout.Members);
        Log(check.Summary);
        if (!check.Ok)
        {
            foreach (var detail in check.Details) Log("scene check · " + detail);
            return new Result(new(), new(), lines, false, 0, 0, clock.Elapsed.TotalSeconds) { StopReason = "scene check failed" };
        }
        var relayOptions = check.Members.ToDictionary(m => m.MemberId,
            m => m.RelayOptions.Select(r => BambooTrussLayout.RelayId(m.MemberId, r.Split('/')[0], r.Split('/')[1])).ToList());

        var grid = BuildGrid(o, relayOptions.Values.SelectMany(x => x), tamp?.LazyPreconditions == true);
        Log($"reach grid: {grid.Sites.Count} sites × {grid.Line.Count} lines{(grid.Lazy is null ? "" : " (queried on demand)")}");
        var layoutId = OutcomeLog.LayoutId(BambooTrussMotion.LayoutFingerprint);

        var frontier = new BambooFrontier(graph, grid, o, relayOptions, layoutId, Log);
        if (o.PlacedFootholds) Log("placed footholds: every placed member may be clamped (approximate for pin-joint mechanisms)");
        var p = new BambooTrussPlanner(cell, o.PlacedFootholds ? MotionConstraints.Current with { FixedMemberRule = false } : null) { TransitCache = new(), CaptureStructuralScene = stability?.CheckDeformedCollisions == true };
        if (!p.Start()) { Log("planner start failed: " + p.Error); return new Result(new(), new(), lines, false, 0, 0, clock.Elapsed.TotalSeconds) { StopReason = "planner start failed: " + p.Error }; }
        var adapter = new Adapter(p, frontier, graph, o, stability, Log);
        var r = new BacktrackSearch<Move, Choice, BambooTrussPlanner.DeepCheckpoint>(adapter, adapter, adapter,
            new(graph.Edges.Count, o.MaxRejected, o.MaxConfirmations, Log)
            {
                Staged = o.StagedConfirm && o.StagedRrtIters < p.RrtIters,
                FailureMemory = tamp?.FailureMemory == true,
                DeadEndMemory = tamp?.DeadEndMemory == true,
                Outcome = tamp?.OutcomeLogPath is { } outPath
                    ? (c, order, ok, seconds, node, pos) => OutcomeLog.Append(outPath, new OutcomeLog.Outcome(layoutId, c.Value.Id, c.Value.Mode.ToString(), c.Value.Relay,
                        order.Count, StateOf(order), c.Rank, ok, seconds, c.Value.Stand, c.Value.F, BambooFrontier.FeatureVersion, node, pos))
                    : null,
                Sorted = tamp?.OutcomeLogPath is { } sortedPath
                    ? (node, sorted, order) => OutcomeLog.AppendAll(sortedPath, sorted.Select((c, pos) => new OutcomeLog.Sorted(layoutId, c.Value.Id,
                        c.Value.Mode.ToString(), c.Value.Relay, order.Count, StateOf(order), c.Rank, null, c.Value.Stand, c.Value.F, BambooFrontier.FeatureVersion, node, pos)))
                    : null,
                Placed = (order, complete) => SaveCheckpoint(o.CheckpointPath, order.ToList(), complete),
            }).Run();
        Log(r.Complete ? $"build search: {string.Join(" → ", r.Order.Select(c => c.MemberId + (c.Mode == Mode.Direct ? "" : c.Mode == Mode.Land ? " (land)" : $" (relay {c.Relay})")))} — {r.Confirmed} confirmed, {r.Rejected} rejected, {r.Deferred} deferred, {clock.Elapsed.TotalSeconds:F0} s"
            : $"build search: incomplete — best confirmed prefix {r.Order.Count}/{graph.Edges.Count} placed, {r.Confirmed} confirmed, {r.Rejected} rejected, {r.Deferred} deferred; {r.StopReason}");
        cell.SetMountViewer(BambooTrussLayout.StartBase);
        return new Result(r.Order.SelectMany(TasksFor).ToList(), r.Order, lines, r.Complete, r.Confirmed, r.Rejected, clock.Elapsed.TotalSeconds)
        { StopReason = r.StopReason, Deferred = r.Deferred };
    }

    static string StateOf(IReadOnlyList<Choice> order) => string.Join(",", order.Select(x => x.MemberId).Order(StringComparer.Ordinal));

    /// <summary>A frontier move: the member (or reposition foothold), how it is built, and its relay / anchor / clamp
    /// parameter. <see cref="F"/> and <see cref="Stand"/> (stand origin) are set only when the outcome log is on.</summary>
    internal readonly record struct Move(string Id, Mode Mode, string? Relay, double[]? F = null, double[]? Stand = null);

    /// <summary>
    /// The bamboo side of the search kernel (<see cref="BacktrackSearch{T, TChoice, TSave}"/>): the planner is the planning
    /// state (deep checkpoints carry the random stream), <see cref="BambooFrontier"/> generates the candidates, and the
    /// real planner (with the opt-in stability check) confirms them.
    /// </summary>
    sealed class Adapter(BambooTrussPlanner p, BambooFrontier frontier, BambooStructureGraph graph, Options o,
        BambooFrameStability.Settings? stability, Action<string> log)
        : IPlanningState<Choice, BambooTrussPlanner.DeepCheckpoint>, ICandidateGenerator<Move, Choice>, IConfirmer<Move, Choice>
    {
        static List<string> Placed(IReadOnlyList<Choice> order) => order.Select(c => c.MemberId).ToList();

        public string Key(IReadOnlyList<Choice> order) => StateKey(Placed(order), Stand(p))
            + (stability is null ? "" : "|" + string.Join(",", Placed(order)));
        public BambooTrussPlanner.DeepCheckpoint Save() => p.SaveDeep();
        public void Restore(BambooTrussPlanner.DeepCheckpoint saved) => p.RollbackDeep(saved);

        public IReadOnlyList<Candidate<Move>> For(IReadOnlyList<Choice> order, Choice? pending, bool onDeepest)
        {
            var placed = Placed(order);
            var resume = o.ResumeAt is { } ra && placed.Count < ra.Count ? ra[placed.Count] : null;
            bool Resumed(Mode mode, string id, string? relay) => resume is not null && (resume.RepositionTo is { } rt && pending is null
                ? mode == Mode.Reposition && id == rt
                : id == resume.MemberId && mode == resume.Mode && relay == resume.Relay);
            var stand = Stand(p);
            var logged = o.Tamp?.OutcomeLogPath is not null;
            double[]? at = logged ? new[] { stand.Origin.X, stand.Origin.Y, stand.Origin.Z } : null;
            // Only on the deepest branch: shallower states still have siblings, and backtracking is cheaper than a walk.
            return frontier.Candidates(placed, stand, p.LStake, repositionHere: pending is null && onDeepest)
                .Select(x => new Candidate<Move>(new(x.Id, x.Mode, x.Relay, logged ? frontier.Features(x.Id, x.Mode, x.Relay, placed, stand) : null, at), $"{x.Id}|{x.Mode}|{x.Relay}", $"{x.Id} {x.Mode}",
                    x.Mode == Mode.Reposition ? $"reposition → {x.Id}" : $"{x.Id} ({x.Mode})", x.Rank, Pre(x.Id, x.Mode, x.Relay, x.Pre), Resumed(x.Mode, x.Id, x.Relay)))
                .ToList();
        }

        Func<bool> Pre(string id, Mode mode, string? relay, Func<bool> pre) => mode switch
        {
            Mode.Land when o.LandPrecheck => () =>
            {
                if (!pre()) return false;
                if (p.LandingCandidates(BambooTrussLayout.Def(id)!).Count > 0) return true;
                log($"  {id} land: skipped — no one-step landing reaches its stock and place (IK)");
                return false;
            },
            Mode.Relay when o.RelayPrecheck => () =>
            {
                if (!pre()) return false;
                if (RelaySkip(p, id, relay!) is not { } why) return true;
                log($"  {id} relay {relay}: skipped — {why}");
                return false;
            },
            _ => pre,
        };

        // shortStage: one RRT attempt of StagedRrtIters; if any transit ran out the answer is "not yet".
        public Confirmation<Choice> Confirm(Move c, IReadOnlyList<Choice> order, Choice? pending, bool shortStage)
        {
            var (id, mode, relay, _, _) = c;
            var placed = Placed(order);
            var firstKey = p.Keys.Count;
            var f = mode == Mode.Reposition ? double.Parse(relay!, System.Globalization.CultureInfo.InvariantCulture) : 0;
            var (a0, i0, miss0) = (p.RrtAttempts, p.RrtIters, p.StagedMisses);
            if (shortStage) { p.RrtAttempts = 1; p.RrtIters = o.StagedRrtIters; p.StagedIters = o.StagedRrtIters; }
            Choice? choice;
            try { choice = mode == Mode.Reposition ? Reposition(p, id, f, log) : BambooBuildSearch.Confirm(p, placed, id, mode, relay, log); }
            finally { p.RrtAttempts = a0; p.RrtIters = i0; p.StagedIters = 0; }
            if (shortStage && p.StagedMisses > miss0)
                return new(Verdict.NotYet, null, $"the short RRT stage ({o.StagedRrtIters} iterations) ran out{(choice is null ? "" : " (a planner fallback passed)")}");
            if (choice is not null && stability is not null
                && RobotLoadFailure(graph, placed, mode == Mode.Reposition ? null : id, p, firstKey, stability) is { } why)
            { log($"  {id} {mode}: rejected by the stability check — {why}"); choice = null; }
            if (choice is null) return new(Verdict.No, null, "");
            if (mode == Mode.Reposition) return new(Verdict.Yes, choice with { RepositionTo = id, RepositionF = f }, choice.Note, Places: false);
            if (pending is { RepositionTo: { } to }) choice = choice with { RepositionTo = to, RepositionF = pending.RepositionF, Note = $"reposition → {to}; {choice.Note}" };
            return new(Verdict.Yes, choice, choice.Note);
        }
    }

    /// <summary>
    /// <see cref="Options.RelayPrecheck"/>: why relay <paramref name="relay"/> of <paramref name="id"/> cannot be done in
    /// one step from where the robot stands (IK only), or null. The stand or a one-step landing must reach the stock and
    /// the park, and the stand or a one-step landing must reach the member's place.
    /// </summary>
    internal static string? RelaySkip(BambooTrussPlanner p, string id, string relay)
    {
        var (m, park) = (BambooTrussLayout.Def(id)!, BambooTrussLayout.Def(relay)!);
        var (stand, map) = (Stand(p), new BambooReachMap { IkSeeds = 12 });
        if (!(map.Query(stand, BambooReachMap.Stock(m)).Ik && map.Query(stand, BambooReachMap.PlaceOf(park)).Ik)
            && p.LandingCandidates(park).Count == 0) return "no one-step landing reaches stock+park (IK)";
        if (!map.Query(stand, BambooReachMap.PlaceOf(m)).Ik && p.LandingCandidates(m, includeStock: false).Count == 0)
            return "no one-step landing reaches the place (IK)";
        return null;
    }

    /// <summary>Placed members whose reach-map sites the search may land on (<see cref="Options.PlacedFootholds"/>).</summary>
    internal static HashSet<string> Footholds(BambooStructureGraph graph, IReadOnlyList<string> placed, Options o) =>
        (o.PlacedFootholds ? placed : graph.Fixed(placed)).ToHashSet(StringComparer.Ordinal);

    /// <summary>
    /// Confirm one choice with the real planner: its task blocks (<see cref="TasksFor"/>, a landing before each
    /// re-grasp) run through the replay's interpreter (<see cref="BambooMoveRunner"/>), stopping at the first block not
    /// planned. A landing that is not needed walks nowhere and is left out of the kept tasks.
    /// </summary>
    static Choice? Confirm(BambooTrussPlanner p, IReadOnlyList<string> placed, string id, Mode mode, string? relay, Action<string> log)
    {
        // Every landing a relay may need; which ones walked is read back from the run.
        var trial = new Choice(id, mode, relay, true, true, "");
        var tasks = TasksFor(trial).ToList();
        var runner = new BambooMoveRunner(p, placed) { MaxStepsPerWalk = ReplayWalkSteps };
        var steps = new List<BambooMoveRunner.Step>();
        foreach (var t in BambooTaskModel.ToCore(tasks))
        {
            steps.Add(runner.Run(t));
            if (!steps[^1].Ok || (mode == Mode.Land && !steps[0].Walked)) break; // a landing that walks nowhere is not a Land choice
        }
        var failed = steps.Count < tasks.Count || !steps[^1].Ok ? steps[^1] : (BambooMoveRunner.Step?)null;
        // Blocks: [land]? pick place (Direct / Land / Walk); [land] pick park [land] pick place (Relay).
        switch (mode)
        {
            case Mode.Direct:
                if (failed is not null) { log($"  {id} direct: rejected by the planner — {p.Error}"); return null; }
                return new Choice(id, mode, null, false, false, $"{id}: direct from {p.LStake}");
            case Mode.Land:
                if (!steps[0].Ok || !steps[0].Walked) { log($"  {id} land: rejected — {steps[0].Note}"); return null; }
                if (failed is not null) { log($"  {id} land: build after landing rejected — {p.Error}"); return null; }
                return new Choice(id, mode, null, false, true, $"{id}: {steps[0].Note}");
            case Mode.Walk:
                if (!steps[0].Ok) { log($"  {id} walk → {relay}: rejected — {p.Error}"); return null; }
                if (failed is not null) { log($"  {id} walk → {relay}: build after the walk rejected — {p.Error}"); return null; }
                return new Choice(id, mode, relay, false, false, $"{id}: walk {relay} then direct");
            default:
            {
                if (steps.Count <= 2 || !steps[2].Ok) { log($"  {id} relay {relay}: park rejected — {(steps[0].Ok ? p.Error : steps[0].Note)}"); return null; }
                if (failed is not null) { log($"  {id} relay {relay}: re-grasp/place rejected — {(steps.Count > 3 && !steps[3].Ok ? steps[3].Note : p.Error)}"); return null; }
                return new Choice(id, mode, relay, steps[0].Walked, steps[3].Walked, $"{id}: relay via {relay} — {steps[0].Note}; {steps[3].Note}");
            }
        }
    }

    /// <summary>
    /// Walk-only reposition: L walks to <paramref name="to"/> (anchor name or member id) at clamp parameter
    /// <paramref name="f"/> and nothing is placed — the walk block of <see cref="TasksFor"/> run through the replay's
    /// interpreter (<see cref="BambooMoveRunner"/>), with the walk capped at <see cref="RepositionWalkSeconds"/>.
    /// </summary>
    internal static Choice? Reposition(BambooTrussPlanner p, string to, double f, Action<string> log)
    {
        var target = BambooTrussLayout.IsSupport(to) ? to : "placed-" + to;
        var stakeWalk = BambooTrussLayout.IsSupport(to) && BambooTrussLayout.IsSupport(p.LStake);
        var s = new BambooMoveRunner(p) { MaxStepsPerWalk = ReplayWalkSteps, WalkSeconds = RepositionWalkSeconds }.Walk(target, f, null);
        var label = BambooTrussLayout.IsSupport(to) ? to : $"{to}@{f:+0.00;-0.00}";
        if (stakeWalk)
        {
            if (s.Ok) return new Choice(to, Mode.Reposition, null, false, false, $"reposition → {to}: stake walk");
            log($"  reposition → {to}: rejected — {p.Error}"); return null;
        }
        if (s.Ok) return new Choice(to, Mode.Reposition, null, false, false, $"reposition → {label}: {s.WalkSteps} steps");
        log($"  reposition → {label}: rejected — not reachable ({s.Tried} steps tried)");
        return null;
    }

    /// <summary>Search-time cap (s) of a reposition walk: successful ones took seconds, doomed ones 50–70 s (the replay keeps 90 s).</summary>
    internal static double RepositionWalkSeconds { get; set; } = 20;

    /// <summary>Walk steps per walk block, as in <see cref="BambooTrussMotion.RunSequence"/> (the replay must find the same walk).</summary>
    const int ReplayWalkSteps = 150;

    /// <summary>
    /// Reposition targets: footholds (anchors and <paramref name="footholds"/>) from whose reach-map sites a frontier
    /// member that the robot cannot reach from <paramref name="stand"/> can be picked and placed; ranked by the route
    /// length over the foothold graph (two footholds are joined when their sites lie within two arm reaches). The clamp
    /// parameter is the node end nearest that member (default gait: node transfer), 0 for an anchor.
    /// </summary>
    internal static IEnumerable<(string To, double F, double Travel)> RepositionTargets(BambooStructureGraph graph, List<string> placed,
        HashSet<string> footholds, BambooReachMap.ClampSite stand, Grid grid, BambooReachMap map, Dictionary<(string, string), double> gap)
    {
        static string Owner(string on) => on.StartsWith("placed-", StringComparison.Ordinal) ? on["placed-".Length..] : on;
        var here = Owner(stand.On);
        var want = graph.Frontier(placed).Select(id => BambooTrussLayout.Def(id)!)
            .Where(m => !(map.Query(stand, BambooReachMap.Stock(m)).Ik && map.Query(stand, BambooReachMap.PlaceOf(m)).Ik)).ToList();
        if (want.Count == 0) yield break;
        var nodes = BambooTrussLayout.Stakes.Select(a => a.Name).Concat(footholds.Order(StringComparer.Ordinal)).Append(here).Distinct().ToList();
        var sites = nodes.ToDictionary(n => n, n => Enumerable.Range(0, grid.Sites.Count).Where(s => grid.Owner[s] == n).ToList());
        double Gap(string a, string b)
        {
            var key = string.CompareOrdinal(a, b) < 0 ? (a, b) : (b, a);
            if (gap.TryGetValue(key, out var g)) return g;
            g = double.MaxValue;
            foreach (var i in sites[a]) foreach (var j in sites[b]) g = Math.Min(g, Dist(grid.Sites[i].Origin, grid.Sites[j].Origin));
            return gap[key] = g;
        }
        (double X, double Y, double Z) Center(string n) => sites[n].Count == 0 ? stand.Origin
            : (sites[n].Average(s => grid.Sites[s].Origin.X), sites[n].Average(s => grid.Sites[s].Origin.Y), sites[n].Average(s => grid.Sites[s].Origin.Z));
        // Dijkstra from where the robot stands.
        var dist = nodes.ToDictionary(n => n, _ => double.PositiveInfinity);
        dist[here] = 0;
        var open = nodes.ToHashSet();
        while (open.Count > 0)
        {
            var u = open.MinBy(n => dist[n])!;
            if (double.IsPositiveInfinity(dist[u])) break;
            open.Remove(u);
            foreach (var v in open)
                if (Gap(u, v) <= 2 * BambooReachMap.MaxReachM) dist[v] = Math.Min(dist[v], dist[u] + Dist(Center(u), Center(v)));
        }
        var list = new List<(string, double, double)>();
        foreach (var n in nodes)
        {
            if (n == here || double.IsPositiveInfinity(dist[n])) continue;
            var helps = want.Where(m => m.Id != n && sites[n].Any(s => grid.Ok(s, BambooReachMap.Stock(m).Name) && grid.Ok(s, m.Id))).ToList();
            if (helps.Count == 0) continue;
            var f = 0.0;
            if (!BambooTrussLayout.IsSupport(n))
            {
                var m = helps[0].Place;
                f = new[] { -1.0, 1.0 }.MinBy(e => Dist(BambooWalk.Pos(n, e), (m.X, m.Y, m.Z)));
            }
            list.Add((n, f, dist[n]));
        }
        foreach (var x in list.OrderBy(x => x.Item3)) yield return x;
    }

    /// <summary>
    /// Robot load on every structure member the robot clamps on in keys [firstKey..]: checked on the structure before
    /// the choice (the member being built is not there yet), or with it when the clamp is on that member. Null = ok.
    /// </summary>
    static string? RobotLoadFailure(BambooStructureGraph graph, List<string> placed, string? id, BambooTrussPlanner p, int firstKey,
        BambooFrameStability.Settings s)
    {
        var payload = id is null ? 0 : s.MassPerMetre * (BambooTrussLayout.Def(id)?.Length ?? 0);
        var members = graph.Edges.Select(e => e.Id).ToHashSet(StringComparer.Ordinal);
        var installed = id is null ? placed : placed.Append(id).ToList();
        if (installed.Count == 0) return null;
        var model = BambooFrameStability.Prepare(graph, installed.Select(graph.EdgeOf).ToArray(), s).Model;
        var stages = installed.Select(name => new AssemblyStage(name, new[] { name }) { FitToleranceM = s.FitToleranceM }).ToArray();
        var staged = StagedFrame.Prepare(model, stages);
        if (staged.Status != FrameStatus.Success) return staged.Note;
        var after = staged.Stage(installed.Count - 1);
        var before = placed.Count == 0 ? null : id is null ? after : staged.Stage(placed.Count - 1);
        var limits = new CouplingOptions { MaxStressPa = s.MaxStressPa, MaxTranslationM = s.MaxDeflectionM,
            MinBucklingFactor = s.MinBucklingFactor, MaxShearPa = s.MaxShearPa, CheckSecondOrderDrift = s.CheckSecondOrderDrift };
        var body = new TreeForwardKinematics(new KinematicTree("body", new[] { new KinematicLink("body") },
            Array.Empty<KinematicJoint>(), 0, Array.Empty<int>()));
        var diagnostics = new List<string>();
        if (!StructureMountedRobot.CheckLimits(after.SelfWeight!, limits, diagnostics)) return string.Join("; ", diagnostics);
        var released = id is null;
        var lastRelease = id is null ? -1 : p.Keys.FindLastIndex(k => k.Hold == 2 && k.ReleasedMember == id);
        for (var i = firstKey; i < p.Keys.Count; i++)
        {
            var key = p.Keys[i];
            var previous = i > 0 ? p.Keys[i - 1] : key;
            var on = key.BaseOn?.StartsWith("placed-", StringComparison.Ordinal) == true ? key.BaseOn[7..] : key.BaseOn;
            var onMember = on is not null && members.Contains(on);
            if (key.BaseWorld is null || key.Base is not ("L" or "R") || (onMember && !installed.Contains(on!)))
                return $"invalid clamp state on {on}";
            released |= i == lastRelease;
            var frame = released || on == id ? after : before;
            if (frame is null || (!onMember && !s.CheckDeformedCollisions)) continue;
            RobotAttachment? attachment = null;
            if (onMember)
            {
                var edge = graph.EdgeOf(on!);
                var a = graph.Nodes.Single(v => v.Name == edge.A);
                var b = graph.Nodes.Single(v => v.Name == edge.B);
                var pos = K.Pos(key.BaseWorld);
                double dx = b.X - a.X, dy = b.Y - a.Y, dz = b.Z - a.Z;
                var t = Math.Clamp(((pos.X - a.X) * dx + (pos.Y - a.Y) * dy + (pos.Z - a.Z) * dz)
                    / (dx * dx + dy * dy + dz * dz), 0, 1);
                var reference = frame.EvaluateMember(frame.SelfWeight!, on!, t).ReferenceFrame;
                attachment = new RobotAttachment(on!, t, K.Mul(K.Inv(reference), key.BaseWorld));
            }
            var root = key.Base == "L" ? K.Gripper.L : K.Gripper.R;
            var start = previous.Q;
            var count = Math.Max(1, (int)Math.Ceiling(K.JointDist(start, key.Q) / p.VerifyStepDeg));
            for (var step = 0; step <= count; step++)
            {
                var u = (double)step / count;
                var q = start.Select((v, j) => v + (key.Q[j] - v) * u).ToArray();
                var sample = new BambooIcdMotion.MotionKey { Q = q, Base = key.Base, BaseWorld = key.BaseWorld,
                    BaseOn = key.BaseOn, Hold = key.Hold, GR = previous.GR + u * (key.GR - previous.GR),
                    GL = previous.GL + u * (key.GL - previous.GL), Label = key.Label, LOn = key.LOn, ROn = key.ROn };
                var pose = key.BaseWorld;
                var solution = frame.SelfWeight!;
                if (attachment is not null)
                {
                    var com = s.RobotComInBase?.Invoke(sample) ?? K.UniformCom(root, q);
                    var masses = new List<LinkMass> { new("body", s.RobotMassKg, com.X, com.Y, com.Z) };
                    if (payload > 0 && !released && key.Hold == 1)
                    {
                        if (key.PayloadInRight is not { } held) return $"missing payload transform at {key.Label}";
                        var jaw = K.Grippers(root, K.Identity(), q).R;
                        var center = K.Pos(K.Mul(jaw, Transforms.FromFrame(held)));
                        masses.Add(new LinkMass("body", payload, center.X, center.Y, center.Z));
                    }
                    var result = StructureMountedRobot.Evaluate(frame, body, masses, Array.Empty<double>(), attachment, limits);
                    if (!result.WithinLimits) return $"{key.Label} on {on}: {string.Join("; ", result.Diagnostics)}";
                    s.ClampCapacity?.Check(0, new GripLoad(on!, attachment.T, result.Force, result.Moment), diagnostics);
                    if (diagnostics.Count > 0) return $"{key.Label}: {string.Join("; ", diagnostics)}";
                    pose = result.RobotBase!;
                    solution = result.Solution!;
                }
                if (s.CheckDeformedCollisions && DeformedContact(p, key, sample, frame, solution, pose, s, id))
                    return $"deformed collision at {key.Label} on {on}";
            }
        }
        return null;
    }

    static bool DeformedContact(BambooTrussPlanner planner, BambooIcdMotion.MotionKey key, BambooIcdMotion.MotionKey sample,
        PreparedFrame frame, FrameSolution solution, double[] pose, BambooFrameStability.Settings settings, string? id)
    {
        if (key.StructuralEnvironment is null) return true;
        var proxies = frame.Model.Members.Select(m => "placed-" + m.Id).ToHashSet(StringComparer.Ordinal);
        var env = key.StructuralEnvironment.Where(o => !proxies.Contains(o.Name)).ToList();
        var scene = StructureTrajectoryValidator.DeformedScene(frame, solution, new TrajectoryCheckOptions {
            MemberRadiusM = settings.OuterRadiusM, CapsulesPerMember = settings.ElementsPerMember });
        var jaws = K.Grippers(key.Base == "L" ? K.Gripper.L : K.Gripper.R, pose, sample.Q);
        var left = new List<string>();
        var right = new List<string>();
        if (key.LOn is not null) left.AddRange(key.LOn.Split('|'));
        if (key.ROn is not null) right.AddRange(key.ROn.Split('|'));
        foreach (var cap in scene.Objects)
        {
            var m = Transforms.FromFrame(cap.Pose);
            var name = "placed-" + cap.Name["structure:".Length..cap.Name.LastIndexOf(':')];
            void Permit(List<string> contacts, double[] jaw)
            {
                if (!contacts.Contains(name)) return;
                var local = K.Pos(K.Mul(K.Inv(m), jaw));
                if (Math.Abs(local.Z) <= cap.ExtentY + K.GripPosTolM && double.Hypot(local.X, local.Y) <= cap.ExtentX)
                    contacts.Add(cap.Name);
            }
            Permit(left, jaws.L);
            Permit(right, jaws.R);
            env.Add(CollisionObject.Capsule(cap.Name, Transforms.ToFrame(BambooTrussPlanner.ToMotus(m)), cap.ExtentX, cap.ExtentY));
        }
        return BambooTrussCollision.Contacts(planner.StructuralCell, key.Base, pose, sample.Q, sample.GR, sample.GL,
            key.PayloadInRight, env, string.Join("|", left), string.Join("|", right), 1,
            planner.Constraints.ClearanceMarginM, BambooTrussLayout.LengthOf(id)).Count != 0;
    }

    internal static IEnumerable<BambooIcdMotion.TaskEdit> TasksFor(Choice c)
    {
        var m = BambooTrussLayout.Def(c.MemberId)!;
        var walk = c.RepositionTo is { } to
            ? new[] { BambooTrussMotion.WalkTask(BambooTrussLayout.IsSupport(to) ? to : "placed-" + to, c.RepositionF) }
            : Array.Empty<BambooIcdMotion.TaskEdit>();
        return walk.Concat(TasksForMember(c));
    }

    static IEnumerable<BambooIcdMotion.TaskEdit> TasksForMember(Choice c)
    {
        var m = BambooTrussLayout.Def(c.MemberId)!;
        var member = BambooTrussMotion.DefaultTasks(new[] { m });
        if (c.Mode == Mode.Direct) return member;
        if (c.Mode == Mode.Land) return new[] { BambooTrussMotion.LandTask(c.MemberId) }.Concat(member);
        if (c.Mode == Mode.Walk) return new[] { BambooTrussMotion.WalkTask(c.Relay!) }.Concat(member);
        var list = new List<BambooIcdMotion.TaskEdit>();
        if (c.WalkToPark) list.Add(BambooTrussMotion.LandTask(c.Relay!));
        list.Add(member[0]);
        list.Add(BambooTrussMotion.ParkTask(c.MemberId, BambooTrussLayout.RelayNode(c.Relay!), c.Relay![(c.Relay!.LastIndexOf('/') + 1)..]));
        if (c.WalkToPlace) list.Add(BambooTrussMotion.LandTask(c.MemberId));
        list.AddRange(BambooTrussMotion.RelayTasks(m, c.Relay!));
        return list;
    }

    internal static Grid BuildGrid(Options o, IEnumerable<string> relays, bool lazy)
    {
        var g = new Grid();
        (g.Sites, g.Owner) = BambooReachMap.SiteGrid(o.CaneOffsets, o.Rolls);
        var targets = new List<BambooReachMap.TargetLine>();
        foreach (var k in BambooTrussLayout.FeedSpotsInUse.Prepend(0).Distinct()) { var st = BambooReachMap.Stock(k); g.Line[st.Name] = targets.Count; targets.Add(st); }
        foreach (var m in BambooTrussLayout.Members) { g.Line[m.Id] = targets.Count; targets.Add(BambooReachMap.PlaceOf(m)); }
        foreach (var r in relays.Distinct()) { g.Line[r] = targets.Count; targets.Add(BambooReachMap.PlaceOf(BambooTrussLayout.Def(r)!)); }
        g.Targets = targets;
        if (lazy) g.Lazy = new bool?[g.Sites.Count, targets.Count];
        else g.R = new BambooReachMap().Matrix(g.Sites, targets);
        return g;
    }

    /// <summary>Build state for failure memory: the placed set (order-free) and where the robot stands.</summary>
    static string StateKey(List<string> placed, BambooReachMap.ClampSite stand) =>
        string.Join(",", placed.Order(StringComparer.Ordinal)) + "@" + stand.On + ":" + string.Join(",", stand.BaseWorld.Select(BambooTrussMotion.FingerprintNumber));

    /// <summary>Where the robot stands now: its clamped (L) base frame as a reach-map site.</summary>
    static BambooReachMap.ClampSite Stand(BambooTrussPlanner p)
    {
        var k = p.Keys[^1];
        return new BambooReachMap.ClampSite(k.BaseOn ?? p.LStake, 0, 0, k.BaseWorld!);
    }

    /// <summary>Clamp site <paramref name="b"/> lies within two arm reaches of <paramref name="a"/> (sound IK prefilter for one step).</summary>
    internal static bool Near(BambooReachMap.ClampSite a, BambooReachMap.ClampSite b)
    {
        var (p, q) = (a.Origin, b.Origin);
        return Math.Sqrt((p.X - q.X) * (p.X - q.X) + (p.Y - q.Y) * (p.Y - q.Y) + (p.Z - q.Z) * (p.Z - q.Z)) <= 2 * BambooReachMap.MaxReachM;
    }

    internal static double Dist((double X, double Y, double Z) a, (double X, double Y, double Z) b) =>
        Math.Sqrt((a.X - b.X) * (a.X - b.X) + (a.Y - b.Y) * (a.Y - b.Y) + (a.Z - b.Z) * (a.Z - b.Z));

    internal static double Dist(BambooIcdCell.StrutPlacement m, BambooTrussLayout.Stake s) =>
        Math.Sqrt((m.X - s.X) * (m.X - s.X) + (m.Y - s.ClampY) * (m.Y - s.ClampY) + (m.Z - s.Z) * (m.Z - s.Z));
}
