using Motus.Core;
using Motus.Geometry;

namespace Motus.OMPL.NET;

/// <summary>Managed RRT-Connect fallback (extracted from legacy RrtConnectPlanner).</summary>
internal static class ManagedRrtConnect
{
    internal static PlanningResult Plan(
        PlanningRequest request,
        SamplingPlannerOptions options,
        ICollisionChecker? defaultChecker,
        SerialJointChain? serialChain = null,
        string plannerLabel = "RRT-Connect")
    {
        var checker = PlanningPipeline.ResolveChecker(request, defaultChecker);
        var robot = request.Robot;
        var limits = robot.Preset.JointLimits;
        var scene = request.Options.CollisionScene ?? new CollisionScene();
        var rng = new Random(options.RandomSeed);
        var spaceFail = PlanningPipeline.TryBuildPlanSpace(request, out var space);
        if (spaceFail is not null) return spaceFail;
        var checkerAvailabilityFail = PlanningPipeline.ValidateCollisionCheckerAvailability(request.Options, scene, checker);
        if (checkerAvailabilityFail is not null) return checkerAvailabilityFail;
        var checkerFail = PlanningPipeline.ValidateMobileBaseChecker(space, checker);
        if (checkerFail is not null) return checkerFail;

        var startVal = request.Start.Validate(limits);
        var goalVal = request.Goal.Validate(limits);
        if (!startVal.IsValid) return PlanningResult.Failed(startVal.Errors.Select(e => $"Start: {e}"));
        if (!goalVal.IsValid) return PlanningResult.Failed(goalVal.Errors.Select(e => $"Goal: {e}"));
        var constraintFail = PlanningPipeline.TryBuildConstraintContext(request, serialChain, out var constraints);
        if (constraintFail is not null) return constraintFail;
        if (!PlanningPipeline.TryValidateConstraints(
                constraints, space.ToFull(space.Start), space.ToBaseFrame(space.Start), out var startReason))
            return PlanningPipeline.ConstraintFailure("start", startReason);
        if (!PlanningPipeline.TryValidateConstraints(
                constraints, space.ToFull(space.Goal), space.ToBaseFrame(space.Goal), out var goalReason))
            return PlanningPipeline.ConstraintFailure("goal", goalReason);
        var endpointFail = PlanningPipeline.ValidateEndpoints(
            space, scene, checker, request.Options.AttachedBodies is { Count: > 0 });
        if (endpointFail is not null)
            return endpointFail;

        var start = (double[])space.Start.Clone();
        var goal = (double[])space.Goal.Clone();
        var treeA = new RrtTree { Nodes = [new RrtNode(start, -1)] };
        var treeB = new RrtTree { Nodes = [new RrtNode(goal, -1)] };
        var started = Environment.TickCount64;

        for (var iter = 0; iter < options.MaxIterations; iter++)
        {
            PlanningDiagnostics.RecordRrtIteration();
            if (options.ShouldCancel?.Invoke() == true)
                return PlanningResult.Failed(new[] { "Planning cancelled." });

            if (options.MaxPlanTimeSeconds > 0)
            {
                var elapsed = (Environment.TickCount64 - started) / 1000.0;
                if (elapsed >= options.MaxPlanTimeSeconds)
                {
                    return PlanningResult.Failed(new[]
                    {
                        $"Planning timed out after {options.MaxPlanTimeSeconds:F0}s. " +
                        "Increase TimeLimit on Motus RRT Settings or reduce MaxIter."
                    });
                }
            }

            if ((iter & 0xF) == 0)
                options.ReportIteration?.Invoke(iter, options.MaxIterations);

            var sample = Sample(rng, goal, space.Limits, options.GoalBias);
            var (extendedA, newIdxA) = Extend(treeA, sample, space.Limits, scene, checker, constraints, space, options);
            if (extendedA && Connect(treeB, treeA.Nodes[newIdxA].Q, space.Limits, scene, checker, constraints, space, options, out var connectIdxB))
            {
                // The threshold identifies a candidate, not an already checked edge.
                // Validate the bridge in start-to-goal order even when the trees swapped.
                var startTreeFirst = ReferenceEquals(treeA.Nodes[0].Q, start);
                var from = startTreeFirst ? treeA.Nodes[newIdxA].Q : treeB.Nodes[connectIdxB].Q;
                var to = startTreeFirst ? treeB.Nodes[connectIdxB].Q : treeA.Nodes[newIdxA].Q;
                var sameVertex = from.AsSpan().SequenceEqual(to);
                if (!sameVertex)
                {
                    if (options.ShouldCancel?.Invoke() == true)
                        return PlanningResult.Failed(new[] { "Planning cancelled." });
                    if (!SegmentValid(from, to, scene, checker, constraints, space, options.StepRadians))
                    {
                        (treeA, treeB) = (treeB, treeA);
                        continue;
                    }
                }

                var pathFromStart = startTreeFirst ? Reconstruct(treeA, newIdxA) : Reconstruct(treeB, connectIdxB);
                var pathFromGoal = startTreeFirst ? Reconstruct(treeB, connectIdxB) : Reconstruct(treeA, newIdxA);
                pathFromGoal.Reverse();
                if (sameVertex)
                    pathFromGoal.RemoveAt(0);
                var rawPlan = pathFromStart.Concat(pathFromGoal)
                    .Select(q => (double[])q.Clone())
                    .ToList();
                options.ReportIteration?.Invoke(options.MaxIterations - 1, options.MaxIterations);
                if (space.HasMobility)
                    return PlanningPipeline.BuildTrajectoryFromPlanSpace(
                        robot, rawPlan, space, request.Options, checker, usedNative: false, plannerLabel);

                // Copy each ToFull result — group embedding may reuse a scratch JointState.
                var raw = rawPlan
                    .Select(q => new JointState(space.ToFull(q).Positions.ToArray()))
                    .ToList();
                var simplifyStep = options.StepRadians * 0.5;
                // Only replace an edge after checking both collision and any active
                // TCP constraints. With constraints, preserve the checked bridge itself.
                Func<JointState, JointState, bool>? constraintSegmentFree = constraints.Enabled
                    ? (a, b) => ConstraintSegmentFree(a, b, constraints, simplifyStep)
                    : null;
                IReadOnlyList<JointState> simplified;
                if (sameVertex || !constraints.Enabled)
                {
                    if (!PathSimplifier.TrySimplify(raw, checker, scene, simplifyStep,
                            out simplified, out var rejectedAnchor, constraintSegmentFree))
                        return PathSimplifier.RejectionFailure(plannerLabel, rejectedAnchor);
                }
                else
                {
                    if (!PathSimplifier.TrySimplify(raw.GetRange(0, pathFromStart.Count), checker, scene, simplifyStep,
                            out var fromStart, out var rejectedStartAnchor, constraintSegmentFree))
                        return PathSimplifier.RejectionFailure(plannerLabel, rejectedStartAnchor);
                    if (!PathSimplifier.TrySimplify(raw.GetRange(pathFromStart.Count, pathFromGoal.Count), checker, scene, simplifyStep,
                            out var towardGoal, out var rejectedGoalAnchor, constraintSegmentFree))
                        return PathSimplifier.RejectionFailure(plannerLabel, pathFromStart.Count + rejectedGoalAnchor);
                    simplified = fromStart.Concat(towardGoal).ToList();
                }
                if (constraints.Enabled && checker is not null)
                {
                    // A checker can reject an edge even if all sampled poses pass.
                    for (var i = 0; i + 1 < simplified.Count; i++)
                    {
                        if (!checker.SegmentCollisionFree(simplified[i], simplified[i + 1], scene, simplifyStep))
                            return PathSimplifier.RejectionFailure(plannerLabel, i);
                    }
                }
                var result = PlanningPipeline.BuildTrajectory(
                    robot, simplified, request.Options, checker, usedNative: false, plannerLabel);
                if (constraints.Enabled && result.Trajectory is { } trajectory)
                {
                    foreach (var point in trajectory.Points)
                    {
                        if (!PlanningPipeline.TryValidateConstraints(constraints, point.JointState, out var reason))
                            return PlanningPipeline.ConstraintFailure("planned path", reason);
                    }
                }
                return result;
            }

            (treeA, treeB) = (treeB, treeA);
        }

        return PlanningResult.Failed(new[] { $"RRT-Connect failed after {options.MaxIterations} iterations." });
    }

    private static bool ConstraintSegmentFree(JointState from, JointState to,
        PlanningPipeline.ConstraintContext constraints, double stepRadians)
    {
        if (!SegmentSampling.TryGetSubdivisionCount(from.Positions, to.Positions, stepRadians, out var steps))
            return false;
        var q = new double[from.Positions.Length];
        var state = JointState.Wrap(q);
        for (var s = 0; s <= steps; s++)
        {
            var alpha = (double)s / steps;
            for (var i = 0; i < q.Length; i++)
                q[i] = from.Positions[i] + alpha * (to.Positions[i] - from.Positions[i]);
            if (!PlanningPipeline.TryValidateConstraints(constraints, state, out _))
                return false;
        }
        return true;
    }

    private static double[] Sample(Random rng, double[] goal, IReadOnlyList<JointLimit> limits, double goalBias)
    {
        if (rng.NextDouble() < goalBias) return (double[])goal.Clone();
        var q = new double[limits.Count];
        for (var i = 0; i < limits.Count; i++)
            q[i] = limits[i].MinRadians + rng.NextDouble() * (limits[i].MaxRadians - limits[i].MinRadians);
        return q;
    }

    private static (bool extended, int newIndex) Extend(
        RrtTree tree, double[] target, IReadOnlyList<JointLimit> limits, CollisionScene scene,
        ICollisionChecker? checker, PlanningPipeline.ConstraintContext constraints,
        PlanningPipeline.PlanSpace space, SamplingPlannerOptions options)
    {
        var nearest = Nearest(tree, target);
        var steered = Steer(tree.Nodes[nearest].Q, target, limits, options.StepRadians);
        if (ConfigurationDistanceSquared(tree.Nodes[nearest].Q, steered) < 1e-24) return (false, nearest);
        if (!SegmentValid(tree.Nodes[nearest].Q, steered, scene, checker, constraints, space, options.StepRadians)) return (false, nearest);
        tree.Nodes.Add(new RrtNode(steered, nearest));
        return (true, tree.Nodes.Count - 1);
    }

    private static bool Connect(
        RrtTree tree, double[] target, IReadOnlyList<JointLimit> limits, CollisionScene scene,
        ICollisionChecker? checker, PlanningPipeline.ConstraintContext constraints,
        PlanningPipeline.PlanSpace space, SamplingPlannerOptions options, out int connectIndex)
    {
        connectIndex = Nearest(tree, target);
        var thresholdSq = options.ConnectThresholdRadians * options.ConnectThresholdRadians;
        while (ConfigurationDistanceSquared(tree.Nodes[connectIndex].Q, target) > thresholdSq)
        {
            var steered = Steer(tree.Nodes[connectIndex].Q, target, limits, options.StepRadians);
            if (ConfigurationDistanceSquared(tree.Nodes[connectIndex].Q, steered) < 1e-24) break;
            if (!SegmentValid(tree.Nodes[connectIndex].Q, steered, scene, checker, constraints, space, options.StepRadians)) return false;
            tree.Nodes.Add(new RrtNode(steered, connectIndex));
            connectIndex = tree.Nodes.Count - 1;
        }
        return ConfigurationDistanceSquared(tree.Nodes[connectIndex].Q, target) <= thresholdSq;
    }

    internal static bool SegmentValid(
        double[] from, double[] to, CollisionScene scene, ICollisionChecker? checker,
        PlanningPipeline.ConstraintContext constraints, PlanningPipeline.PlanSpace space, double stepRadians)
    {
        if (!constraints.Enabled && checker is null) return true;
        if (!space.HasMobility && !constraints.Enabled && checker is SphereCollisionChecker sphere)
        {
            if (space.UsesFullJointOrder)
                return sphere.SegmentCollisionFree(from, to, scene, stepRadians);

            // Group embedding reuses a full-state buffer. Snapshot the first endpoint before
            // embedding the second; the sphere checker must see the robot's actual joint order.
            var fullFrom = space.ToFull(from).Positions.ToArray();
            var fullTo = space.ToFull(to).Positions;
            return sphere.SegmentCollisionFree(fullFrom, fullTo, scene, stepRadians);
        }

        // A non-representable or over-budget edge is not a validated edge.
        if (!SegmentSampling.TryGetSubdivisionCount(from, to, stepRadians, out var steps))
            return false;
        var n = from.Length;

        for (var s = 0; s <= steps; s++)
        {
            var alpha = (double)s / steps;
            var q = new double[n];
            for (var i = 0; i < n; i++)
                q[i] = from[i] + alpha * (to[i] - from[i]);
            var full = space.ToFull(q);
            var baseFrame = space.ToBaseFrame(q);
            if (!PlanningPipeline.StateCollisionFree(checker, full, scene, baseFrame))
                return false;
            if (!PlanningPipeline.TryValidateConstraints(constraints, full, baseFrame, out _))
                return false;
        }

        return true;
    }

    private static bool SegmentFree(
        double[] from, double[] to, CollisionScene scene, ICollisionChecker? checker,
        Func<double[], JointState> toFull, double stepRadians)
    {
        if (checker is null) return true;
        if (checker is SphereCollisionChecker sphere)
            return sphere.SegmentCollisionFree(from, to, scene, stepRadians);
        // JointIndexMap.EmbedGroupState reuses one scratch JointState — materialize copies
        // before the second toFull call or both ends alias the same buffer.
        var fromFull = toFull(from);
        var fromCopy = new JointState(fromFull.Positions.ToArray());
        var toCopy = toFull(to);
        return checker.SegmentCollisionFree(fromCopy, toCopy, scene, stepRadians);
    }

    private static int Nearest(RrtTree tree, double[] target)
    {
        var best = 0;
        var bestDistSq = double.MaxValue;
        if (target.Length == 6)
        {
            // Every node comes from this same planning space. Accumulate in
            // exactly the generic order so the strict comparison keeps ties.
            for (var i = 0; i < tree.Nodes.Count; i++)
            {
                var q = tree.Nodes[i].Q;
                var d0 = q[0] - target[0];
                var d1 = q[1] - target[1];
                var d2 = q[2] - target[2];
                var d3 = q[3] - target[3];
                var d4 = q[4] - target[4];
                var d5 = q[5] - target[5];
                var d = 0.0 + d0 * d0;
                d += d1 * d1;
                d += d2 * d2;
                d += d3 * d3;
                d += d4 * d4;
                d += d5 * d5;
                if (d < bestDistSq) { bestDistSq = d; best = i; }
            }
            return best;
        }

        for (var i = 0; i < tree.Nodes.Count; i++)
        {
            var d = ConfigurationDistanceSquared(tree.Nodes[i].Q, target);
            if (d < bestDistSq) { bestDistSq = d; best = i; }
        }
        return best;
    }

    private static double[] Steer(double[] from, double[] to, IReadOnlyList<JointLimit> limits, double stepRadians)
    {
        var dist = ConfigurationDistance(from, to);
        if (dist <= stepRadians) return Clamp((double[])to.Clone(), limits);
        var alpha = stepRadians / dist;
        var q = new double[from.Length];
        for (var i = 0; i < from.Length; i++)
            q[i] = from[i] + alpha * (to[i] - from[i]);
        return Clamp(q, limits);
    }

    private static double[] Clamp(double[] q, IReadOnlyList<JointLimit> limits)
    {
        for (var i = 0; i < q.Length; i++)
            q[i] = Math.Clamp(q[i], limits[i].MinRadians, limits[i].MaxRadians);
        return q;
    }

    private static double ConfigurationDistanceSquared(double[] a, double[] b)
    {
        var sum = 0.0;
        for (var i = 0; i < a.Length; i++)
        {
            var d = a[i] - b[i];
            sum += d * d;
        }
        return sum;
    }

    private static double ConfigurationDistance(double[] a, double[] b) =>
        Math.Sqrt(ConfigurationDistanceSquared(a, b));

    private static List<double[]> Reconstruct(RrtTree tree, int index)
    {
        var path = new List<double[]>();
        var i = index;
        while (i >= 0)
        {
            path.Add(tree.Nodes[i].Q);
            i = tree.Nodes[i].Parent;
        }
        path.Reverse();
        return path;
    }

    private sealed class RrtTree
    {
        public List<RrtNode> Nodes { get; init; } = new();
    }

    private readonly record struct RrtNode(double[] Q, int Parent);
}
