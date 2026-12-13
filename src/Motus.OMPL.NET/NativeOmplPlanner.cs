using System.Runtime.InteropServices;
using Motus.Core;
using Motus.Geometry;
using Motus.Native;
using Motus.OMPL.Native;

namespace Motus.OMPL.NET;

internal static class NativeOmplPlanner
{

    internal static PlanningResult? TryPlan(
        PlanningRequest request,
        SamplingPlannerOptions options,
        ICollisionChecker? defaultChecker,
        int nativePlannerId,
        string plannerLabel)
    {
        if (!NativeOmpl.IsAvailable || options.PreferManaged || options.ShouldCancel is not null ||
            request.Options.Mobility is not null)
            return null;
        if (nativePlannerId >= 0 && NativeOmpl.motus_ompl_planner_available(nativePlannerId) == 0)
            return null;

        var checker = PlanningPipeline.ResolveChecker(request, defaultChecker);
        var robot = request.Robot;
        var scene = request.Options.CollisionScene ?? new CollisionScene();
        var space = PlanningPipeline.BuildPlanSpace(request);
        var checkerAvailabilityFail = PlanningPipeline.ValidateCollisionCheckerAvailability(request.Options, scene, checker);
        if (checkerAvailabilityFail is not null) return checkerAvailabilityFail;
        var hasGroupMap = request.Options.GroupMap is not null;
        var fullStart = space.ToFull(space.Start);
        // Group embedding returns the same scratch state each time. Snapshot before
        // evaluating the goal, so preflight sees two distinct endpoint configurations.
        if (hasGroupMap)
            fullStart = new JointState(fullStart.Positions);
        var endpointFail = PlanningCollision.ValidateEndpoints(
            fullStart, space.ToFull(space.Goal), scene, checker,
            request.Options.AttachedBodies is { Count: > 0 });
        if (endpointFail is not null)
            return endpointFail;

        var n = space.Dims;
        var low = space.Limits.Select(l => l.MinRadians).ToArray();
        var high = space.Limits.Select(l => l.MaxRadians).ToArray();
        var maxStates = Math.Max(16, options.MaxPathStates);
        var buffer = new double[n * maxStates];

        // Only identity spaces may pass the native buffer directly to the sphere checker.
        var ctx = new NativePlanContext(checker, scene, options.StepRadians,
            space.UsesFullJointOrder ? null : space.ToFull);
        var handle = GCHandle.Alloc(ctx);
        try
        {
            NativeBindings.ValidityCallback stateCb = (statePtr, dims, user) =>
            {
                var context = (NativePlanContext)GCHandle.FromIntPtr(user).Target!;
                return context.ValidityCallback(statePtr, dims);
            };

            lock (NativeSync.Gate)
            {
                var rc = NativeOmpl.motus_ompl_plan(
                    n, low, high, space.Start, space.Goal,
                    options.MaxIterations, options.MaxPlanTimeSeconds, options.StepRadians, options.GoalBias,
                    nativePlannerId,
                    stateCb, null, GCHandle.ToIntPtr(handle),
                    buffer, maxStates, out var count);

                if (rc != NativeOmpl.Ok || count < 2) return null;

                var waypoints = new List<JointState>(count);
                for (var i = 0; i < count; i++)
                {
                    var q = new double[n];
                    Array.Copy(buffer, i * n, q, 0, n);
                    var full = space.ToFull(q);
                    // The route outlives each use of the mapping scratch, including across requests.
                    waypoints.Add(hasGroupMap ? new JointState(full.Positions) : full);
                }

                if (!PathSimplifier.TrySimplify(waypoints, checker, scene, options.StepRadians * 0.5,
                        out var simplified, out var rejectedAnchor))
                    return PathSimplifier.RejectionFailure(plannerLabel, rejectedAnchor);
                return PlanningPipeline.BuildTrajectory(robot, simplified, request.Options, checker, usedNative: true, plannerLabel);
            }
        }
        finally
        {
            handle.Free();
        }
    }
}
