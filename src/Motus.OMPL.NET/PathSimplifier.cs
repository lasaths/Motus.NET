using Motus.Core;

namespace Motus.OMPL.NET;

public static class PathSimplifier
{
    /// <summary>Shorten a path using the supplied discrete segment checks. Paths with at most
    /// two points are returned unchanged and are not checked by this shortcut pass.</summary>
    /// <exception cref="InvalidOperationException">The checker rejected every candidate
    /// from a waypoint, including its required adjacent edge. No partial path is returned.</exception>
    public static IReadOnlyList<JointState> Simplify(
        IReadOnlyList<JointState> path,
        RobotModel robot,
        ICollisionChecker? collision,
        CollisionScene scene,
        double stepRadians)
    {
        if (!TrySimplify(path, collision, scene, stepRadians, out var simplified, out var rejectedAnchor))
            throw new InvalidOperationException(RejectionMessage(rejectedAnchor));
        return simplified;
    }

    internal static bool TrySimplify(
        IReadOnlyList<JointState> path,
        ICollisionChecker? collision,
        CollisionScene scene,
        double stepRadians,
        out IReadOnlyList<JointState> simplified,
        out int rejectedAnchor,
        Func<JointState, JointState, bool>? constraintSegmentFree = null)
    {
        rejectedAnchor = -1;
        if (path.Count <= 2)
        {
            simplified = path;
            return true;
        }

        var route = new List<JointState> { path[0] };
        var anchor = 0;
        while (anchor < path.Count - 1)
        {
            var farthest = -1;
            for (var i = path.Count - 1; i > anchor; i--)
            {
                if ((collision is null || collision.SegmentCollisionFree(path[anchor], path[i], scene, stepRadians)) &&
                    (constraintSegmentFree is null || constraintSegmentFree(path[anchor], path[i])))
                {
                    farthest = i;
                    break;
                }
            }

            // The search includes anchor + 1. Falling back to it after this loop
            // would restore an edge the same check explicitly rejected.
            if (farthest < 0)
            {
                rejectedAnchor = anchor;
                simplified = Array.Empty<JointState>();
                return false;
            }

            route.Add(path[farthest]);
            anchor = farthest;
        }

        simplified = route;
        return true;
    }

    internal static PlanningResult RejectionFailure(string plannerLabel, int anchor) =>
        PlanningResult.Failed(new[]
        {
            new PlanningMessage(PlanningMessageCodes.PathCollision,
                $"{plannerLabel}: {RejectionMessage(anchor)}", PlanningMessageSeverity.Error)
        });

    private static string RejectionMessage(int anchor) =>
        $"Path simplification could not advance: the collision checker rejected every candidate edge " +
        $"from input waypoint {anchor + 1}, including the adjacent edge to waypoint {anchor + 2}.";
}
