using Motus.Core;
using Motus.Geometry;
using Motus.Native;
using Motus.OMPL.NET;
using Motus.OMPL.Native;
using Motus.Presets;

namespace Motus.Core.Tests;

public class NativeOmplIntegrationTests
{
    private static bool ExpectFullNative =>
        string.Equals(Environment.GetEnvironmentVariable("MOTUS_NATIVE_FULL"), "1", StringComparison.Ordinal);

    private static bool RunNativePlanSmoke =>
        string.Equals(Environment.GetEnvironmentVariable("MOTUS_NATIVE_PLAN_SMOKE"), "1", StringComparison.Ordinal);

    [Fact]
    public void NativeOmpl_WhenBuilt_AvailabilitySmoke()
    {
        if (!NativeOmpl.IsAvailable)
        {
            if (ExpectFullNative)
                Assert.Fail($"Native OMPL expected: {NativeBindings.LastError()}");
            return;
        }

        Assert.True(NativeBindings.FclIsAvailable(), NativeBindings.LastError());
        Assert.True(NativeOmpl.motus_ompl_planner_available(NativeBindings.PlannerRrtConnect) != 0);
    }

    [Fact]
    public void NativeOmpl_WhenBuilt_PlanSmoke()
    {
        if (!NativeOmpl.IsAvailable)
        {
            if (ExpectFullNative)
                Assert.Fail($"Native OMPL expected: {NativeBindings.LastError()}");
            return;
        }

        if (ExpectFullNative && !RunNativePlanSmoke)
            return;

        var preset = PresetLoader.LoadByModelName("UR5e");
        var robot = new RobotModel(preset);
        var start = new JointState(new double[6]);
        var goal = new JointState(new[] { 0.5, -0.5, 0.5, -0.5, -0.5, 0.2 });
        var managedIterations = 0;
        var planner = new SamplingPlanner(preset, new SamplingPlannerOptions
        {
            MaxIterations = 3000,
            RandomSeed = 7,
            ReportIteration = (_, _) => managedIterations++
        });

        var result = planner.Plan(new PlanningRequest(robot, start, goal));
        Assert.True(result.Success, string.Join("; ", result.Errors));
        if (RunNativePlanSmoke)
            Assert.Equal(0, managedIterations); // Managed RRT-Connect always reports iteration zero.
        var points = result.Trajectory!.Points;
        Assert.True(points.Count >= 2);
        Assert.Equal(start.Positions, points[0].JointState.Positions);
        Assert.Equal(goal.Positions, points[^1].JointState.Positions);
    }

    [Fact]
    public void NativeOmpl_WhenBuilt_PlanPreservesValidityCallbackContext()
    {
        if (!RunNativePlanSmoke)
            return;
        Assert.True(NativeOmpl.IsAvailable, NativeBindings.LastError());

        const int dimension = 2;
        const int capacity = 128;
        var cookie = new IntPtr(73); // Opaque token; never dereferenced.
        var callbacks = 0;
        var hasWrongContext = false;
        int Check(IntPtr state, int dims, IntPtr userdata)
        {
            callbacks++;
            if (state != IntPtr.Zero && dims == dimension && userdata == cookie)
                return 1;
            hasWrongContext = true;
            return 0;
        }

        double[] start = [0, 0];
        double[] goal = [.4, -.3];
        var path = new double[dimension * capacity];
        var status = NativeOmpl.motus_ompl_plan(
            dimension, [-1, -1], [1, 1], start, goal, 3000, 0, .1, .05,
            NativeBindings.PlannerRrtConnect, Check, null, cookie, path, capacity, out var count);

        Assert.Equal(NativeOmpl.Ok, status);
        Assert.True(callbacks > 0);
        Assert.False(hasWrongContext);
        Assert.InRange(count, 2, capacity);
        Assert.Equal(start, path[..dimension]);
        Assert.Equal(goal, path[((count - 1) * dimension)..(count * dimension)]);
    }
}
