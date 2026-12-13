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
        var planner = new RrtConnectPlanner(preset, new RrtConnectOptions
        {
            MaxIterations = 3000,
            RandomSeed = 7
        });

        var result = planner.Plan(new PlanningRequest(robot, start, goal));
        Assert.True(result.Success, string.Join("; ", result.Errors));
        Assert.Contains("native", string.Join(" ", result.Warnings), StringComparison.OrdinalIgnoreCase);
    }

    [Fact]
    public void NativeFcl_WhenBuilt_ChecksInteriorAndRejectsUnsupportedSampling()
    {
        if (!ExpectFullNative && !FclCollisionChecker.IsAvailable) return;
        Assert.True(FclCollisionChecker.IsAvailable,
            $"Native FCL required: this lane must exercise FCL (native library loaded: {NativeBindings.LibraryLoaded}).");

        var chain = new SerialJointChain([new JointDefinition(0, 0, 0, 0, 0, 0, 1, 0, 0,
            Motion: JointMotionType.Prismatic)]);
        var robot = new RobotModel(
            new RobotPreset
            {
                Manufacturer = RobotManufacturer.Unknown,
                ModelName = "FCL prismatic segment fixture",
                AxisCount = 1,
                JointLimits = [JointLimit.Meters(-0.2, 0.2)]
            },
            new RobotCollisionModel([new LinkCollisionGeometry(0, "slider",
                CollisionObject.Sphere("slider", Frame.Identity, 0.02))]));

        // The constructor selects native FCL for this supported model. Neither of the scenes
        // contains a mesh or plane, so the wrapper has no reason to switch to its fallback.
        Assert.True(FclCollisionChecker.SupportsFcl(robot));
        using var checker = new FclCollisionChecker(robot, chain);
        var from = new JointState([-0.10]);
        var to = new JointState([0.10]);
        var empty = new CollisionScene();
        var blocked = new CollisionScene([CollisionObject.Sphere("center block", Frame.Identity, 0.02)]);

        Assert.True(checker.IsCollisionFree(from, blocked));
        Assert.True(checker.IsCollisionFree(to, blocked));
        Assert.False(checker.SegmentCollisionFree(from, to, blocked, 0.01));
        Assert.True(checker.SegmentCollisionFree(from, to, empty, 0.01));
        Assert.False(checker.SegmentCollisionFree(from, to, empty, 1e-12));
    }
}
