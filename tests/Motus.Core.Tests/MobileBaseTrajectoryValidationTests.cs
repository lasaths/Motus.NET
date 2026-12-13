using Motus.Core;
using Motus.Geometry;

namespace Motus.Core.Tests;

public sealed class MobileBaseTrajectoryValidationTests
{
    private static readonly RobotModel FreeFlyer = new(new RobotPreset
    {
        ModelName = "Offline box hull",
        Family = Units.AerialFamily
    });
    private static readonly JointState NoJoints = new([]);
    private static readonly IBaseFrameCollisionChecker Hull = FreeFlyerHullCollisionChecker.ForFreeFlyerBox();

    [Fact]
    public void HullCollisionAtExplicitPose_IsNotHiddenByClearPreset()
    {
        var scene = Obstacle(2);
        Assert.True(Hull.IsCollisionFree(NoJoints, scene));
        Assert.False(Hull.IsCollisionFree(NoJoints, scene, At(2)));

        var result = Check(Hull, scene, Point(0, At(2)));

        Assert.False(result.IsValid);
        Assert.Contains(result.Errors, e => e.StartsWith("Collision at"));
    }

    [Fact]
    public void ClearExplicitHold_IsNotRejectedBecausePresetCollides()
    {
        var scene = Obstacle(0);
        Assert.False(Hull.IsCollisionFree(NoJoints, scene));
        Assert.True(Hull.IsCollisionFree(NoJoints, scene, At(2)));

        Assert.True(Check(Hull, scene, Point(0, At(2)), Point(1, At(2))).IsValid);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void MovingBase_IsUnsupportedEvenWithClearRecordedEndpoints(bool blockInterior)
    {
        var scene = blockInterior ? Obstacle(2) : new CollisionScene();
        Assert.True(Hull.IsCollisionFree(NoJoints, scene, At(1)));
        Assert.True(Hull.IsCollisionFree(NoJoints, scene, At(3)));
        Assert.Equal(!blockInterior, Hull.IsCollisionFree(NoJoints, scene, At(2)));

        var result = Check(Hull, scene, Point(0, At(1)), Point(1, At(3)));

        Assert.Contains("moving segment with explicit base poses is unsupported", Assert.Single(result.Errors));
        Assert.False(result.IsValid);
    }

    [Fact]
    public void RotationOfBaseLocalPayload_CanCollideAtRecordedPoseWhileHullRemainsClear()
    {
        var scene = Obstacle(-1);
        var attach = new AttachedBody("load", new Frame(1, 0, 0),
            CollisionObject.Box("load-box", Frame.Identity, .12, .12, .12));
        var checker = FreeFlyerHullCollisionChecker.WithAttached([attach]);
        var turned = new BaseFrame(new Frame(0, 0, 0, 0, 0, 0, 1));
        Assert.True(Hull.IsCollisionFree(NoJoints, scene, turned));
        Assert.True(checker.IsCollisionFree(NoJoints, scene, BaseFrame.Identity));
        Assert.False(checker.IsCollisionFree(NoJoints, scene, turned));

        var result = Check(checker, scene, Point(0, BaseFrame.Identity), Point(1, turned));

        Assert.Contains(result.Errors, e => e.StartsWith("Collision at"));
        Assert.Contains(result.Errors, e => e.Contains("moving segment with explicit base poses is unsupported"));
    }

    [Fact]
    public void OppositeQuaternionSigns_AtSameAndLaterTimes_DoNotCreateMotion()
    {
        var positive = new BaseFrame(new Frame(2, 0, 0, .8, 0, 0, .6));
        var negative = new BaseFrame(new Frame(2, 0, 0, -.8, 0, 0, -.6));
        var checker = new PoseRecorder();

        var result = Check(checker, Obstacle(0), Point(0, positive), Point(0, negative), Point(1, positive));

        Assert.True(result.IsValid);
        Assert.Equal(new[] { positive, negative, positive }, checker.Poses);
        Assert.Equal(0, checker.JointOnlyCalls);
    }

    [Fact]
    public void MissingOverrideInMixedTrajectory_UsesPresetAsEffectivePose()
    {
        var checker = new PoseRecorder();
        var preset = FreeFlyer.Preset.BaseFrame;
        var explicitPreset = new BaseFrame(preset.Frame);

        var result = Check(checker, new CollisionScene(), Point(0, explicitPreset), Point(1, null));

        Assert.True(result.IsValid);
        Assert.Equal(new[] { explicitPreset, preset }, checker.Poses);
        Assert.Equal(0, checker.JointOnlyCalls);
    }

    [Fact]
    public void FixedBaseOnly_StillUsesExistingJointOnlyPointAndEdgeQueries()
    {
        var checker = new PoseRecorder();

        var result = Check(checker, new CollisionScene(), Point(0, null), Point(1, null));

        Assert.True(result.IsValid);
        Assert.Empty(checker.Poses);
        Assert.Equal(3, checker.JointOnlyCalls);
    }

    [Fact]
    public void ExplicitPoseMatchingPreset_StillRequiresPoseAwareChecker()
    {
        var checker = new JointOnlyRecorder();

        var result = Check(checker, new CollisionScene(),
            Point(0, FreeFlyer.Preset.BaseFrame), Point(1, FreeFlyer.Preset.BaseFrame));

        Assert.Contains("requires an IBaseFrameCollisionChecker", Assert.Single(result.Errors));
        Assert.False(result.IsValid);
        Assert.Equal(0, checker.Calls);
    }

    [Fact]
    public void JointsMovingAtStationaryExplicitPose_AreNotValidatedWithWrongBaseEdgeOverload()
    {
        var robot = new RobotModel(new RobotPreset
        {
            AxisCount = 1,
            JointLimits = [JointLimit.Radians(-1, 1)]
        });
        var checker = new PoseRecorder();
        var pose = At(2);
        var path = new Trajectory(robot,
        [
            new(0, new([0.0]), baseFrameOverride: pose),
            new(1, new([0.5]), baseFrameOverride: pose),
        ]);

        var result = new TrajectoryValidator().Validate(path, new() { CollisionChecker = checker });

        Assert.Contains("moving segment with explicit base poses is unsupported", Assert.Single(result.Errors));
        Assert.False(result.IsValid);
        Assert.Equal(new[] { pose, pose }, checker.Poses);
        Assert.Equal(0, checker.JointOnlyCalls);
    }

    [Fact]
    public void WithoutChecker_StillValidatesTimestampsAndReportsCollisionUnverified()
    {
        var moving = Check(null, new CollisionScene(), Point(0, At(1)), Point(1, At(2)));
        var instantaneous = Check(null, new CollisionScene(), Point(0, At(1)), Point(0, At(2)));

        Assert.True(moving.IsValid);
        Assert.Contains("TrajectoryValidator: no collision checker supplied.", moving.Warnings);
        Assert.Contains("zero duration", Assert.Single(instantaneous.Errors));
    }

    public static IEnumerable<object[]> BadPoses =>
    [
        [new Frame(double.NaN, 0, 0)],
        [new Frame(0, double.PositiveInfinity, 0)],
        [new Frame(0, 0, 0, double.NaN)],
        [new Frame(0, 0, 0, 0)],
        [new Frame(0, 0, 0, 2)],
        [new Frame(0, 0, 0, double.MaxValue)]
    ];

    [Theory]
    [MemberData(nameof(BadPoses))]
    public void BadBasePose_IsNeverSentToChecker_AndDoesNotBridgeInvalidSamples(Frame bad)
    {
        var checker = new PoseRecorder();
        var scene = new CollisionScene();
        var result = Check(checker, scene, Point(0, At(1)), Point(1, new BaseFrame(bad)), Point(2, At(3)));

        Assert.Contains("invalid base pose", Assert.Single(result.Errors));
        Assert.Equal(new[] { 1.0, 3.0 }, checker.Poses.Select(p => p.Frame.X));
        Assert.Equal(0, checker.JointOnlyCalls);
        Assert.Contains("invalid base pose", Assert.Single(Check(null, scene, Point(0, new BaseFrame(bad))).Errors));
    }

    [Theory]
    [InlineData(double.NaN)]
    [InlineData(double.PositiveInfinity)]
    [InlineData(-1)]
    public void InvalidTime_IsNotSentToPoseAwareChecker(double time)
    {
        var checker = new PoseRecorder();
        var result = Check(checker, new CollisionScene(), Point(time, At(1)), Point(2, At(2)));

        Assert.Contains("invalid timestamp", Assert.Single(result.Errors));
        Assert.Equal(2, Assert.Single(checker.Poses).Frame.X);
        Assert.Equal(0, checker.JointOnlyCalls);
    }

    private static BaseFrame At(double x) => new(new Frame(x, 0, 0));
    private static CollisionScene Obstacle(double x) => new(
        [CollisionObject.Box("fixture-obstacle", At(x).Frame, .12, .12, .12)]);
    private static TrajectoryPoint Point(double time, BaseFrame? pose) =>
        new(time, NoJoints, baseFrameOverride: pose);
    private static ValidationResult Check(ICollisionChecker? checker, CollisionScene scene, params TrajectoryPoint[] points) =>
        new TrajectoryValidator().Validate(new Trajectory(FreeFlyer, points),
            new() { CollisionChecker = checker, CollisionScene = scene });

    private sealed class JointOnlyRecorder : ICollisionChecker
    {
        public int Calls { get; private set; }
        public bool IsCollisionFree(JointState state, CollisionScene scene) { Calls++; return true; }
    }

    private sealed class PoseRecorder : IBaseFrameCollisionChecker
    {
        public List<BaseFrame> Poses { get; } = [];
        public int JointOnlyCalls { get; private set; }
        public bool IsCollisionFree(JointState state, CollisionScene scene, BaseFrame baseFrame)
        {
            Poses.Add(baseFrame);
            return true;
        }

        public bool IsCollisionFree(JointState state, CollisionScene scene) { JointOnlyCalls++; return true; }
        public bool SegmentCollisionFree(JointState from, JointState to, CollisionScene scene, double configurationStep)
        {
            JointOnlyCalls++;
            return true;
        }
    }
}
