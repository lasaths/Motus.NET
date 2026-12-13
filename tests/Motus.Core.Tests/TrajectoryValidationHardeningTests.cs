namespace Motus.Core.Tests;

public class TrajectoryValidationHardeningTests
{
    [Theory]
    [InlineData(double.NaN)]
    [InlineData(double.PositiveInfinity)]
    [InlineData(double.NegativeInfinity)]
    [InlineData(-0.25)]
    public void RejectsInvalidTimestamp(double seconds)
    {
        var result = new TrajectoryValidator().Validate(Path(Point(seconds, 0), Point(1, 0)));

        Assert.False(result.IsValid);
        Assert.Contains(result.Errors, error => error.Contains("invalid timestamp"));
    }

    [Fact]
    public void RejectsDecreasingTime()
    {
        var result = new TrajectoryValidator().Validate(Path(Point(1, 0), Point(0.5, 0)));

        Assert.False(result.IsValid);
        Assert.Contains(result.Errors, error => error.Contains("Non-monotonic time"));
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void RejectsJointOrBaseMotionAtTheSameTime(bool moveJoints)
    {
        var second = moveJoints
            ? Point(1, 0.5)
            : new TrajectoryPoint(1, new JointState([0.0]), baseFrameOverride: new BaseFrame(new Frame(0.1, 0, 0)));

        var result = new TrajectoryValidator().Validate(Path(Point(1, 0), second));

        Assert.False(result.IsValid);
        Assert.Contains(result.Errors, error => error.Contains("zero duration"));
    }

    [Fact]
    public void AllowsStationaryMetadataChangeAtTheSameTime()
    {
        var second = new TrajectoryPoint(
            1, new JointState([0.0]), MotionPrimitiveType.Set, segmentIndex: 1,
            baseFrameOverride: new BaseFrame(new Frame(0, 0, 0, -1)));

        var result = new TrajectoryValidator().Validate(Path(Point(1, 0), second, Point(2, 0.25)));

        Assert.True(result.IsValid, string.Join("; ", result.Errors));
    }

    [Theory]
    [InlineData(MotionPrimitiveType.Set)]
    [InlineData(MotionPrimitiveType.Wait)]
    public void MovingDwellIsRejectedByValidationAndRetiming(MotionPrimitiveType type)
    {
        var trajectory = Path(Point(0, 0), new TrajectoryPoint(1, new JointState([0.25]), type));
        var result = new TrajectoryValidator().Validate(trajectory);

        Assert.False(result.IsValid);
        Assert.Contains(result.Errors, error => error.Contains("dwell") && error.Contains("hold joint position"));
        Assert.Contains("SET/WAIT dwell", Assert.Throws<ArgumentException>(() => TrajectoryRetimer.Retime(trajectory)).Message);
    }

    [Theory]
    [InlineData(MotionPrimitiveType.Set)]
    [InlineData(MotionPrimitiveType.Wait)]
    public void DwellCannotMoveOnlyTheBase(MotionPrimitiveType type)
    {
        var displacedBase = new BaseFrame(new Frame(0.1, 0, 0));
        var trajectory = Path(Point(0, 0),
            new TrajectoryPoint(1, new JointState([0.0]), type, baseFrameOverride: displacedBase));

        var result = new TrajectoryValidator().Validate(trajectory);

        Assert.False(result.IsValid);
        Assert.Contains(result.Errors, error => error.Contains("hold joint position and base pose"));
    }

    [Fact]
    public void RetimingAndValidatedExportPreserveAStationaryDwell()
    {
        var trajectory = Path(Point(0, 0),
            new TrajectoryPoint(0.5, new JointState([0.0]), MotionPrimitiveType.Wait, segmentIndex: 0),
            Point(1, 0.25));

        var export = TrajectoryExport.Export(trajectory, new TrajectoryExportOptions { Retime = true, Validate = true });

        Assert.True(export.Validation!.IsValid, string.Join("; ", export.Validation.Errors));
        Assert.Equal(MotionPrimitiveType.Wait, export.Trajectory.Points[1].MotionType);
        Assert.Equal(0.5, export.Trajectory.Points[1].TimeSeconds - export.Trajectory.Points[0].TimeSeconds);
        Assert.Equal(0, Assert.Single(export.Trajectory.Points[1].JointState.Positions));
        Assert.Equal(0.25, Assert.Single(export.Trajectory.Points[2].JointState.Positions));
    }

    [Fact]
    public void RejectsUnrepresentableSegmentVelocityWithoutConfiguredLimits()
    {
        var result = new TrajectoryValidator().Validate(Path(Point(0, 0), Point(double.Epsilon, 0.5)));

        Assert.False(result.IsValid);
        Assert.Contains(result.Errors, error => error.Contains("segment velocity is not finite"));
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void UnrepresentableEdgeDoesNotReachCollisionChecker(bool overflowingDelta)
    {
        var trajectory = overflowingDelta
            ? new Trajectory(CreateRobot(JointLimit.Radians(-double.MaxValue, double.MaxValue)),
                [Point(0, -double.MaxValue), Point(double.MaxValue, double.MaxValue)])
            : Path(Point(0, 0), Point(double.Epsilon, 0.5));
        var checker = new RecordingChecker();

        var result = new TrajectoryValidator().Validate(trajectory,
            new TrajectoryValidationOptions { CollisionChecker = checker });

        Assert.False(result.IsValid);
        Assert.Contains(result.Errors, error => error.Contains("segment velocity is not finite"));
        Assert.Equal(2, checker.StateChecks);
        Assert.Equal(0, checker.SegmentChecks);
    }

    [Fact]
    public void RejectsUnrepresentableSegmentAccelerationOnlyWhenEnabled()
    {
        // Both interval velocities are finite; their change divided by the interval overflows.
        var trajectory = Path(Point(0, 0), Point(1e-160, 1), Point(2e-160, 0));
        var validator = new TrajectoryValidator();
        var result = validator.Validate(trajectory);

        Assert.False(result.IsValid);
        Assert.Single(result.Errors, error => error.Contains("segment acceleration is not finite"));
        Assert.True(validator.Validate(trajectory, new TrajectoryValidationOptions { CheckAcceleration = false }).IsValid);
    }

    [Theory]
    [InlineData(double.NaN)]
    [InlineData(double.PositiveInfinity)]
    [InlineData(2)]
    public void InvalidJointValuesAreNotPassedToTheCollisionChecker(double invalidPosition)
    {
        var checker = new RecordingChecker();
        var result = new TrajectoryValidator().Validate(Path(Point(0, 0), Point(1, invalidPosition), Point(2, 0.25), Point(3, 0)),
            new TrajectoryValidationOptions { CollisionChecker = checker });

        Assert.False(result.IsValid);
        Assert.Equal(3, checker.StateChecks);
        Assert.Equal(1, checker.SegmentChecks);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void RejectsMismatchedAxisCountWithoutCheckingMalformedEdges(bool invalidFirst)
    {
        var bad = Point(invalidFirst ? 0 : 1);
        var good = Point(invalidFirst ? 1 : 0, 0.25);
        var checker = new RecordingChecker();

        var result = new TrajectoryValidator().Validate(
            invalidFirst ? Path(bad, good) : Path(good, bad),
            new TrajectoryValidationOptions { CollisionChecker = checker });

        Assert.False(result.IsValid);
        Assert.Contains(result.Errors, error => error.Contains("Joint count mismatch"));
        Assert.Equal(1, checker.StateChecks);
        Assert.Equal(0, checker.SegmentChecks);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void ChecksStateAndSegmentInAnEmptyExternalScene(bool blockSegment)
    {
        var checker = new RecordingChecker { StateFree = blockSegment, SegmentFree = !blockSegment };
        var result = new TrajectoryValidator().Validate(Path(Point(0, 0), Point(1, 0.25)),
            new TrajectoryValidationOptions { CollisionChecker = checker, CollisionScene = new CollisionScene() });

        Assert.False(result.IsValid);
        Assert.Contains(result.Errors, error => error.StartsWith(blockSegment ? "Collision between" : "Collision at"));
        Assert.Equal(2, checker.StateChecks);
        Assert.Equal(1, checker.SegmentChecks);
    }

    [Fact]
    public void EmptySceneStillRejectsAnIntermediateTreeSelfCollision()
    {
        var (_, robot, _) = TreeSelfCollisionTests.Load();
        var checker = TreeSelfCollisionTests.Checker(0);
        var scene = new CollisionScene();
        var left = Point(0, -Math.PI / 2, Math.PI);
        var right = Point(10, Math.PI / 2, Math.PI);
        Assert.True(checker.IsCollisionFree(left.JointState, scene), checker.LastHit);
        Assert.True(checker.IsCollisionFree(right.JointState, scene), checker.LastHit);

        var trajectory = new Trajectory(robot, [left, right]);
        var result = new TrajectoryValidator().Validate(trajectory,
            new TrajectoryValidationOptions { CollisionChecker = checker, CollisionScene = scene });
        Assert.False(result.IsValid);
        Assert.Single(result.Errors, error => error.StartsWith("Collision between"));

        var allowed = new TrajectoryValidator().Validate(trajectory, new TrajectoryValidationOptions
        {
            CollisionChecker = checker,
            CollisionScene = new CollisionScene(allowedPairs: [("base", "arm2")])
        });
        Assert.True(allowed.IsValid, string.Join("; ", allowed.Errors));
    }

    [Fact]
    public void ExportReportsValidationFailureWithAnImplicitEmptyScene()
    {
        var result = TrajectoryExport.Export(Path(Point(0, 0)), new TrajectoryExportOptions
        {
            Validate = true,
            Validation = new TrajectoryValidationOptions { CollisionChecker = new RecordingChecker { StateFree = false } }
        });

        Assert.NotNull(result.Validation);
        Assert.False(result.Validation.IsValid);
        Assert.Contains(result.Validation.Errors, error => error.StartsWith("Collision at"));
        Assert.Contains("jointsRadians", result.Json);
    }

    [Fact]
    public void DynamicDiagnosticsUseTheAxisUnit()
    {
        var robot = CreateRobot(JointLimit.Radians(-1, 1, 0.2, 0.2), JointLimit.Meters(-1, 1, 0.2, 0.2));
        var trajectory = new Trajectory(robot, [Point(0, 0, 0), Point(1, 0.5, 0.5), Point(2, 0.5, 0.5)]);

        var result = new TrajectoryValidator().Validate(trajectory);

        Assert.Contains(result.Errors, error => error.StartsWith("Joint 1 velocity") && error.Contains(" rad/s"));
        Assert.Contains(result.Errors, error => error.StartsWith("Joint 2 velocity") && error.Contains(" m/s"));
        Assert.Contains(result.Errors, error => error.StartsWith("Joint 2 acceleration") && error.Contains(" m/s²"));
    }

    private static Trajectory Path(params TrajectoryPoint[] points) =>
        new(CreateRobot(JointLimit.Radians(-1, 1)), points);

    private static RobotModel CreateRobot(params JointLimit[] limits) => new(new RobotPreset
    {
        Manufacturer = RobotManufacturer.UniversalRobots,
        ModelName = "Validator test",
        AxisCount = limits.Length,
        JointLimits = limits
    });

    private static TrajectoryPoint Point(double seconds, params double[] joints) => new(seconds, new JointState(joints));

    private sealed class RecordingChecker : ICollisionChecker
    {
        public int StateChecks { get; private set; }
        public int SegmentChecks { get; private set; }
        public bool StateFree { get; init; } = true;
        public bool SegmentFree { get; init; } = true;

        public bool IsCollisionFree(JointState state, CollisionScene scene)
        {
            Assert.Equal(1, state.AxisCount);
            Assert.Empty(scene.Objects);
            StateChecks++;
            return StateFree;
        }

        public bool SegmentCollisionFree(JointState from, JointState to, CollisionScene scene, double configurationStep)
        {
            Assert.Equal(1, from.AxisCount);
            Assert.Equal(1, to.AxisCount);
            Assert.Empty(scene.Objects);
            SegmentChecks++;
            return SegmentFree;
        }
    }
}
