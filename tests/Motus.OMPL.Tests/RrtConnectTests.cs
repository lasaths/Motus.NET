using System.Diagnostics;
using Motus.Core;
using Motus.Geometry;
using Motus.OMPL.NET;
using Motus.Presets;
using Xunit.Abstractions;

namespace Motus.OMPL.Tests;

public class RrtConnectTests
{
  private readonly ITestOutputHelper? _output;
  private static RobotPreset? _ur5ePreset;

  public RrtConnectTests(ITestOutputHelper? output = null) => _output = output;

  private static string ResourcesRoot =>
    Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "..", "..", "resources", "robots"));

  private static RobotPreset Ur5ePreset =>
    _ur5ePreset ??= PresetLoader.LoadByModelName("UR5e", ResourcesRoot);

  [Fact]
  public void PlansFreeSpace()
  {
    var preset = PresetLoader.LoadByModelName("UR5e", ResourcesRoot);
    var robot = new RobotModel(preset);
    var start = new JointState(new double[6]);
    var goal = new JointState(new[] { 0.5, -0.5, 0.5, -0.5, -0.5, 0.2 });
    var planner = new RrtConnectPlanner(preset, new RrtConnectOptions { MaxIterations = 3000, RandomSeed = 3 });
    var result = planner.Plan(new PlanningRequest(robot, start, goal));
    Assert.True(result.Success, string.Join("; ", result.Errors));
  }

  [Fact]
  public void PlansAroundObstacle()
  {
    var preset = PresetLoader.LoadByModelName("UR5e", ResourcesRoot);
    var robot = new RobotModel(preset);
    var start = new JointState(new double[6]);
    var goal = new JointState(new[] { 0.6, -0.6, 0.6, -0.6, -0.6, 0.3 });
    var checker = new SphereCollisionChecker(preset);
    var scene = FindBlockingScene(checker, preset, start, goal, 0.08)
      ?? throw new InvalidOperationException("Could not place a blocking obstacle for RRT test.");

    var opts = new PlanningOptions { CollisionScene = scene, MaxJointStepRadians = 0.08, CollisionChecker = checker };
    var planner = new RrtConnectPlanner(checker, new RrtConnectOptions { MaxIterations = 10000, RandomSeed = 11 });
    var result = planner.Plan(new PlanningRequest(robot, start, goal, opts));
    Assert.True(result.Success, string.Join("; ", result.Errors));
    var val = new TrajectoryValidator().Validate(result.Trajectory!, new TrajectoryValidationOptions
    {
      CollisionChecker = checker,
      CollisionScene = scene,
      CheckAcceleration = false
    });
    Assert.True(val.IsValid, string.Join("; ", val.Errors));
  }

  [Fact]
  public void PlansAroundObstacle_PathStartsAtStart()
  {
    var preset = PresetLoader.LoadByModelName("UR5e", ResourcesRoot);
    var robot = new RobotModel(preset);
    var start = new JointState(new double[6]);
    var goal = new JointState(new[] { 0.6, -0.6, 0.6, -0.6, -0.6, 0.3 });
    var checker = new SphereCollisionChecker(preset);
    var scene = FindBlockingScene(checker, preset, start, goal, 0.08)
      ?? throw new InvalidOperationException("Could not place a blocking obstacle for RRT direction test.");

    var opts = new PlanningOptions { CollisionScene = scene, MaxJointStepRadians = 0.08, CollisionChecker = checker };
    for (var seed = 0; seed < 32; seed++)
    {
      var planner = new RrtConnectPlanner(checker, new RrtConnectOptions { MaxIterations = 10000, RandomSeed = seed, PreferManaged = true });
      var result = planner.Plan(new PlanningRequest(robot, start, goal, opts));
      if (seed == 15)
      {
        // This deterministic path used to emit its third edge even though the
        // shortcut pass had rejected that edge at its configured half-step.
        Assert.False(result.Success);
        Assert.Null(result.Trajectory);
        var rejection = Assert.Single(result.Messages);
        Assert.Equal(PlanningMessageCodes.PathCollision, rejection.Code);
        Assert.Contains("waypoint 8", rejection.Message);
        Assert.Contains("waypoint 9", rejection.Message);
        continue;
      }

      Assert.True(result.Success, $"seed={seed}: {string.Join("; ", result.Errors)}");
      var points = result.Trajectory!.Points;
      var first = points[0].JointState;
      var last = points[^1].JointState;
      Assert.True(JointNear(first, start), $"seed={seed}: path should start at start");
      Assert.True(JointNear(last, goal), $"seed={seed}: path should end at goal");
      for (var i = 1; i < points.Count; i++)
        Assert.True(checker.SegmentCollisionFree(points[i-1].JointState, points[i].JointState, scene, .06),
          $"seed={seed}: edge {i} must be clear at the configured shortcut step");
    }
  }

  private static bool JointNear(JointState a, JointState b, double tol = 1e-6)
  {
    if (a.AxisCount != b.AxisCount) return false;
    for (var i = 0; i < a.AxisCount; i++)
      if (Math.Abs(a.Positions[i] - b.Positions[i]) > tol) return false;
    return true;
  }

  [Fact]
  public void PlansAroundObstacle_WithRobotMeshCheckerViaOptions()
  {
    var model = PresetLoader.LoadRobotModelByName("UR5e", ResourcesRoot);
    var robot = model;
    var start = new JointState(new double[6]);
    var goal = new JointState(new[] { 0.6, -0.6, 0.6, -0.6, -0.6, 0.3 });
    var checker = new RobotMeshCollisionChecker(model);
    var scene = FindBlockingScene(checker, model.Preset, start, goal, 0.08)
      ?? throw new InvalidOperationException("Could not place a blocking obstacle for mesh RRT test.");

    var opts = new PlanningOptions { CollisionScene = scene, MaxJointStepRadians = 0.08, CollisionChecker = checker };
    var planner = new RrtConnectPlanner(model.Preset, new RrtConnectOptions { MaxIterations = 10000, RandomSeed = 11 });
    var result = planner.Plan(new PlanningRequest(robot, start, goal, opts));
    Assert.True(result.Success, string.Join("; ", result.Errors));
  }

    [Fact]
  public void PlansMultiGoalSequenceAroundObstacle()
  {
    var total = Stopwatch.StartNew();
    var preset = Ur5ePreset;
    var robot = new RobotModel(preset);
    var checker = new SphereCollisionChecker(preset);
    var planner = new RrtConnectPlanner(checker, new RrtConnectOptions
    {
      MaxIterations = 2800,
      StepRadians = 0.15,
      RandomSeed = 17
    });

    var start = new JointState(new double[6]);
    var goals = new[]
    {
      new JointState(new[] { 0.35, -0.45, 0.55, -0.45, -0.45, 0.20 }),
      new JointState(new[] { 0.55, -0.70, 0.80, -0.60, -0.55, 0.25 }),
      new JointState(new[] { 0.70, -0.80, 0.90, -0.70, -0.65, 0.30 }),
    };

    var sceneSw = Stopwatch.StartNew();
    var scene = FindBlockingScene(checker, preset, start, goals[0], 0.08)
      ?? throw new InvalidOperationException("Could not place a blocking obstacle for multi-goal RRT test.");
    sceneSw.Stop();
    Assert.False(checker.SegmentCollisionFree(start, goals[0], scene, 0.08));

    var validator = new TrajectoryValidator();
    var from = start;
    var planMs = 0L;
    var validateMs = 0L;
    for (var i = 0; i < goals.Length; i++)
    {
      var goal = goals[i];
      var opts = new PlanningOptions
      {
        CollisionScene = scene,
        CollisionChecker = checker,
        MaxJointStepRadians = 0.08
      };

      var planSw = Stopwatch.StartNew();
      var result = planner.Plan(new PlanningRequest(robot, from, goal, opts));
      planSw.Stop();
      planMs += planSw.ElapsedMilliseconds;
      Assert.True(result.Success, $"Segment {i} failed: {string.Join("; ", result.Errors)}");

      var valSw = Stopwatch.StartNew();
      var val = validator.Validate(result.Trajectory!, new TrajectoryValidationOptions
      {
        CollisionChecker = checker,
        CollisionScene = scene,
        CheckAcceleration = false
      });
      valSw.Stop();
      validateMs += valSw.ElapsedMilliseconds;
      Assert.True(val.IsValid, $"Segment {i} invalid: {string.Join("; ", val.Errors)}");
      from = goal;
    }

    total.Stop();
    _output?.WriteLine($"scene={sceneSw.ElapsedMilliseconds}ms plan={planMs}ms validate={validateMs}ms total={total.ElapsedMilliseconds}ms");
    Assert.True(planMs < 1200, $"Multi-goal obstacle planning too slow: plan={planMs}ms total={total.ElapsedMilliseconds}ms");
  }

  private static CollisionScene? FindBlockingScene(
    ICollisionChecker checker,
    RobotPreset preset,
    JointState start,
    JointState goal,
    double stepRadians)
  {
    var fk = new DhForwardKinematics(preset);
    for (var s = 1; s <= 7; s++)
    {
      var alpha = s / 8.0;
      var q = new double[start.AxisCount];
      for (var i = 0; i < q.Length; i++)
        q[i] = start.Positions[i] + alpha * (goal.Positions[i] - start.Positions[i]);
      var mid = fk.ComputeTcp(new JointState(q), preset.BaseFrame, preset.ToolFrame);
      var trial = new CollisionScene(new[] { CollisionObject.Sphere("block", mid.Tcp, 0.05) });
      if (checker.IsCollisionFree(start, trial) && checker.IsCollisionFree(goal, trial)
          && !checker.SegmentCollisionFree(start, goal, trial, stepRadians))
        return trial;
    }
    return null;
  }

  [Fact]
  public void PathSimplifier_ReducesWaypoints()
  {
    var preset = PresetLoader.LoadByModelName("UR5e", ResourcesRoot);
    var robot = new RobotModel(preset);
    var path = new[]
    {
      new JointState(new double[6]),
      new JointState(new[] { 0.1, 0, 0, 0, 0, 0 }),
      new JointState(new[] { 0.2, 0, 0, 0, 0, 0 }),
      new JointState(new[] { 0.3, 0, 0, 0, 0, 0 }),
    };
    var simplified = PathSimplifier.Simplify(path, robot, null, new CollisionScene(), 0.05);
    Assert.True(simplified.Count <= path.Length);
    Assert.Equal(0, simplified[0].Positions[0], 6);
    Assert.Equal(0.3, simplified[^1].Positions[0], 6);
  }

  [Fact]
  public void NativeOmpl_IsUnavailableWithoutNativeBuild()
  {
    if (string.Equals(Environment.GetEnvironmentVariable("MOTUS_NATIVE_FULL"), "1", StringComparison.Ordinal))
      return;
    Assert.False(Motus.OMPL.Native.NativeOmpl.IsAvailable);
  }

  [Fact]
  public void RejectsNonPositiveStepRadians()
  {
    var preset = PresetLoader.LoadByModelName("UR5e", ResourcesRoot);
    var robot = new RobotModel(preset);
    var planner = new RrtConnectPlanner(preset, new RrtConnectOptions { StepRadians = 0 });
    var result = planner.Plan(new PlanningRequest(
      robot,
      new JointState(new double[6]),
      new JointState(new[] { 0.3, -0.2, 0.2, -0.1, 0.1, 0.1 })));
    Assert.False(result.Success);
    Assert.Contains(result.Errors, e => e.Contains("StepRadians", StringComparison.OrdinalIgnoreCase));
  }

  [Fact]
  public void HolonomicSe2_AppendsBaseDofAndReturnsBaseFrames()
  {
    var robot = MobileSmokeRobot();
    var start = new JointState(new[] { 0.0 });
    var goal = new JointState(new[] { 0.0 });
    var targetBase = new MobilityModel.HolonomicSE2(0.45, -0.2, 0.35);

    var planner = new SamplingPlanner(robot.Preset, new SamplingPlannerOptions
    {
      PreferManaged = true,
      MaxIterations = 800,
      StepRadians = 0.25,
      ConnectThresholdRadians = 0.25,
      GoalBias = 1.0,
      RandomSeed = 19
    });
    var result = planner.Plan(new PlanningRequest(
      robot,
      start,
      goal,
      new PlanningOptions { Mobility = targetBase, MaxJointStepRadians = 0.05 }));

    Assert.True(result.Success, string.Join("; ", result.Errors));
    Assert.NotNull(result.Trajectory!.Points[^1].BaseFrameOverride);
    var end = result.Trajectory.Points[^1].BaseFrameOverride!.Frame;
    Assert.InRange(end.X - targetBase.X, -1e-6, 1e-6);
    Assert.InRange(end.Y - targetBase.Y, -1e-6, 1e-6);
    Assert.Contains(result.Warnings, w => w.Contains(MobilityMethodRefs.LaVallePlanningAlgorithmsUrl, StringComparison.Ordinal));
  }

  [Fact]
  public void HolonomicSe2_RejectsDefaultBoundViolationWithStatus()
  {
    var robot = MobileSmokeRobot();
    var planner = new SamplingPlanner(robot.Preset, new SamplingPlannerOptions
    {
      PreferManaged = true,
      MaxIterations = 10
    });
    var result = planner.Plan(new PlanningRequest(
      robot,
      new JointState(new[] { 0.0 }),
      new JointState(new[] { 0.0 }),
      new PlanningOptions { Mobility = new MobilityModel.HolonomicSE2(2.5, 0, 0) }));

    Assert.False(result.Success);
    Assert.Contains(result.Messages, m => m.Code == PlanningMessageCodes.InvalidOptions);
    Assert.Contains(result.Errors, e => e.Contains("HolonomicSE2 X", StringComparison.OrdinalIgnoreCase));
  }

  [Fact]
  public void HolonomicSe3_AppendsSixBaseDofAndReturnsBaseFrames()
  {
    var robot = AerialSmokeRobot();
    var start = new JointState(Array.Empty<double>());
    var goal = new JointState(Array.Empty<double>());
    var targetBase = new MobilityModel.HolonomicSE3(0.4, -0.15, 1.2, 0.05, -0.1, 0.25);

    var planner = new SamplingPlanner(robot.Preset, new SamplingPlannerOptions
    {
      PreferManaged = true,
      MaxIterations = 1200,
      StepRadians = 0.2,
      ConnectThresholdRadians = 0.2,
      GoalBias = 1.0,
      RandomSeed = 21
    });
    var result = planner.Plan(new PlanningRequest(
      robot,
      start,
      goal,
      new PlanningOptions
      {
        Mobility = targetBase,
        MobilityBoundsSE3 = MobilityBoundsSE3.Default,
        MaxJointStepRadians = 0.05
      }));

    Assert.True(result.Success, string.Join("; ", result.Errors));
    Assert.NotNull(result.Trajectory!.Points[^1].BaseFrameOverride);
    var end = result.Trajectory.Points[^1].BaseFrameOverride!.Frame;
    Assert.True(MobilityModel.HolonomicSE3.TryFromFrame(end, out var endPose, out var status), status);
    Assert.InRange(endPose.X - targetBase.X, -1e-5, 1e-5);
    Assert.InRange(endPose.Y - targetBase.Y, -1e-5, 1e-5);
    Assert.InRange(endPose.Z - targetBase.Z, -1e-5, 1e-5);
    Assert.Contains(result.Warnings, w => w.Contains("HolonomicSE3", StringComparison.Ordinal));
    Assert.Contains(result.Warnings, w => w.Contains(MobilityMethodRefs.LaVallePlanningAlgorithmsUrl, StringComparison.Ordinal));
  }

  [Fact]
  public void HolonomicSe3_RejectsBoundViolationAndSingularityWithStatus()
  {
    var robot = AerialSmokeRobot();
    var planner = new SamplingPlanner(robot.Preset, new SamplingPlannerOptions
    {
      PreferManaged = true,
      MaxIterations = 10
    });

    var oob = planner.Plan(new PlanningRequest(
      robot,
      new JointState(Array.Empty<double>()),
      new JointState(Array.Empty<double>()),
      new PlanningOptions
      {
        Mobility = new MobilityModel.HolonomicSE3(0, 0, 5.0, 0, 0, 0)
      }));
    Assert.False(oob.Success);
    Assert.Contains(oob.Messages, m => m.Code == PlanningMessageCodes.InvalidOptions);
    Assert.Contains(oob.Errors, e => e.Contains("HolonomicSE3 Z", StringComparison.OrdinalIgnoreCase));

    var singular = planner.Plan(new PlanningRequest(
      robot,
      new JointState(Array.Empty<double>()),
      new JointState(Array.Empty<double>()),
      new PlanningOptions
      {
        Mobility = new MobilityModel.HolonomicSE3(0, 0, 1.0, 0, Math.PI / 2, 0)
      }));
    Assert.False(singular.Success);
    Assert.Contains(singular.Errors, e => e.Contains("singular", StringComparison.OrdinalIgnoreCase));
  }

  [Fact]
  public void HolonomicSe3_CollisionClear_PlansAroundFreeFlyerHullObstacle()
  {
    var robot = AerialSmokeRobot();
    var start = new JointState(Array.Empty<double>());
    var goal = new JointState(Array.Empty<double>());
    var targetBase = new MobilityModel.HolonomicSE3(1.4, 0, 0.5, 0, 0, 0);
    var checker = FreeFlyerHullCollisionChecker.ForFreeFlyerBox(robot.Preset.BaseFrame);
    // Pillar between start (0,0,0.5) and goal (1.4,0,0.5) — planner must detour in Y.
    var pillar = CollisionObject.Box("pillar", new Frame(0.7, 0, 0.5), halfX: 0.12, halfY: 0.35, halfZ: 0.35);
    var scene = new CollisionScene(new[] { pillar });

    Assert.True(checker.IsCollisionFree(start, scene, robot.Preset.BaseFrame));
    Assert.True(checker.IsCollisionFree(goal, scene, new BaseFrame(targetBase.BaseFrame)));
    Assert.False(checker.IsCollisionFree(start, scene, new BaseFrame(new Frame(0.7, 0, 0.5))));

    var planner = new SamplingPlanner(robot.Preset, new SamplingPlannerOptions
    {
      PreferManaged = true,
      MaxIterations = 8000,
      StepRadians = 0.15,
      ConnectThresholdRadians = 0.2,
      GoalBias = 0.15,
      RandomSeed = 7
    });
    var result = planner.Plan(new PlanningRequest(
      robot,
      start,
      goal,
      new PlanningOptions
      {
        Mobility = targetBase,
        MobilityBoundsSE3 = MobilityBoundsSE3.Default,
        CollisionScene = scene,
        CollisionChecker = checker,
        MaxJointStepRadians = 0.05
      }));

    Assert.True(result.Success, string.Join("; ", result.Errors));
    Assert.True(result.Trajectory!.Points.Count >= 2);
    foreach (var pt in result.Trajectory.Points)
    {
      Assert.NotNull(pt.BaseFrameOverride);
      Assert.True(checker.IsCollisionFree(pt.JointState, scene, pt.BaseFrameOverride!));
    }
  }

  [Fact]
  public void HolonomicSe3_CollisionBlocked_GoalInsideObstacleFails()
  {
    var robot = AerialSmokeRobot();
    var checker = FreeFlyerHullCollisionChecker.ForFreeFlyerBox(robot.Preset.BaseFrame);
    var targetBase = new MobilityModel.HolonomicSE3(1.0, 0, 0.5, 0, 0, 0);
    var wall = CollisionObject.Box("wall", new Frame(1.0, 0, 0.5), halfX: 0.4, halfY: 0.4, halfZ: 0.4);
    var scene = new CollisionScene(new[] { wall });

    var planner = new SamplingPlanner(robot.Preset, new SamplingPlannerOptions
    {
      PreferManaged = true,
      MaxIterations = 200
    });
    var result = planner.Plan(new PlanningRequest(
      robot,
      new JointState(Array.Empty<double>()),
      new JointState(Array.Empty<double>()),
      new PlanningOptions
      {
        Mobility = targetBase,
        CollisionScene = scene,
        CollisionChecker = checker
      }));

    Assert.False(result.Success);
    Assert.Contains(result.Errors, e =>
      e.Contains("collision", StringComparison.OrdinalIgnoreCase) ||
      e.Contains("Goal", StringComparison.OrdinalIgnoreCase));
  }

  [Fact]
  public void HolonomicSe3_RejectsNonBaseFrameChecker()
  {
    var robot = AerialSmokeRobot();
    var planner = new SamplingPlanner(robot.Preset, new SamplingPlannerOptions
    {
      PreferManaged = true,
      MaxIterations = 10
    });
    var result = planner.Plan(new PlanningRequest(
      robot,
      new JointState(Array.Empty<double>()),
      new JointState(Array.Empty<double>()),
      new PlanningOptions
      {
        Mobility = new MobilityModel.HolonomicSE3(0.5, 0, 0.5, 0, 0, 0),
        CollisionScene = new CollisionScene(new[]
        {
          CollisionObject.Box("box", new Frame(0.25, 0, 0.5), 0.05, 0.05, 0.05)
        }),
        CollisionChecker = new JointIgnoreCollisionChecker()
      }));

    Assert.False(result.Success);
    Assert.Contains(result.Errors, e => e.Contains(nameof(IBaseFrameCollisionChecker), StringComparison.Ordinal));
  }

  /// <summary>ICollisionChecker that is not <see cref="IBaseFrameCollisionChecker"/>.</summary>
  private sealed class JointIgnoreCollisionChecker : ICollisionChecker
  {
    public bool IsCollisionFree(JointState state, CollisionScene scene) => true;
  }

  private static RobotModel MobileSmokeRobot() =>
    new(new RobotPreset
    {
      Manufacturer = RobotManufacturer.Unknown,
      ModelName = "mobile_smoke",
      Family = "mobile",
      AxisCount = 1,
      JointLimits = new[] { JointLimit.Radians(-1.0, 1.0, maxVelocity: 1.0) }
    });

  private static RobotModel AerialSmokeRobot() =>
    new(new RobotPreset
    {
      Manufacturer = RobotManufacturer.Unknown,
      ModelName = "free_flyer_smoke",
      Family = Units.AerialFamily,
      AxisCount = 0,
      JointLimits = Array.Empty<JointLimit>(),
      BaseFrame = new BaseFrame(new Frame(0, 0, 0.5))
    });
}
