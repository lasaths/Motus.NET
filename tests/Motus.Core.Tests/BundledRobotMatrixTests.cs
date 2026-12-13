using System.Text.Json;
using Motus.Core;
using Motus.Geometry;
using Motus.Presets;

namespace Motus.Core.Tests;

/// <summary>Offline smoke for every bundled preset, not manufacturer calibration or collision coverage.</summary>
public sealed class BundledRobotMatrixTests
{
    private static string ResourcesRoot =>
        Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "..", "..", "resources", "robots"));

    public static IEnumerable<object[]> Models() =>
        PresetLoader.ListAvailableModels(ResourcesRoot).Select(name => new object[] { name });

    [Fact]
    public void BundledPresetCatalogIsPresent()
    {
        Assert.Contains("UR5e", PresetLoader.ListAvailableModels(ResourcesRoot));
        Assert.Contains("LBR iiwa 7 R800", PresetLoader.ListAvailableModels(ResourcesRoot));
    }

    [Theory]
    [MemberData(nameof(Models))]
    public void BundledPreset_LoadFkJointPlanPreviewAndJsonExport(string modelName)
    {
        var robot = PresetLoader.LoadRobotModelByName(modelName, ResourcesRoot);
        var preset = robot.Preset;
        Assert.Equal(modelName, preset.ModelName);
        Assert.True(preset.AxisCount > 0);
        Assert.All(preset.JointLimits, limit =>
        {
            Assert.Equal(JointCoordinateUnit.Radians, limit.Unit);
            Assert.True(limit.Max > limit.Min);
        });

        var q = preset.JointLimits.Select(l => (l.Min + l.Max) * 0.5).ToArray();
        var end = q.Zip(preset.JointLimits,
            (v, l) => v + Math.Min(.1, (l.Max - l.Min) * .1)).ToArray();
        var startJoint = new JointState(q);
        var goalJoint = new JointState(end);

        var fk = KinematicsResolver.CreateFkSolver(preset);
        var start = fk.ComputeTcp(startJoint, preset.BaseFrame, preset.ToolFrame).Tcp;
        var goal = fk.ComputeTcp(goalJoint, preset.BaseFrame, preset.ToolFrame).Tcp;
        Assert.All(new[] { start, goal }, f =>
        {
            Assert.All(new[] { f.X, f.Y, f.Z, f.Qw, f.Qx, f.Qy, f.Qz }, v => Assert.True(double.IsFinite(v)));
            Assert.Equal(1.0, f.Qw * f.Qw + f.Qx * f.Qx + f.Qy * f.Qy + f.Qz * f.Qz, precision: 9);
        });
        Assert.NotEqual(start, goal);

        // Deliberately no scene: this verifies joint-coordinate planning and limits, not the collision mesh.
        var result = new JointLinearPlanner().Plan(new PlanningRequest(robot, startJoint, goalJoint));
        Assert.True(result.Success, string.Join("; ", result.Errors));
        var trajectory = Assert.IsType<Trajectory>(result.Trajectory);
        Assert.True(trajectory.DurationSeconds > 0);
        Assert.Equal(q, trajectory.Points[0].JointState.Positions);
        Assert.Equal(end, trajectory.Points[^1].JointState.Positions);
        var validity = new TrajectoryValidator().Validate(trajectory);
        Assert.True(validity.IsValid, string.Join("; ", validity.Errors));
        var displayed = TrajectorySampler.AtTime(trajectory, trajectory.DurationSeconds / 2, out _);
        for (var i = 0; i < q.Length; i++)
            Assert.InRange(displayed.Positions[i], q[i], end[i]);

        using var export = JsonDocument.Parse(TrajectoryExport.ToJson(trajectory));
        Assert.Contains("\"jointsRadians\"", export.RootElement.GetRawText(), StringComparison.Ordinal);
    }
}
