using Motus.Geometry;
using Motus.Presets;

namespace Motus.Core.Tests;

public class NumericalIkConvergenceTests
{
    private static RobotPreset Load(string file) =>
        PresetLoader.LoadFromFile(Path.GetFullPath(Path.Combine(AppContext.BaseDirectory,
            "..", "..", "..", "..", "..", "resources", "robots", file + ".json")));

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void OutsideLimitSeed_CannotReportSuccessForTheUnclampedPose(bool near)
    {
        var preset = Load("KUKA/KR_10_R1100");
        var q = new[] { 0.1, -0.5, 0.9, 0.4, -0.7, preset.JointLimits[^1].MaxRadians + 0.25 };
        CheckVerdict(preset, q, q, near, NumericalIkOptions.Default);
    }

    [Theory]
    [InlineData(0.0, true)]
    [InlineData(0.0, false)]
    [InlineData(0.01, true)]
    [InlineData(0.01, false)]
    public void WristHalfTurn_CannotReportSuccessOnOppositeOrientation(double offset, bool near)
    {
        var preset = Load("UR/UR10e");
        var q = new[] { 1.335, -3.612, -0.942, 1.727, -3.22, -0.549 };
        var seed = (double[])q.Clone();
        seed[^1] += Math.PI - offset;
        // Exact pi exercises immediate convergence; pi - 0.01 is outside initial
        // tolerance but historically gets accepted by the relaxed final check.
        CheckVerdict(preset, q, seed, near, new NumericalIkOptions { MaxIterations = 1 });
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void NearbySeed_StillReturnsVerifiedPose(bool wristSingular)
    {
        var preset = Load("UR/UR10e");
        var q = new[] { 1.335, -3.612, -0.942, 1.727, wristSingular ? 0.0 : -3.22, -0.549 };
        var seed = (double[])q.Clone();
        seed[^1] += 0.12;
        CheckVerdict(preset, q, seed, near: true, NumericalIkOptions.Default, requireSuccess: true);
    }

    [Fact]
    public void Near_WrongAxisCountAndNonFiniteSeed_ReturnInvalidInput()
    {
        var preset = Load("UR/UR10e");
        var ik = new NumericalInverseKinematics(preset);
        var target = new CartesianPose(new Frame(0, 0, 0));
        Assert.False(ik.TrySolveNear(target, new JointState([1.0]), out _));
        Assert.Equal(NumericalIkFailureReasons.InvalidInput, ik.LastFailureReason);
        Assert.False(ik.TrySolveNear(target, new JointState([0, 0, 0, 0, 0, double.NaN]), out _));
        Assert.Equal(NumericalIkFailureReasons.InvalidInput, ik.LastFailureReason);
    }

    private static void CheckVerdict(RobotPreset preset, double[] targetJoints, double[] seed, bool near,
        NumericalIkOptions options, bool requireSuccess = false)
    {
        var fk = KinematicsResolver.CreateFkSolver(preset);
        double[] Tcp(double[] q) => fk.ComputeTcpTransform(q, preset.BaseFrame.Frame, preset.ToolFrame.Frame);
        var targetFrame = Transforms.ToFrame(Tcp(targetJoints));
        var target = new CartesianPose(targetFrame);
        var ik = new NumericalInverseKinematics(fk, preset, options);
        var initial = new JointState(seed);
        var success = near ? ik.TrySolveNear(target, initial, out var solution)
                           : ik.TrySolve(target, initial, out solution);
        if (!success)
        {
            Assert.False(requireSuccess, $"Expected a verified nearby solution, got {ik.LastFailureReason}");
            Assert.Equal(NumericalIkFailureReasons.NoConvergence, ik.LastFailureReason);
            return;
        }

        for (var i = 0; i < solution.AxisCount; i++)
            Assert.InRange(solution.Positions[i], preset.JointLimits[i].MinRadians, preset.JointLimits[i].MaxRadians);
        var actual = Transforms.ToFrame(Tcp(solution.Positions));
        var dx = actual.X - targetFrame.X;
        var dy = actual.Y - targetFrame.Y;
        var dz = actual.Z - targetFrame.Z;
        var w = actual.Qw * targetFrame.Qw + actual.Qx * targetFrame.Qx
              + actual.Qy * targetFrame.Qy + actual.Qz * targetFrame.Qz;
        var angle = 2 * Math.Acos(Math.Min(1, Math.Abs(w)));
        var distance = Math.Sqrt(dx * dx + dy * dy + dz * dz);
        Assert.True(distance < options.FinalPositionToleranceMeters && angle < options.FinalOmegaToleranceRadians,
            $"Solver reported success at {distance:G6} m, {angle:G6} rad error.");
    }
}
