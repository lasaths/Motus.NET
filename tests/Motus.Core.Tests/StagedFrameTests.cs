using Motus.Construction.Structures;
using Motus.Geometry;

namespace Motus.Core.Tests;

/// <summary>Progressive assembly: sequential self-weight, stress-free installation and per-stage robot queries.</summary>
public class StagedFrameTests
{
    const double L = 2.0, H = 1.0;
    static readonly FrameSection Beam = FrameSection.Tube(12e9, 12e9 / 2.6, 700, 0.03, 0.005);
    static readonly FrameSection Post = Beam with { MassPerMetre = 0 };

    // Stage 0: cantilever A–B along X. Stage 1: a massless post B–C down to the support C.
    static FrameModel Model() => new(
        new[] { new FrameNode("A", 0, 0, 0), new FrameNode("B", L, 0, 0), new FrameNode("C", L, 0, -H) },
        new[] { new FrameMember("AB", "A", "B", Beam), new FrameMember("BC", "B", "C", Post) },
        new[] { new FrameSupport("A"), new FrameSupport("C") }, (0, 0, -9.81), 4);

    static readonly AssemblyStage[] Stages = { new("beam", new[] { "AB" }), new("post", new[] { "BC" }) };

    [Fact]
    public void Accumulate_KeepsTheCantileverSag_AndThePostIsStressFree()
    {
        var staged = StagedFrame.Prepare(Model(), Stages);
        Assert.Equal(FrameStatus.Success, staged.Status);
        var q = Beam.MassPerMetre * 9.81;
        var sag = -q * Math.Pow(L, 4) / (8 * Beam.EIy);
        Assert.True(Math.Abs(staged.StateAfter(0).Node("B").Z - sag) < 1e-9 * Math.Abs(sag));
        // The post goes in after the sag and has no mass: the state does not change and the post carries nothing.
        Assert.True(Math.Abs(staged.StateAfter(1).Node("B").Z - sag) < 1e-9 * Math.Abs(sag));
        var ends = staged.StateAfter(1).EndForces("BC");
        Assert.True(ends.EndA.Concat(ends.EndB).All(v => Math.Abs(v) < 1e-9), "post must be stress-free");
        Assert.True(Math.Abs(staged.StateAfter(1).Reactions["C"][2]) < 1e-9);
        Assert.True(Math.Abs(staged.StateAfter(1).Reactions["A"][2] - q * L) < 1e-9 * q * L);
    }

    [Fact]
    public void StressFreeInstallation_KeepsEndpointsMountAndCollisionGeometryTogether()
    {
        var view = StagedFrame.Prepare(Model(), Stages).Stage(1);
        var tree = new KinematicTree("body", new[] { new KinematicLink("body") }, Array.Empty<KinematicJoint>(), 0, Array.Empty<int>());
        var robot = StructureMountedRobot.Evaluate(view, new TreeForwardKinematics(tree), new[] { new LinkMass("body", 3) },
            Array.Empty<double>(), new RobotAttachment("BC", 0, Transforms.Identity()));
        Assert.Equal(FrameStatus.Success, robot.Status);
        Assert.Equal(L + robot.Solution!.Node("B").X, robot.RobotBase![3], 12);
        Assert.Equal(robot.Solution.Node("B").Z, robot.RobotBase[11], 12);
        foreach (var s in new[] { view.SelfWeight!, robot.Solution })
        {
            var ab = view.EvaluateMember(s, "AB", 1);
            var bc = view.EvaluateMember(s, "BC", 0);
            Assert.Equal(ab.Displacement.Z, bc.Displacement.Z, 12);
            Assert.Equal(ab.Rotation.Y, bc.Rotation.Y, 12);
            var scene = StructureTrajectoryValidator.DeformedScene(view, s, new TrajectoryCheckOptions { MemberRadiusM = 0.03 });
            var cap = scene.Objects.Single(o => o.Name == "structure:BC:0");
            var p = view.EvaluateMember(s, "BC", 0.25).DeformedFrame;
            Assert.Equal((ab.DeformedFrame[11] + p[11]) / 2, cap.Pose.Z, 12);
        }
    }

    [Fact]
    public void Reconstruct_IsTheFinalStructureBuiltAtOnce()
    {
        var staged = StagedFrame.Prepare(Model(), Stages, StagingMode.Reconstruct);
        var once = PreparedFrame.Prepare(Model()).SelfWeight!;
        var b = staged.StateAfter(1).Node("B");
        Assert.True(Math.Abs(b.Z - once.Node("B").Z) < 1e-15);
        Assert.True(Math.Abs(b.Z) < 0.01 * Math.Abs(staged.StateAfter(0).Node("B").Z), "the post props the beam");
        Assert.True(Math.Abs(staged.StateAfter(1).Reactions["C"][2]) > 1, "the post carries load");
    }

    [Fact]
    public void StageView_AddsRobotLoads_ToTheLockedInState_WithTheStageFactor()
    {
        var staged = StagedFrame.Prepare(Model(), Stages);
        var view = staged.Stage(1);
        var loads = new[] { new MemberWrench("AB", 0.5, 0, 0, -80) };
        var full = PreparedFrame.Prepare(Model());
        var expected = staged.StateAfter(1).Node("B").Z + full.Solve(loads, includeSelfWeight: false).Node("B").Z;
        Assert.True(Math.Abs(view.Solve(loads).Node("B").Z - expected) < 1e-15);
        Assert.Equal(staged.StateAfter(1).Node("B").Z, view.SelfWeight!.Node("B").Z);
        Assert.True(Math.Abs(view.EvaluateMember(view.SelfWeight!, "AB", 0.3).Displacement.Z
            - staged.StateAfter(1).Frame.EvaluateMember(staged.StateAfter(1), "AB", 0.3).Displacement.Z) < 1e-15);

        // The robot query runs on the stage view without a change.
        var tree = new KinematicTree("body", new[] { new KinematicLink("body") }, Array.Empty<KinematicJoint>(), 0, Array.Empty<int>());
        var r = StructureMountedRobot.Evaluate(view, new TreeForwardKinematics(tree), new[] { new LinkMass("body", 3, 0, 0, 0) },
            Array.Empty<double>(), new RobotAttachment("AB", 0.5, Transforms.Identity()));
        Assert.Equal(FrameStatus.Success, r.Status);
        Assert.True(r.Solution!.Node("B").Z < staged.StateAfter(1).Node("B").Z);
    }

    [Fact]
    public void FirstStage_EqualsThePreparedSelfWeight_AndBadStagesThrow()
    {
        var one = StagedFrame.Prepare(Model(), new[] { new AssemblyStage("all", new[] { "AB", "BC" }) });
        Assert.Equal(PreparedFrame.Prepare(Model()).SelfWeight!.Node("B").Z, one.StateAfter(0).Node("B").Z);
        Assert.Throws<ArgumentException>(() => StagedFrame.Prepare(Model(), new[] { new AssemblyStage("x", new[] { "XY" }) }));
        Assert.Throws<ArgumentException>(() => StagedFrame.Prepare(Model(), new[] { new AssemblyStage("a", new[] { "AB" }), new AssemblyStage("b", new[] { "AB" }) }));
        var post = StagedFrame.Prepare(Model(), new[] { new AssemblyStage("post", new[] { "BC" }), new AssemblyStage("beam", new[] { "AB" }) });
        Assert.Equal(FrameStatus.Success, post.Status);
    }
}
