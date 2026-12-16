using Motus.Construction.Structures;
using Motus.Core;
using Motus.Geometry;

namespace Motus.Core.Tests;

/// <summary>Sampled path validation on the deformed structure: limits, utilisation, TCP drift, reach and collision hooks.</summary>
public class StructureTrajectoryValidatorTests
{
    const double E = 12e9;
    static readonly FrameSection Tube = FrameSection.Tube(E, E / 2.6, 700, 0.03, 0.005);
    static readonly FrameSection Stiff = new(1e14, 1e13, 1e13, 1e13, 0);

    static TreeForwardKinematics Arm()
    {
        var links = new[] { new KinematicLink("base"), new KinematicLink("upper"), new KinematicLink("fore") };
        var joints = new[]
        {
            new KinematicJoint("j1", KinematicJointType.Revolute, 0, 1, 0, 0, 0.1, 0, 0, 0, 0, 1, 0, -3, 3, null, 0, null),
            new KinematicJoint("j2", KinematicJointType.Revolute, 1, 2, 0.3, 0, 0, 0, 0, 0, 0, 1, 0, -3, 3, null, 1, null),
        };
        return new TreeForwardKinematics(new KinematicTree("arm", links, joints, 0, new[] { 0, 1 }));
    }

    static readonly LinkMass[] Masses = { new("base", 2.0, 0, 0, 0.05), new("upper", 1.5, 0.15, 0, 0), new("fore", 1.0, 0.15, 0, 0) };
    static readonly RobotAttachment At = new("AB", 0.6, Transforms.Identity());
    static readonly IReadOnlyList<double>[] Path = { new[] { -1.5, 0.0 }, new[] { -0.8, 1.2 }, new[] { 0.0, 0.0 }, new[] { 0.3, -0.6 }, new[] { 1.5, 0.0 } };

    [Fact]
    public void MissingLoadDataNeedsExplicitConsentAndRemainsVisible()
    {
        var frame = PreparedFrame.Prepare(LinearFrameTests.Cantilever(2, Tube));
        var strict = StructureTrajectoryValidator.Validate(frame, Arm(), [], Path, At);
        Assert.False(strict.AllValid);
        Assert.Equal(0, strict.TotalMassKg);
        Assert.Contains(strict.Warnings, w => w.Contains("fore"));
        var partial = StructureTrajectoryValidator.Validate(frame, Arm(), Masses[..2], Path, At,
            new TrajectoryCheckOptions { AllowMissingMasses = true });
        Assert.True(partial.AllValid);
        Assert.Equal(3.5, partial.TotalMassKg);
        Assert.All(partial.Samples, s => Assert.Contains(s.Warnings, w => w.Contains("fore")));
    }

    [Fact]
    public void RejectsDegenerateMountAndNonFiniteThresholds()
    {
        var f = PreparedFrame.Prepare(LinearFrameTests.Cantilever(2, Tube));
        Assert.Throws<ArgumentException>(() =>
            StructureTrajectoryValidator.Validate(f, Arm(), Masses, Path, new RobotAttachment("AB", .5, new double[16])));
        Assert.Throws<ArgumentOutOfRangeException>(() =>
            StructureTrajectoryValidator.Validate(f, Arm(), Masses, Path, At,
                new TrajectoryCheckOptions { MaxTcpDriftM = double.NaN }));
        Assert.Throws<ArgumentOutOfRangeException>(() =>
            StructureTrajectoryValidator.Validate(f, Arm(), Masses, Path, At,
                new TrajectoryCheckOptions { Coupling = new CouplingOptions { MaxTranslationM = double.PositiveInfinity } }));
    }

    [Fact]
    public void EachSample_MatchesTheSingleQuery_AndReportsTcpDrift()
    {
        var f = PreparedFrame.Prepare(LinearFrameTests.Cantilever(2.0, Tube));
        var fk = Arm();
        var report = StructureTrajectoryValidator.Validate(f, fk, Masses, Path, At);
        Assert.True(report.AllValid);
        Assert.Equal(-1, report.FirstFailure);
        Assert.Equal(Path.Length, report.Samples.Count);
        Assert.Contains("sampled", report.Note);
        for (var i = 0; i < Path.Length; i++)
        {
            var r = StructureMountedRobot.Evaluate(f, fk, Masses, Path[i], At);
            var s = report.Samples[i];
            Assert.Equal(r.Solution!.MaxTranslationM, s.MaxTranslationM);
            Assert.Equal(r.Force, s.AttachmentLoads[0].Force);
            Assert.True(double.IsNaN(s.Utilisation), "no limits set");
            // Drift of the TCP: deformed pose against the same joint values on the undeformed attachment.
            var mats = new double[3][];
            for (var k = 0; k < 3; k++) mats[k] = new double[16];
            fk.ComputeLinkTransformsInto(Path[i], mats);
            var rigid = Transforms.Multiply(r.Attachment!.ReferenceFrame, mats[2]);
            var def = r.LinkFrames![2];
            var drift = Math.Sqrt(Math.Pow(def[3] - rigid[3], 2) + Math.Pow(def[7] - rigid[7], 2) + Math.Pow(def[11] - rigid[11], 2));
            Assert.Equal(drift, s.TcpDriftM, 12);
            Assert.True(s.TcpDriftM > 1e-4, "the flexible tube moves the TCP");
            Assert.True(s.TcpDriftRad > 0);
        }
        Assert.Equal(report.Samples.Max(s => s.MaxTranslationM), report.PeakTranslationM);

        var stiff = StructureTrajectoryValidator.Validate(PreparedFrame.Prepare(LinearFrameTests.Cantilever(2.0, Stiff)), fk, Masses, Path, At);
        Assert.All(stiff.Samples, s => Assert.True(s.TcpDriftM < 1e-8 && s.TcpDriftRad < 1e-8));
    }

    [Fact]
    public void Limits_Utilisation_AndReach_MarkTheFailingSamples()
    {
        var f = PreparedFrame.Prepare(LinearFrameTests.Cantilever(2.0, Tube));
        var fk = Arm();
        var free = StructureTrajectoryValidator.Validate(f, fk, Masses, Path, At);
        var limit = free.Samples.Select(s => s.MaxTranslationM).OrderBy(v => v).ElementAt(2);
        var seen = new List<int>();
        var o = new TrajectoryCheckOptions
        {
            Coupling = new CouplingOptions { MaxTranslationM = limit, MaxStressPa = 1e9 },
            MaxTcpDriftM = 1,
            Reach = c => { seen.Add(c.Index); Assert.Equal(16, c.RobotBase.Length); return c.Index != 4; },
        };
        var report = StructureTrajectoryValidator.Validate(f, fk, Masses, Path, At, o);
        Assert.False(report.AllValid);
        Assert.Equal(Enumerable.Range(0, Path.Length), seen);
        for (var i = 0; i < Path.Length; i++)
        {
            var s = report.Samples[i];
            var over = s.MaxTranslationM > limit;
            Assert.Equal(!over && i != 4, s.Valid);
            Assert.Equal(Math.Max(s.MaxTranslationM / limit, s.MaxStressPa / 1e9), s.Utilisation, 12);
            Assert.Equal(over, s.Failures.Any(m => m.Contains("translation")));
            Assert.Equal(i != 4, s.ReachOk);
        }
        Assert.Equal(report.Samples.First(s => !s.Valid).Index, report.FirstFailure);
        Assert.True(report.PeakUtilisation > 1);
    }

    sealed class RecordingChecker : IBaseFrameCollisionChecker
    {
        public readonly List<(CollisionScene Scene, BaseFrame Base)> Calls = new();
        public bool Answer = true;
        public bool IsCollisionFree(JointState state, CollisionScene scene) => throw new InvalidOperationException("base frame expected");
        public bool IsCollisionFree(JointState state, CollisionScene scene, BaseFrame baseFrame) { Calls.Add((scene, baseFrame)); return Answer; }
    }

    [Fact]
    public void Collision_UsesTheDeformedBase_AndTheDeformedMembers()
    {
        var model = LinearFrameTests.Cantilever(2.0, Tube);
        var f = PreparedFrame.Prepare(model);
        var fk = Arm();
        var checker = new RecordingChecker();
        var wall = CollisionObject.Sphere("wall", new Frame(5, 0, 0), 0.1);
        var o = new TrajectoryCheckOptions { Collision = checker, MemberRadiusM = 0.03, CapsulesPerMember = 5, StaticScene = new CollisionScene(new[] { wall }) };
        var report = StructureTrajectoryValidator.Validate(f, fk, Masses, Path.Take(2).ToList(), At, o);
        Assert.True(report.AllValid);
        Assert.Equal(2, checker.Calls.Count);
        var r = StructureMountedRobot.Evaluate(f, fk, Masses, Path[1], At);
        var (scene, b) = checker.Calls[1];
        Assert.Equal(r.RobotBase![3], b.Frame.X, 12);
        Assert.Equal(r.RobotBase[11], b.Frame.Z, 12);
        Assert.Equal(6, scene.Objects.Count);
        Assert.Contains(scene.Objects, x => x.Name == "wall");
        // Capsule 4 spans t = 0.8..1.0 of the deformed member: centre and axis follow the deformed centreline.
        var cap = scene.Objects.Single(x => x.Name == "structure:AB:4");
        var p0 = f.EvaluateMember(r.Solution!, "AB", 0.8).DeformedFrame;
        var p1 = f.EvaluateMember(r.Solution!, "AB", 1.0).DeformedFrame;
        Assert.Equal((p0[11] + p1[11]) / 2, cap.Pose.Z, 12);
        Assert.True(cap.ExtentX >= 0.03); // includes the chord deviation bound
        var axis = Transforms.TransformPoint(Transforms.FromFrame(new Frame(0, 0, 0, cap.Pose.Qw, cap.Pose.Qx, cap.Pose.Qy, cap.Pose.Qz)), 0, 0, 1);
        double dx = p1[3] - p0[3], dz = p1[11] - p0[11], len = Math.Sqrt(dx * dx + dz * dz);
        Assert.Equal(dx / len, axis[0], 9);
        Assert.Equal(dz / len, axis[2], 9);
        Assert.Equal(len / 2, cap.ExtentY, 9);
        Assert.True(p1[11] < -1e-4, "the member sags under the robot");

        checker.Answer = false;
        var excluded = StructureTrajectoryValidator.Validate(f, fk, Masses, Path.Take(1).ToList(), At,
            o with { MembersExcludedFromCollision = new HashSet<string> { "AB" } });
        Assert.False(excluded.AllValid);
        Assert.Contains("collision", excluded.Samples[0].Failures[0]);
        Assert.Single(checker.Calls[^1].Scene.Objects);
    }

    [Theory]
    [InlineData(0, 0)]
    [InlineData(3e-7, 4e-7)]
    [InlineData(-3e-7, -4e-7)]
    [InlineData(0, 1e-10)]
    public void DeformedCapsule_SpansDownwardChord(double x, double y)
    {
        var model = LinearFrameTests.Cantilever(2, Stiff, ne: 1) with
        {
            Nodes = [new FrameNode("A", 0, 0, 0), new FrameNode("B", x, y, -2)],
        };
        var frame = PreparedFrame.Prepare(model);
        // Zero density means this single chord remains straight under self-weight.
        var capsule = Assert.Single(StructureTrajectoryValidator.DeformedScene(frame, frame.SelfWeight!,
            new TrajectoryCheckOptions { MemberRadiusM = 1e-12, CapsulesPerMember = 1 }).Objects);
        var tip = Transforms.TransformPoint(Transforms.FromFrame(capsule.Pose), 0, 0, capsule.ExtentY);
        Assert.Equal(x, tip[0], 13);
        Assert.Equal(y, tip[1], 13);
        Assert.Equal(-2, tip[2], 13);
    }

    [Fact]
    public void Grips_And_StageViews_Use_TheSameValidator()
    {
        // A rigid grip and a pin on the beam, both on the base link (two pins alone would let the body spin about the beam).
        var f = PreparedFrame.Prepare(LinearFrameTests.Cantilever(2.0, Tube, ne: 8));
        var fk = Arm();
        var g0 = f.EvaluateMember(f.SelfWeight!, "AB", 0.5).ReferenceFrame;
        var g1 = f.EvaluateMember(f.SelfWeight!, "AB", 0.8).ReferenceFrame;
        var inv0 = Transforms.Inverse(g0);
        var grips = new[]
        {
            new RobotGrip("AB", 0.5, "base", Transforms.Identity(), GripStiffness.Rigid),
            new RobotGrip("AB", 0.8, "base", Transforms.Multiply(inv0, g1), GripStiffness.Pin),
        };
        var report = StructureTrajectoryValidator.Validate(f, fk, Masses, Path, grips);
        Assert.True(report.AllValid, string.Join("; ", report.Samples.SelectMany(s => s.Failures)));
        foreach (var s in report.Samples)
        {
            Assert.Equal(2, s.AttachmentLoads.Count);
            Assert.Equal(-4.5 * 9.81, s.AttachmentLoads.Sum(l => l.Force.Z), 9);
            Assert.True(s.TcpDriftM > 0);
        }

        var model = LinearFrameTests.Cantilever(2.0, Tube);
        var staged = StagedFrame.Prepare(model, new[] { new AssemblyStage("all", model.Members.Select(m => m.Id).ToList()) });
        var a = StructureTrajectoryValidator.Validate(staged.Stage(0), fk, Masses, Path, At);
        var b = StructureTrajectoryValidator.Validate(PreparedFrame.Prepare(model), fk, Masses, Path, At);
        for (var i = 0; i < Path.Length; i++) Assert.Equal(b.Samples[i].MaxTranslationM, a.Samples[i].MaxTranslationM, 15);
    }
}
