using Motus.Construction.Structures;
using Motus.Geometry;
using Motus.Presets;
using Xunit.Abstractions;

namespace Motus.Core.Tests;

/// <summary>Separate foundation and assembly free bodies. Ideal, massless payload interface.
/// The arm inertials are a demonstration fixture. There is no gripper or path certification.</summary>
public class SteelTransferStructuralReferenceTests(ITestOutputHelper output)
{
    const double Length = 0.6, Gravity = 9.81;
    const double Opening = 0.083; // command in tools/ViewerPlan, not a catalogue limit
    static readonly SectionProfile Profile = EuropeanSections.IPE100;
    static readonly FrameSection Section = Profile.WithMaterial(ElasticMaterial.StructuralSteel);

    static PreparedFrame Cantilever(FrameSection section, double roll) =>
        PreparedFrame.Prepare(new FrameModel(
            new[] { new FrameNode("root", 0, 0, 0), new FrameNode("tip", Length, 0, 0) },
            new[] { new FrameMember("bar", "root", "tip", section) { RollRad = roll } },
            new[] { new FrameSupport("root") }, (0, 0, -Gravity), 3));

    static void Check(double expected, double actual, double tolerance = 1e-7) =>
        Assert.InRange(Math.Abs(actual - expected), 0, tolerance);

    [Theory]
    [InlineData(false, 0.055, 0.100, true)]
    [InlineData(true, 0.100, 0.055, false)]
    public void RollChangesJawClearanceAndInstalledSag(bool quarterTurn, double width, double depth, bool fits)
    {
        // For this doubly symmetric I section the elastic modulus is I / extreme-fibre distance.
        var h = 2 * Profile.IyM4 / Profile.WyM3;
        var b = 2 * Profile.IzM4 / Profile.WzM3;
        var span = quarterTurn ? h : b;
        var height = quarterTurn ? b : h;
        Check(width, span, 1e-12);
        Check(depth, height, 1e-12);
        var envelope = CollisionObject.Box("steel envelope", Frame.Identity, Length / 2, span / 2, height / 2);
        var cache = new Dictionary<int, BvhNode>();
        foreach (var side in new[] { -1, 1 })
        {
            var finger = CollisionObject.Box("open jaw", new Frame(0, side * (Opening / 2 + 0.005), 0),
                0.01, 0.005, 0.06);
            Assert.Equal(fits, !CollisionGeometry.Intersects(envelope, finger, cache));
        }

        // Check the installed state independently even if the assumed top grasp is unavailable.
        var frame = Cantilever(Section, quarterTurn ? Math.PI / 2 : 0);
        var solution = frame.SelfWeight!;
        var w = Section.MassPerMetre * Gravity;
        var rigidity = quarterTurn ? Section.EIz : Section.EIy;
        var sag = w * Math.Pow(Length, 4) / (8 * rigidity);
        Check(w * Length, solution.Reactions["root"][2]);
        Check(-w * Length * Length / 2, solution.Reactions["root"][4]);
        Check(sag, -solution.Node("tip").Z, 1e-11);
        Check(sag, solution.MaxTranslationM, 1e-11);
        output.WriteLine($"Jaw margin {Opening - span:G6} m, installed peak {solution.MaxTranslationM:G9} m");
    }

    [Fact]
    public void ExternalPedestalCarriesArmAndOnlyTheHeldMass()
    {
        var path = Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "..", "..",
            "tools", "video", "deformation", "harness", "ur10e_mass.urdf"));
        var tree = UrdfRobotLoader.LoadTree(path);
        var fk = new TreeForwardKinematics(tree);
        var masses = LinkMass.FromTree(tree).ToList();
        Assert.Equal(7, masses.Count);
        masses.Add(new LinkMass("base_link", 0));
        masses.Add(new LinkMass("tool0", 0));
        var pedestal = Cantilever(new FrameSection(1e9, 1e6, 1e6, 1e6, 0), 0);
        var attachment = new RobotAttachment("bar", 0, Transforms.Identity());
        var assembly = Cantilever(Section, 0);
        var empty = assembly.Solve(Array.Empty<MemberWrench>(), includeSelfWeight: false);
        var payload = Length * Section.MassPerMetre;
        var weight = payload * Gravity;
        var bare = masses.Sum(m => m.MassKg) * Gravity;
        var loaded = masses.Append(new LinkMass("tool0", payload, 0, 0, 0.24)).ToArray();
        foreach (var pan in new[] { -0.5, 0, 0.5 })
        {
            var q = new[] { pan, -1.37730962976, 1.59854280480, -1.79202950184, -Math.PI / 2, pan };
            var carry = StructureMountedRobot.Evaluate(pedestal, fk, loaded, q, attachment);
            var release = StructureMountedRobot.Evaluate(pedestal, fk, masses, q, attachment);
            Assert.Equal(FrameStatus.Success, carry.Status);
            Assert.Equal(FrameStatus.Success, release.Status);
            var a = carry.Solution!.Reactions["root"];
            var b = release.Solution!.Reactions["root"];
            var tip = carry.LinkFrames![tree.IndexOfLink("tool0")];
            var x = tip[3] + 0.24 * tip[2];
            var y = tip[7] + 0.24 * tip[6];
            Check(bare + weight, a[2]);
            Check(bare, b[2]);
            Check(y * weight, a[3] - b[3]);
            Check(-x * weight, a[4] - b[4]);
            Check(0, a[5] - b[5]);
            Check(0, empty.Reactions["root"][2]);
            Check(a[2] + empty.Reactions["root"][2], b[2] + assembly.SelfWeight!.Reactions["root"][2]);
            output.WriteLine($"Pan {pan} rad, pedestal before/after {a[2]:G9}/{b[2]:G9} N, installed {weight:G9} N");
        }
    }
}
