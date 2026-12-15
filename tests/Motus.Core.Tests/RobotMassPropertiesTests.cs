using System.Xml.Linq;
using Motus.Construction.Structures;
using Motus.Geometry;
using Motus.Presets;

namespace Motus.Core.Tests;

/// <summary>URDF inertial import and payload masses for the structure query (ADR 0003, item 1).</summary>
public class RobotMassPropertiesTests
{
    const string Urdf = """
        <robot name="arm">
          <link name="base"><inertial><origin xyz="0 0 0.05"/><mass value="2.0"/><inertia ixx="0.01" iyy="0.02" izz="0.03" ixy="0" ixz="0" iyz="0"/></inertial></link>
          <link name="upper"><inertial><origin xyz="0.15 0 0" rpy="0 0.1 0"/><mass value="1.5"/><inertia ixx="0.001" iyy="0.004" izz="0.004"/></inertial></link>
          <link name="fore"/>
          <joint name="j1" type="revolute"><parent link="base"/><child link="upper"/><origin xyz="0 0 0.1"/><axis xyz="0 1 0"/><limit lower="-3" upper="3" effort="1" velocity="1"/></joint>
          <joint name="j2" type="revolute"><parent link="upper"/><child link="fore"/><origin xyz="0.3 0 0"/><axis xyz="0 1 0"/><limit lower="-3" upper="3" effort="1" velocity="1"/></joint>
        </robot>
        """;

    [Fact]
    public void UrdfInertial_IsImported_AndMissingLinksAreNamed()
    {
        var tree = UrdfRobotLoader.LoadTree(XDocument.Parse(Urdf));
        var upper = tree.Links[tree.IndexOfLink("upper")].Inertial!;
        Assert.Equal(1.5, upper.MassKg);
        Assert.Equal(0.15, upper.ComX);
        Assert.Equal(0.1, upper.Pitch);
        Assert.Equal(0.004, upper.Izz);
        Assert.Null(tree.Links[tree.IndexOfLink("fore")].Inertial);

        var masses = LinkMass.FromTree(tree);
        Assert.Equal(new[] { "base", "upper" }, masses.Select(m => m.Link));
        var frame = PreparedFrame.Prepare(LinearFrameTests.Cantilever(2.0, new FrameSection(1e15, 1e15, 1e15, 1e15, 0)));
        var r = StructureMountedRobot.Evaluate(frame, new TreeForwardKinematics(tree), masses, new[] { 0.0, 0.0 },
            new RobotAttachment("AB", 0.5, Transforms.Identity()));
        Assert.Equal(3.5, r.TotalMassKg, 12);
        Assert.Contains(r.Diagnostics, x => x.Contains("incomplete physical data") && x.Contains("fore") && !x.Contains("upper"));
        // COM: base 2 kg at (1, 0, 0.05), upper 1.5 kg at (1.15, 0, 0.1).
        Assert.Equal((2 * 1.0 + 1.5 * 1.15) / 3.5, r.CentreOfMass.X, 9);
        Assert.Equal((2 * 0.05 + 1.5 * 0.1) / 3.5, r.CentreOfMass.Z, 9);
    }

    [Fact]
    public void Payload_IsAnExtraMassOnItsLink_AndAddsForceAndMoment()
    {
        var tree = UrdfRobotLoader.LoadTree(XDocument.Parse(Urdf));
        var frame = PreparedFrame.Prepare(LinearFrameTests.Cantilever(2.0, new FrameSection(1e15, 1e15, 1e15, 1e15, 0)));
        var at = new RobotAttachment("AB", 0.5, Transforms.Identity());
        var fk = new TreeForwardKinematics(tree);
        var bare = StructureMountedRobot.Evaluate(frame, fk, LinkMass.FromTree(tree), new[] { 0.0, 0.0 }, at);
        // Carried member: 0.8 kg, centre 0.1 m beyond the fore link origin.
        var withPayload = LinkMass.FromTree(tree).Append(new LinkMass("fore", 0.8, 0.1, 0, 0)).ToList();
        var loaded = StructureMountedRobot.Evaluate(frame, fk, withPayload, new[] { 0.0, 0.0 }, at);
        Assert.Equal(bare.TotalMassKg + 0.8, loaded.TotalMassKg, 12);
        Assert.Equal(bare.Force.Z - 0.8 * 9.81, loaded.Force.Z, 9);
        // Payload at x = 1 + 0.3 + 0.1 relative to the attachment at x = 1: extra My = 0.4 · 0.8 · 9.81.
        Assert.Equal(bare.Moment.Y + 0.4 * 0.8 * 9.81, loaded.Moment.Y, 9);
        Assert.DoesNotContain(loaded.Diagnostics, x => x.Contains("fore"));
    }

    [Fact]
    public void NegativeUrdfMass_StopsTheLoad_AndMissingMassIsNoData()
    {
        Assert.Throws<InvalidDataException>(() => UrdfRobotLoader.LoadTree(XDocument.Parse(Urdf.Replace("value=\"2.0\"", "value=\"-2\""))));
        Assert.Throws<InvalidDataException>(() => UrdfRobotLoader.LoadTree(XDocument.Parse(Urdf.Replace("value=\"2.0\"", "value=\"abc\""))));
        var tree = UrdfRobotLoader.LoadTree(XDocument.Parse(Urdf.Replace("<mass value=\"2.0\"/>", "")));
        Assert.Null(tree.Links[tree.IndexOfLink("base")].Inertial);
    }
}
