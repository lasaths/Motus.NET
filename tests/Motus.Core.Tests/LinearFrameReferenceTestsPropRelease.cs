using Motus.Construction.Structures;

namespace Motus.Core.Tests;

public class LinearFrameReferenceTestsPropRelease
{
    [Fact]
    public void ParallelTieInstalledUnderLoadKeepsItsReferenceAfterRelease()
    {
        var section = new FrameSection(10000,1000,1000,800,1);
        var model = new FrameModel(
            new[] { new FrameNode("a",0,0,0), new FrameNode("b",1,0,0) },
            new[] { new FrameMember("one","a","b",section),
                new FrameMember("two","a","b",section with { MassPerMetre = 0 }) },
            new[] { new FrameSupport("a"), new FrameSupport("b",FrameDofs.None,
                new[] { 10000d,0,0,0,0,0 }) }, (10,0,0), 4);
        var staged = StagedFrame.Prepare(model,new[] { new AssemblyStage("one",new[] { "one" }),
            new AssemblyStage("two",new[] { "two" }) });
        var before = staged.StateAfter(1);
        Assert.Equal(0.00025,before.Node("b").X,10);
        Assert.Equal(-2.5,before.Reactions["b"][0],8);
        Assert.Equal(0,before.EndForces("two").EndB[0],8);
        var after = PreparedFrame.ReleaseProps(before,new HashSet<string> { "b" });
        Assert.Equal(0.000375,after.Node("b").X,10);
        Assert.Equal(1.25,after.EndForces("two").EndB[0],8);
        Assert.Equal(-1.25,after.EndForces("one").EndB[0],8);
        Assert.Equal(-10,after.Reactions["a"][0],8);
        Assert.DoesNotContain("b",after.Reactions.Keys);
        Assert.Throws<ArgumentException>(() => PreparedFrame.ReleaseProps(before,new HashSet<string> { "a" }));
    }
}
