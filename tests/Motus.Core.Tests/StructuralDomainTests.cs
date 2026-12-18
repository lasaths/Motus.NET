using Motus.Construction.Structures;
using Motus.Geometry;
using System.Xml.Linq;

namespace Motus.Core.Tests;

public class StructuralDomainTests
{
    static FrameModel Beam() => new(new[] { new FrameNode("A",0,0,0), new FrameNode("B",2,0,0) },
        new[] { new FrameMember("AB","A","B",EuropeanSections.IPE100.WithMaterial(ElasticMaterial.StructuralSteel)) },
        new[] { new FrameSupport("A") }, (0,-9.81,0));

    [Fact]
    public void CatalogueUsesSiAndFiniteValues()
    {
        foreach (var profile in EuropeanSections.All)
        {
            var s = profile.WithMaterial(ElasticMaterial.StructuralSteel);
            Assert.InRange(Math.Abs(s.MassPerMetre - profile.CatalogueSteelKgM!.Value), 0, .1);
            Assert.Equal(Evidence.Manufacturer, profile.Source.Evidence);
            Assert.True(s.EIy > s.EIz);
            Assert.False(s.Circular);
        }
        Assert.Equal(1.16e-8, EuropeanSections.IPE100.JM4, 14);
        Assert.Equal(3.5e-10, EuropeanSections.IPE100.WarpingM6!.Value, 14);
        Assert.Throws<ArgumentOutOfRangeException>(() => SectionProfile.Tube(.01, .02));
        var invalid = EuropeanSections.IPE100 with { IyM4 = double.NaN };
        Assert.Throws<ArgumentOutOfRangeException>(() => invalid.WithMaterial(ElasticMaterial.StructuralSteel));
        var model = Beam();
        Assert.Throws<ArgumentOutOfRangeException>(() => PreparedFrame.Prepare(model with
            { Members = new[] { model.Members[0] with { RollRad = double.NaN } } }));
    }

    [Fact]
    public void ChordDeviationSeparatesTipTravelFromCurvature()
    {
        var f = PreparedFrame.Prepare(Beam());
        var s = f.SelfWeight!;
        var check = FrameVerification.MemberDeflection(s, "AB", 300);
        Assert.True(check.Demand > 0 && check.Demand < s.MaxTranslationM);
        Assert.Equal(CheckStatus.Passed, check.Status);
        Assert.Equal(CheckStatus.Failed, FrameVerification.MemberDeflection(s, "AB", 1e7).Status);
        Assert.Equal(CheckStatus.Unsupported, Assert.Single(FrameVerification.Evaluate(s,
            new DesignCriteria(RequireEurocodeResistance: true))).Status);
        Assert.Equal(CheckStatus.Unsupported, Assert.Single(FrameVerification.Evaluate(s,
            new DesignCriteria(MaxShearPa: 1e6))).Status);
        Assert.Equal(CheckStatus.InsufficientData, Assert.Single(FrameVerification.Evaluate(s, new())).Status);
        Assert.False(StructureMountedRobot.CheckLimits(s, new CouplingOptions { SpanDivisor = 1e7 }, new()));
    }

    [Fact]
    public void ParallelCasesAndSparseBucklingAgreeWithDense()
    {
        var model = Beam();
        var dense = PreparedFrame.Prepare(model);
        var sparse = PreparedFrame.Prepare(model with { Storage = MatrixStorage.Sparse });
        var cases = Enumerable.Range(1,4).Select(i => (IReadOnlyList<MemberWrench>)new[]
            { new MemberWrench("AB",1,-100*i,-50*i,40) }).ToArray();
        var parallel = sparse.SolveCases(cases, 2);
        for (var i = 0; i < cases.Length; i++)
        {
            var expected = dense.Solve(cases[i]);
            Assert.Equal(expected.Node("B").Y, parallel[i].Node("B").Y, 9);
            Assert.Equal(expected.Node("B").Z, parallel[i].Node("B").Z, 9);
            var factor = sparse.LinearBuckling(parallel[i]);
            Assert.True(factor.Converged);
            Assert.Equal(dense.LinearBuckling(expected).LoadFactor, factor.LoadFactor, 5);
        }
        Assert.Equal(FrameStatus.Mechanism, PreparedFrame.Prepare(model with
            { Storage = MatrixStorage.Sparse, Supports = Array.Empty<FrameSupport>() }).Status);
    }

    [Fact]
    public void SectionSearchChecksRobotAndRestoresStableInputOrdering()
    {
        var model = Beam() with { Storage = MatrixStorage.Sparse };
        var stages = new[] { new AssemblyStage("beam", new[] { "AB" }) };
        SectionCandidate Choice(string id, SectionProfile profile, double angle) =>
            new(id, new[] { new SectionChoice("AB", ElasticMaterial.StructuralSteel, profile, angle) });
        var designs = new[] { Choice("weak",EuropeanSections.IPE100,0),
            Choice("heavy",EuropeanSections.HEA100,Math.PI/2), Choice("strong",EuropeanSections.IPE100,Math.PI/2) };
        var tree = new KinematicTree("body", new[] { new KinematicLink("body") }, Array.Empty<KinematicJoint>(), 0, Array.Empty<int>());
        var robot = new StageRobotPose(0,"robot",tree,new[] { new LinkMass("body",10) },
            Array.Empty<double>(), new RobotAttachment("AB",1,Transforms.Identity()));
        SectionStudy Study(int workers, double limit) => SectionSearch.Run(model, stages, designs, Array.Empty<StageLoad>(),
            new DesignCriteria(MaxTranslationM: limit), workers, robots: new[] { robot });
        var study = Study(2,.005);
        Assert.Equal("strong", study.Best!.Id);
        Assert.Equal(Study(1,.005).Best!.Id, study.Best.Id);
        Assert.Contains(study.Results[0].Checks, x => x.Name == "robot" && x.Check.Status == CheckStatus.Failed);
        Assert.Equal(designs.Select(d => d.Id), study.Results.Select(r => r.Id));
        Assert.Null(Study(1,1e-8).Best);
    }

    [Fact]
    public void SvgIsEscapedAndDisplayScaleDoesNotChangeTheSolution()
    {
        var model = Beam();
        var f = PreparedFrame.Prepare(model with { Members = new[] { model.Members[0] with { Id = "<beam&>" } } });
        var s = f.SelfWeight!;
        var peak = s.MaxTranslationM;
        var svg = XDocument.Parse(FrameSvg.Render(s, 100));
        Assert.Equal("svg", svg.Root!.Name.LocalName);
        Assert.Contains("<beam&>", svg.Root.Value);
        Assert.Equal(peak, s.MaxTranslationM);
    }
}
