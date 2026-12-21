using Motus.Construction;
using BuildSearch = Motus.Construction.BambooBuildSearch;
using Key = Motus.Construction.BambooIcdMotion.MotionKey;

namespace Motus.Core.Tests;

public class BambooOptimisationTests
{
    [Fact]
    public void ConcurrentMotionUsesSlowestAxisAndChargesBothJaws()
    {
        var objective = new BuildSearch.Objective { JointDegPerSecond = 90, JawMmPerSecond = 10,
            IdleWatts = 2, EquivalentTorqueNm = 3, JawForceN = 20, SwapSeconds = .5 };
        var a = new Key { Q = new double[5], Base = "L", GL = 10, GR = 30 };
        var b = new Key { Q = new double[] { 90, -90, 0, 0, 0 }, Base = "R", GL = 30, GR = 20 };
        var cost = objective.Segment(a, b);
        Assert.Equal(2.5, cost.Seconds, 10);
        Assert.Equal(5 + 3 * Math.PI + .6, cost.Joules, 10);
    }

    [Fact]
    public void PrefixCostBoundsExtensionsAndWeightsChangeThePreferredPlan()
    {
        var fast = new BuildSearch.Cost(10, .9, .004, 100);
        var stiff = new BuildSearch.Cost(20, .2, .001, 150);
        var combined = fast.Add(stiff);
        Assert.Equal(new BuildSearch.Cost(30, .9, .004, 250), combined);
        var speed = new BuildSearch.Objective { UtilisationWeight = 0, EnergyWeight = 0, DeflectionWeight = 0 };
        var balanced = new BuildSearch.Objective();
        Assert.True(speed.Score(fast, .005) < speed.Score(stiff, .005));
        Assert.True(balanced.Score(fast, .005) > balanced.Score(stiff, .005));
        Assert.True(balanced.Score(combined, .005) >= balanced.Score(fast, .005));
        Assert.Equal(1, balanced.Score(new BuildSearch.Cost(120, 1, .005, 1200), .005), 10);
    }

    [Fact]
    public void InvalidCostsCannotInvalidateTheLowerBound()
    {
        Assert.Throws<ArgumentOutOfRangeException>(() => new BuildSearch.Objective { IdleWatts = -1 }.Validate());
        Assert.Throws<ArgumentOutOfRangeException>(() => new BuildSearch.Objective { ReferenceSeconds = double.NaN }.Validate());
        Assert.Throws<ArgumentOutOfRangeException>(() => new BuildSearch.Objective { EnergyWeight = 0, UtilisationWeight = 0,
            TimeWeight = 0, DeflectionWeight = 0 }.Validate());
        Assert.Throws<ArgumentException>(() => new BuildSearch.Options { Optimisation = new() }.Validate());
    }
}

public partial class BambooTrussTests
{
    [Fact]
    public void OptimisationRestoresTheWinningWarrenMotionAfterBacktracking()
    {
        BambooTrussMotion.UseCell(Cell);
        var objective = new BuildSearch.Objective { MaxPlans = 2 };
        var r = BuildSearch.Run(Cell, new BuildSearch.Options { Stability = new() { RobotMassKg = 1 }, Optimisation = objective,
            MaxConfirmations = 20, MaxRejected = 12 }, _out.WriteLine);
        Assert.True(r.Complete, string.Join("\n", r.Log));
        var report = Assert.IsType<BuildSearch.OptimisationReport>(r.Optimisation);
        Assert.InRange(report.Evaluated.Count, 1, 2);
        Assert.Equal(report.Evaluated.Min(x => x.Score), report.Best.Score);
        var build = Assert.IsType<BambooTrussMotion.TrussBuild>(r.VerifiedBuild);
        Assert.Equal(report.Best.Order.Select(x => x.MemberId), build.Built);
        var cost = new BuildSearch.Cost();
        for (var i = 1; i < build.Keys.Count; i++)
            cost = cost.Add(objective.Segment(build.Keys[i - 1], build.Keys[i]));
        Assert.Equal(cost.Seconds, report.Best.Cost.Seconds, 8);
        Assert.Equal(cost.Joules, report.Best.Cost.Joules, 8);
        Assert.True(report.Best.Cost.PeakStressRatio > 0);
        Assert.True(report.Best.Cost.PeakDeflectionM > 0);
    }
}
