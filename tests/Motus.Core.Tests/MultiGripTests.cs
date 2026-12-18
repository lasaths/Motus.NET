using Motus.Construction.Structures;
using Motus.Geometry;

namespace Motus.Core.Tests;

/// <summary>Several grips on the structure (ADR 0003, item 2): load sharing by stiffness, conservation, compatibility.</summary>
public class MultiGripTests
{
    const double E = 12e9;
    static readonly FrameSection Tube = FrameSection.Tube(E, E / 2.6, 700, 0.03, 0.005);
    // Stiff but not singular: grip-point compliance ~1e-8 m/N, far below the 1e-3 m/N springs.
    static readonly FrameSection Stiff = new(1e10, 3e7, 3e7, 3e7, 0);

    /// <summary>Rigid robot body: one link, no joints.</summary>
    static TreeForwardKinematics Body() =>
        new(new KinematicTree("body", new[] { new KinematicLink("body") }, Array.Empty<KinematicJoint>(), 0, Array.Empty<int>()));

    static FrameModel Cantilevers(FrameSection s, params (double X0, double Y0, double X1, double Y1)[] bars) => new(
        bars.SelectMany((b, i) => new[] { new FrameNode($"S{i}", b.X0, b.Y0, 0), new FrameNode($"T{i}", b.X1, b.Y1, 0) }).ToList(),
        bars.Select((_, i) => new FrameMember($"C{i}", $"S{i}", $"T{i}", s)).ToList(),
        bars.Select((_, i) => new FrameSupport($"S{i}")).ToList(),
        (0, 0, -9.81), 8);

    static double[] At(double x, double y, double z) => Transforms.FromRpy(x, y, z, 0, 0, 0);

    [Fact]
    public void OneRigidGrip_MatchesTheSingleAttachmentQuery()
    {
        var frame = PreparedFrame.Prepare(LinearFrameTests.Cantilever(2.0, Tube));
        var masses = new[] { new LinkMass("body", 4.0, 0.25, 0.05, 0.1) };
        var single = StructureMountedRobot.Evaluate(frame, Body(), masses, Array.Empty<double>(), new RobotAttachment("AB", 0.6, Transforms.Identity()));
        var multi = StructureMountedRobot.EvaluateGrips(frame, Body(), masses, Array.Empty<double>(), new[] { new RobotGrip("AB", 0.6, "body", Transforms.Identity()) });
        Assert.Equal(FrameStatus.Success, multi.Status);
        var g = multi.GripLoads[0];
        Assert.Equal(single.Force.Z, g.Force.Z, 9);
        Assert.Equal(single.Moment.X, g.Moment.X, 6);
        Assert.Equal(single.Moment.Y, g.Moment.Y, 6);
        Assert.Equal(single.Solution!.Node("B").Z, multi.Solution!.Node("B").Z, 9);
        Assert.Equal(single.RobotBase![11], multi.RobotBase![11], 8);
    }

    [Fact]
    public void ThreePins_ShareTheWeightByStatics_AndConserveTheWrench()
    {
        var frame = PreparedFrame.Prepare(Cantilevers(Tube, (0, 0, 1, 0), (0, 0.4, 1, 0.4), (0.3, 0.2, 1.3, 0.2)));
        const double m = 6.0;
        var masses = new[] { new LinkMass("body", m, 0.1, 0.15, 0.05) };   // COM at (1.1, 0.15, 0.05)
        var grips = new[]
        {
            new RobotGrip("C0", 1, "body", Transforms.Identity(), GripStiffness.Pin),
            new RobotGrip("C1", 1, "body", At(0, 0.4, 0), GripStiffness.Pin),
            new RobotGrip("C2", 1, "body", At(0.3, 0.2, 0), GripStiffness.Pin),
        };
        var r = StructureMountedRobot.EvaluateGrips(frame, Body(), masses, Array.Empty<double>(), grips);
        Assert.Equal(FrameStatus.Success, r.Status);
        Assert.InRange(r.ForceResidualN, 0, 1e-6);
        Assert.InRange(r.MomentResidualNm, 0, 1e-6);
        // Statics: ΣF = W, Σ F y = W cy, Σ F x = W cx with pins at (1,0), (1,0.4), (1.3,0.2).
        var W = m * 9.81;
        var A = new[,] { { 1.0, 1, 1 }, { 0, 0.4, 0.2 }, { 1, 1, 1.3 } };
        var b = new[] { W, W * r.CentreOfMass.Y, W * r.CentreOfMass.X };
        var f = Solve3(A, b);
        for (var i = 0; i < 3; i++)
        {
            Assert.Equal(-f[i], r.GripLoads[i].Force.Z, 6);
            Assert.Equal(0, r.GripLoads[i].Moment.X, 9);   // released
        }
        Assert.Equal(-W, r.GripLoads.Sum(l => l.Force.Z), 9);
        Assert.Equal(0, r.GripLoads.Sum(l => l.Force.X), 6);
        // Each grip point on the structure moves with the robot body (translations are rigid).
        Assert.True(r.Solution!.Node("T0").Z < 0);
    }

    [Fact]
    public void Springs_ShareTheLoadByStiffness()
    {
        var frame = PreparedFrame.Prepare(Cantilevers(Stiff, (0, 0, 1, 0), (0, 0.5, 1, 0.5)));
        var inf = double.PositiveInfinity;
        var masses = new[] { new LinkMass("body", 5.0, 0.0, 0.1, 0.2) };   // off-centre on purpose
        var grips = new[]
        {
            new RobotGrip("C0", 1, "body", Transforms.Identity(), new GripStiffness(inf, inf, 1e3, inf, inf, inf)),
            new RobotGrip("C1", 1, "body", At(0, 0.5, 0), new GripStiffness(inf, inf, 3e3, inf, inf, inf)),
        };
        var r = StructureMountedRobot.EvaluateGrips(frame, Body(), masses, Array.Empty<double>(), grips);
        Assert.Equal(FrameStatus.Success, r.Status);
        var f0 = r.GripLoads[0].Force.Z; var f1 = r.GripLoads[1].Force.Z;
        Assert.Equal(-5.0 * 9.81, f0 + f1, 6);
        Assert.InRange(f1 / f0, 3.0 - 1e-3, 3.0 + 1e-3);   // same spring stroke: F ∝ k (structure compliance is 1e-5 of the springs)
    }

    [Fact]
    public void IncompatibleGrip_And_Mechanism_AreExplicit()
    {
        var frame = PreparedFrame.Prepare(Cantilevers(Tube, (0, 0, 1, 0), (0, 0.4, 1, 0.4)));
        var masses = new[] { new LinkMass("body", 5.0) };
        var wrong = StructureMountedRobot.EvaluateGrips(frame, Body(), masses, Array.Empty<double>(), new[]
            { new RobotGrip("C0", 1, "body", Transforms.Identity()), new RobotGrip("C1", 1, "body", At(0, 0.45, 0)) });
        Assert.Equal(FrameStatus.IncompatibleAttachment, wrong.Status);
        Assert.Contains(wrong.Diagnostics, x => x.Contains("do not close the loop"));

        // Two pins on one line cannot hold a body against rotation about that line.
        var line = StructureMountedRobot.EvaluateGrips(frame, Body(), masses, Array.Empty<double>(), new[]
            { new RobotGrip("C0", 1, "body", Transforms.Identity(), GripStiffness.Pin), new RobotGrip("C1", 1, "body", At(0, 0.4, 0), GripStiffness.Pin) });
        Assert.Equal(FrameStatus.Mechanism, line.Status);
    }

    [Fact]
    public void OffsetCom_ConvergesToIndependentTwoSpringEquilibrium()
    {
        // Both grips act directly on fixed supports one metre apart. Only the two
        // vertical springs deform. With pitch theta, z1=z0-theta, Fi=k*zi.
        var model = Cantilevers(Stiff, (0, 0, 1, 0), (1, 0, 2, 0));
        var frame = PreparedFrame.Prepare(model);
        const double k = 2500, weight = 5 * 9.81, a = 0.25, h = 0.3;
        var inf = double.PositiveInfinity;
        var grips = new[]
        {
            new RobotGrip("C0", 0, "body", At(0, 0, 0), new GripStiffness(inf, inf, k, inf, 0, 0)),
            new RobotGrip("C1", 0, "body", At(1, 0, 0), new GripStiffness(0, inf, k, 0, 0, 0))
        };
        var masses = new[] { new LinkMass("body", 5, a, 0, h) };
        MultiGripResult Run(int cap) => StructureMountedRobot.EvaluateGrips(frame, Body(), masses,
            Array.Empty<double>(), grips, new CouplingOptions { MaxIterations = cap, TranslationTolM = 1e-13, RotationTolRad = 1e-13 });
        var once = Run(1);
        Assert.Equal(FrameStatus.NonConvergence, once.Status);
        Assert.False(once.WithinLimits);
        var r = Run(25);
        Assert.Equal(FrameStatus.Success, r.Status);
        Assert.True(r.Iterations > 2);

        // Independent scalar bisection. Moment equilibrium requires -F1=W*cx(theta).
        static double X(double theta) => a * Math.Cos(theta) + h * Math.Sin(theta);
        double lo = -0.1, hi = 0.1;
        for (var i = 0; i < 60; i++)
        {
            var mid = (lo + hi) / 2;
            if (k * mid > weight * (2 * X(mid) - 1)) hi = mid;
            else lo = mid;
        }
        var x = X(lo);
        Assert.Equal(x, r.CentreOfMass.X, 10);
        Assert.Equal(-weight * (1 - x) / k, r.RobotBase![11], 11);
        Assert.Equal(Math.Sin(lo), r.RobotBase[2], 11);
        Assert.Equal(-weight * (1 - x), r.GripLoads[0].Force.Z, 9);
        Assert.Equal(-weight * x, r.GripLoads[1].Force.Z, 9);
        Assert.Equal(weight * (1 - x), r.Solution!.Reactions["S0"][2], 9);
        Assert.Equal(weight * x, r.Solution.Reactions["S1"][2], 9);
        Assert.Equal(0, weight + r.GripLoads.Sum(g => g.Force.Z), 9);
        Assert.Equal(0, weight * x + r.GripLoads[1].Force.Z - r.GripLoads.Sum(g => g.Moment.Y), 9);
    }

    [Fact]
    public void GripCompliance_IsReusedForTheSameGrips_AndGivesTheSameResult()
    {
        var frame = PreparedFrame.Prepare(Cantilevers(Tube, (0, 0, 1, 0), (0, 0.4, 1, 0.4), (0.3, 0.2, 1.3, 0.2)));
        var masses = new[] { new LinkMass("body", 5.0, 0.1, 0.15, 0.05) };
        var grips = new[]
        {
            new RobotGrip("C0", 1, "body", Transforms.Identity(), GripStiffness.Pin),
            new RobotGrip("C1", 1, "body", At(0, 0.4, 0), GripStiffness.Pin),
            new RobotGrip("C2", 1, "body", At(0.3, 0.2, 0), GripStiffness.Pin),
        };
        var first = StructureMountedRobot.EvaluateGrips(frame, Body(), masses, Array.Empty<double>(), grips);
        Assert.Equal(1, StructureMountedRobot.CachedGripSets(frame));
        var heavier = StructureMountedRobot.EvaluateGrips(frame, Body(), new[] { new LinkMass("body", 9.0, 0.1, 0.15, 0.05) }, Array.Empty<double>(), grips);
        var again = StructureMountedRobot.EvaluateGrips(frame, Body(), masses, Array.Empty<double>(), grips.Select(g => g with { }).ToArray());
        Assert.Equal(1, StructureMountedRobot.CachedGripSets(frame));
        Assert.Equal(FrameStatus.Success, again.Status);
        for (var i = 0; i < grips.Length; i++)
        {
            Assert.Equal(first.GripLoads[i].Force, again.GripLoads[i].Force);
            Assert.Equal(first.GripLoads[i].Moment, again.GripLoads[i].Moment);
        }
        Assert.Equal(9.0 / 5.0, heavier.GripLoads.Sum(g => g.Force.Z) / first.GripLoads.Sum(g => g.Force.Z), 9);

        // Another grip point or another frame computes a new compliance.
        StructureMountedRobot.EvaluateGrips(frame, Body(), masses, Array.Empty<double>(),
            grips.Select(g => g with { T = 0.5 }).ToArray(), compatibilityTolM: 1);
        Assert.Equal(2, StructureMountedRobot.CachedGripSets(frame));
        var other = PreparedFrame.Prepare(Cantilevers(Tube, (0, 0, 1, 0), (0, 0.4, 1, 0.4), (0.3, 0.2, 1.3, 0.2)));
        var fresh = StructureMountedRobot.EvaluateGrips(other, Body(), masses, Array.Empty<double>(), grips);
        Assert.Equal(1, StructureMountedRobot.CachedGripSets(other));
        Assert.Equal(first.GripLoads[0].Force, fresh.GripLoads[0].Force);
    }

    static double[] Solve3(double[,] a, double[] b)
    {
        double D(double[,] m) => m[0, 0] * (m[1, 1] * m[2, 2] - m[1, 2] * m[2, 1]) - m[0, 1] * (m[1, 0] * m[2, 2] - m[1, 2] * m[2, 0]) + m[0, 2] * (m[1, 0] * m[2, 1] - m[1, 1] * m[2, 0]);
        var det = D(a);
        var x = new double[3];
        for (var c = 0; c < 3; c++)
        {
            var m = (double[,])a.Clone();
            for (var r = 0; r < 3; r++) m[r, c] = b[r];
            x[c] = D(m) / det;
        }
        return x;
    }

    [Fact]
    public void ReleasedTranslationAndRollAreIndependentOfGripOrder()
    {
        var f = PreparedFrame.Prepare(Cantilevers(Tube, (0, 0, 1, 0), (0, 0.4, 1, 0.4)));
        var rigid = new RobotGrip("C0", 1, "body", Transforms.Identity());
        var slide = new RobotGrip("C1", 1, "body", Transforms.FromRpy(0.005, 0.4, 0, 0.1, 0, 0),
            GripStiffness.Rigid with { Kx = 0, Krx = 0 });
        MultiGripResult Run(params RobotGrip[] grips) => StructureMountedRobot.EvaluateGrips(f, Body(),
            new[] { new LinkMass("body", 1) }, Array.Empty<double>(), grips);
        var a = Run(rigid, slide);
        var b = Run(slide, rigid);
        Assert.Equal(FrameStatus.Success, a.Status);
        Assert.Equal(FrameStatus.Success, b.Status);
        Assert.Equal(a.GripLoads[0].Force.Z, b.GripLoads[1].Force.Z, 7);
    }

    [Fact]
    public void MomentIsTransportedToTheMovingJaw()
    {
        var load = new GripLoad("AB", 0, (0,0,-10), default);
        Assert.Equal(-.1, StaticEffort.Transport(load, Transforms.Identity(), At(.01,0,0)).Y, 8);
    }

    [Fact]
    public void FinalRigidDirectionsMustStillFitAfterSpringRotation()
    {
        var frame = PreparedFrame.Prepare(Cantilevers(Stiff, (0,0,1,0)));
        var grip = new RobotGrip("C0", 0, "body", At(1,0,0), GripStiffness.Rigid with { Kry = 200 });
        var result = StructureMountedRobot.EvaluateGrips(frame, Body(), new[] { new LinkMass("body",1,0,0,0) },
            Array.Empty<double>(), new[] { grip });
        Assert.Equal(FrameStatus.IncompatibleAttachment, result.Status);
    }

    [Fact]
    public void RigidFitSharesMountingToleranceAcrossAllJaws()
    {
        var frame = PreparedFrame.Prepare(Cantilevers(Stiff, (0,0,1,0), (0,.4,1,.4), (0,.8,1,.8)));
        var grips = Enumerable.Range(0,3).Select(i => new RobotGrip($"C{i}",1,"body",At(0,.40075*i,0))).ToArray();
        var result = StructureMountedRobot.EvaluateGrips(frame, Body(), new[] { new LinkMass("body",0,0,0,0) },
            Array.Empty<double>(), grips);
        Assert.Equal(FrameStatus.Success, result.Status);
    }
}
