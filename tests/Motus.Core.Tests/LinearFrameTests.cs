using Motus.Construction.Structures;
using Motus.Geometry;
using Xunit.Abstractions;

namespace Motus.Core.Tests;

/// <summary>Linear frame solver (ADR 0003): closed forms, equilibrium, mapping, invariance, cache and failures.</summary>
public class LinearFrameTests
{
    readonly ITestOutputHelper output;
    public LinearFrameTests(ITestOutputHelper output) => this.output = output;

    const double E = 12e9, G = E / 2.6;
    static readonly FrameSection Tube = FrameSection.Tube(E, G, 700, 0.03, 0.005);
    static readonly (double, double, double) Down = (0, 0, -9.81);

    internal static FrameModel Cantilever(double length, FrameSection s, int ne = 8, (double, double, double)? gravity = null) => new(
        new[] { new FrameNode("A", 0, 0, 0), new FrameNode("B", length, 0, 0) },
        new[] { new FrameMember("AB", "A", "B", s) },
        new[] { new FrameSupport("A") },
        gravity ?? Down, ne);

    static void Rel(double expected, double actual, double tol) =>
        Assert.True(Math.Abs(expected - actual) <= tol * Math.Abs(expected), $"expected {expected:E9}, got {actual:E9}");

    [Fact]
    public void Cantilever_TipForce_TipMoment_UniformLoad_Axial_Torsion_MatchClosedForms()
    {
        const double L = 2.0, P = 120, M = 35, F = 5000, T = 20;
        var f = PreparedFrame.Prepare(Cantilever(L, Tube));
        Assert.Equal(FrameStatus.Success, f.Status);
        var ei = Tube.EIy;

        var tipP = f.Solve(new[] { new MemberWrench("AB", 1, 0, 0, -P) }, includeSelfWeight: false).Node("B");
        Rel(-P * L * L * L / (3 * ei), tipP.Z, 1e-9);
        Rel(P * L * L / (2 * ei), tipP.Ry, 1e-9);   // +Ry turns +X toward −Z

        var tipM = f.Solve(new[] { new MemberWrench("AB", 1, 0, 0, 0, 0, M, 0) }, includeSelfWeight: false).Node("B");
        Rel(-M * L * L / (2 * ei), tipM.Z, 1e-9);
        Rel(M * L / ei, tipM.Ry, 1e-9);

        var w = Tube.MassPerMetre * 9.81;
        var self = f.SelfWeight!.Node("B");
        Rel(-w * Math.Pow(L, 4) / (8 * ei), self.Z, 1e-9);
        Rel(w * L * L * L / (6 * ei), self.Ry, 1e-9);

        var ax = f.Solve(new[] { new MemberWrench("AB", 1, F, 0, 0) }, includeSelfWeight: false).Node("B");
        Rel(F * L / Tube.EA, ax.X, 1e-9);
        var tor = f.Solve(new[] { new MemberWrench("AB", 1, 0, 0, 0, T, 0, 0) }, includeSelfWeight: false).Node("B");
        Rel(T * L / Tube.GJ, tor.Rx, 1e-9);
    }

    [Fact]
    public void SimplySupported_CentreLoad_And_UniformLoad_MatchClosedForms()
    {
        const double L = 3.0, P = 200;
        var model = new FrameModel(
            new[] { new FrameNode("A", 0, 0, 0), new FrameNode("B", L, 0, 0) },
            new[] { new FrameMember("AB", "A", "B", Tube) },
            new[] { new FrameSupport("A", FrameDofs.Translations | FrameDofs.Rx), new FrameSupport("B", FrameDofs.Uy | FrameDofs.Uz) },
            Down, 8);
        var f = PreparedFrame.Prepare(model);
        Assert.Equal(FrameStatus.Success, f.Status);
        var mid = f.Solve(new[] { new MemberWrench("AB", 0.5, 0, 0, -P) }, includeSelfWeight: false);
        Rel(-P * L * L * L / (48 * Tube.EIy), f.EvaluateMember(mid, "AB", 0.5).Displacement.Z, 1e-9);
        var w = Tube.MassPerMetre * 9.81;
        Rel(-5 * w * Math.Pow(L, 4) / (384 * Tube.EIy), f.EvaluateMember(f.SelfWeight!, "AB", 0.5).Displacement.Z, 1e-9);
    }

    [Fact]
    public void Cantilever_WrenchBetweenNodes_PlusSelfWeight_MatchesClosedForm()
    {
        // Force P (down) and moment M (about +Y) at a = 0.37 L, between element nodes, plus self-weight w.
        const double L = 2.0, P = 150, M = 40, a = 0.37 * L;
        var f = PreparedFrame.Prepare(Cantilever(L, Tube, ne: 8));
        var s = f.Solve(new[] { new MemberWrench("AB", 0.37, 0, 0, -P, 0, M, 0) });
        double ei = Tube.EIy, w = Tube.MassPerMetre * 9.81;
        var tipDown = P * a * a * (3 * L - a) / (6 * ei) + M * a * (2 * L - a) / (2 * ei) + w * Math.Pow(L, 4) / (8 * ei);
        var tipRot = P * a * a / (2 * ei) + M * a / ei + w * L * L * L / (6 * ei);
        var tip = s.Node("B");
        Rel(-tipDown, tip.Z, 1e-9);   // consistent loads: nodal values are exact (Tong 1969)
        Rel(tipRot, tip.Ry, 1e-9);

        // At the load point (inside an element) the cubic interpolation has a discretisation error.
        var atDown = P * a * a * a / (3 * ei) + M * a * a / (2 * ei) + w * a * a * (6 * L * L - 4 * L * a + a * a) / (24 * ei);
        var atRot = P * a * a / (2 * ei) + M * a / ei + w * a * (3 * L * L - 3 * L * a + a * a) / (6 * ei);
        var p = f.EvaluateMember(s, "AB", 0.37);
        output.WriteLine($"load point: uz error {Math.Abs(p.Displacement.Z + atDown) / atDown:E2}, ry error {Math.Abs(p.Rotation.Y - atRot) / atRot:E2} (relative)");
        Rel(-atDown, p.Displacement.Z, 1e-3);
        Rel(atRot, p.Rotation.Y, 1e-2);
    }

    static FrameModel LFrame((double, double, double) gravity, Func<double, double, double, (double, double, double)>? rot = null)
    {
        rot ??= (x, y, z) => (x, y, z);
        FrameNode N(string id, double x, double y, double z) { var (a, b, c) = rot(x, y, z); return new FrameNode(id, a, b, c); }
        return new FrameModel(
            new[] { N("A", 0, 0, 0), N("B", 0, 0, 1.5), N("C", 1.2, 0.8, 1.5) },
            new[] { new FrameMember("AB", "A", "B", Tube), new FrameMember("BC", "B", "C", Tube) },
            new[] { new FrameSupport("A") }, gravity, 6);
    }

    [Fact]
    public void Reactions_BalanceSelfWeightAndWrenches_ForceAndMoment()
    {
        var f = PreparedFrame.Prepare(LFrame(Down));
        var loads = new[] { new MemberWrench("BC", 0.6, 3, -7, -150, 12, -20, 6), new MemberWrench("AB", 0.25, 40, 0, 0) };
        var s = f.Solve(loads);
        Assert.True(s.RelativeResidual < 1e-10, $"residual {s.RelativeResidual}");
        var r = s.Reactions["A"];
        // Applied: wrenches at their exact points + self-weight at each member midpoint, moments about the origin.
        var pts = new Dictionary<string, (double, double, double, double, double, double)>
            { ["AB"] = (0, 0, 0, 0, 0, 1.5), ["BC"] = (0, 0, 1.5, 1.2, 0.8, 1.5) };
        double fx = 0, fy = 0, fz = 0, mx = 0, my = 0, mz = 0;
        void Add(double px, double py, double pz, double ax, double ay, double az, double bx = 0, double by = 0, double bz = 0)
        { fx += ax; fy += ay; fz += az; mx += py * az - pz * ay + bx; my += pz * ax - px * az + by; mz += px * ay - py * ax + bz; }
        foreach (var l in loads)
        {
            var (x0, y0, z0, x1, y1, z1) = pts[l.MemberId];
            Add(x0 + l.T * (x1 - x0), y0 + l.T * (y1 - y0), z0 + l.T * (z1 - z0), l.Fx, l.Fy, l.Fz, l.Mx, l.My, l.Mz);
        }
        foreach (var (x0, y0, z0, x1, y1, z1) in pts.Values)
        {
            var len = Math.Sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0) + (z1 - z0) * (z1 - z0));
            Add((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2, 0, 0, -9.81 * Tube.MassPerMetre * len);
        }
        // Reactions act at A (origin): ΣF + R = 0, ΣM + R_M = 0.
        var scale = Math.Abs(fz);
        Assert.InRange(Math.Abs(r[0] + fx) + Math.Abs(r[1] + fy) + Math.Abs(r[2] + fz), 0, 1e-9 * scale);
        Assert.InRange(Math.Abs(r[3] + mx) + Math.Abs(r[4] + my) + Math.Abs(r[5] + mz), 0, 1e-9 * scale * 2);
    }

    [Fact]
    public void RotatedModel_GivesRotatedDisplacements()
    {
        // Arbitrary rigid rotation R applied to the nodes, gravity and loads (circular section: axis choice is free).
        var R = Transforms.FromAxisAngle(0.3, -0.5, 0.8, 1.1);
        (double, double, double) Rot(double x, double y, double z) =>
            (R[0] * x + R[1] * y + R[2] * z, R[4] * x + R[5] * y + R[6] * z, R[8] * x + R[9] * y + R[10] * z);
        var load = new MemberWrench("BC", 0.6, 3, -7, -150, 12, -20, 6);
        var a = PreparedFrame.Prepare(LFrame(Down)).Solve(new[] { load });
        var b = PreparedFrame.Prepare(LFrame(Rot(0, 0, -9.81), Rot)).Solve(new[] {
            new MemberWrench("BC", 0.6, Rot(3, -7, -150).Item1, Rot(3, -7, -150).Item2, Rot(3, -7, -150).Item3,
                Rot(12, -20, 6).Item1, Rot(12, -20, 6).Item2, Rot(12, -20, 6).Item3) });
        var c0 = a.Node("C"); var c1 = b.Node("C");
        var (ex, ey, ez) = Rot(c0.X, c0.Y, c0.Z);
        var (rx, ry, rz) = Rot(c0.Rx, c0.Ry, c0.Rz);
        var size = Math.Sqrt(c0.X * c0.X + c0.Y * c0.Y + c0.Z * c0.Z);
        Assert.InRange(Math.Abs(ex - c1.X) + Math.Abs(ey - c1.Y) + Math.Abs(ez - c1.Z), 0, 1e-9 * size);
        Assert.InRange(Math.Abs(rx - c1.Rx) + Math.Abs(ry - c1.Ry) + Math.Abs(rz - c1.Rz), 0, 1e-9 * size);
    }

    [Fact]
    public void Superposition_And_PreparedModel_MatchAFreshPreparation()
    {
        var a = new MemberWrench("BC", 0.2, 0, 10, -80, 0, 4, 0);
        var b = new MemberWrench("AB", 0.9, 25, 0, 0, -3, 0, 0);
        var f = PreparedFrame.Prepare(LFrame(Down));
        var sa = f.Solve(new[] { a }, false).Node("C");
        var sb = f.Solve(new[] { b }, false).Node("C");
        var sab = f.Solve(new[] { a, b }, false).Node("C");
        Assert.Equal(sa.Z + sb.Z, sab.Z, 12);
        Assert.Equal(sa.Rx + sb.Rx, sab.Rx, 12);
        // Many solves on one prepared model give the same numbers as a new preparation.
        for (var i = 0; i < 20; i++) f.Solve(new[] { a with { T = i / 20.0 } });
        var again = f.Solve(new[] { a, b }).Node("C");
        var fresh = PreparedFrame.Prepare(LFrame(Down)).Solve(new[] { a, b }).Node("C");
        Assert.Equal(fresh, again);
    }

    [Fact]
    public void EvaluateMember_KeepsReferenceGeometry_AndFollowsTipRotation()
    {
        var f = PreparedFrame.Prepare(Cantilever(2.0, Tube));
        var s = f.Solve(new[] { new MemberWrench("AB", 1, 0, 0, -300) });
        var p = f.EvaluateMember(s, "AB", 1);
        var p0 = f.EvaluateMember(f.SelfWeight!, "AB", 1);
        Assert.Equal(p0.ReferenceFrame, p.ReferenceFrame);
        Assert.Equal(2.0, p.ReferenceFrame[3], 12);
        Assert.Equal(0.0, p.ReferenceFrame[11], 12);
        var tip = s.Node("B");
        Assert.Equal(tip.Z, p.DeformedFrame[11], 12);
        // Deformed member x-axis (column 0) tilts down by the tip rotation.
        Assert.Equal(-Math.Sin(tip.Ry), p.DeformedFrame[8], 12);
    }

    [Fact]
    public void Mechanism_And_InvalidInput_AreExplicit()
    {
        var pinned = Cantilever(2.0, Tube) with { Supports = new[] { new FrameSupport("A", FrameDofs.Translations) } };
        var f = PreparedFrame.Prepare(pinned);
        Assert.Equal(FrameStatus.Mechanism, f.Status);
        Assert.Contains("mechanism", f.Note);
        Assert.Null(f.SelfWeight);
        Assert.Throws<InvalidOperationException>(() => f.Solve(Array.Empty<MemberWrench>()));

        Assert.Throws<ArgumentOutOfRangeException>(() => PreparedFrame.Prepare(Cantilever(2.0, Tube with { EA = 0 })));
        Assert.Throws<ArgumentOutOfRangeException>(() => PreparedFrame.Prepare(Cantilever(2.0, Tube, gravity: (0, double.NaN, 0))));
        Assert.Throws<ArgumentException>(() => PreparedFrame.Prepare(Cantilever(1e-12, Tube, ne: 1)));
        var ok = PreparedFrame.Prepare(Cantilever(2.0, Tube));
        Assert.Throws<ArgumentException>(() => ok.Solve(new[] { new MemberWrench("XX", 0.5, 0, 0, -1) }));
        Assert.Throws<ArgumentOutOfRangeException>(() => ok.Solve(new[] { new MemberWrench("AB", 1.5, 0, 0, -1) }));
        Assert.Throws<ArgumentOutOfRangeException>(() => ok.Solve(new[] { new MemberWrench("AB", 0.5, 0, 0, double.PositiveInfinity) }));
    }
}
