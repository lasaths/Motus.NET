using Motus.Construction.Structures;

namespace Motus.Core.Tests;

public class MemberPeakReferenceTests
{
    const double L = 2, EI = 20000, P = 120, A = 0.3;

    static FrameModel Beam(bool rotated, int count, params FrameSupport[] supports) =>
        new(new[] { new FrameNode("A", 0, 0, 0), new FrameNode("B", rotated ? 0 : L, rotated ? L : 0, 0) },
            new[] { new FrameMember("AB", "A", "B", new FrameSection(1e8, EI, EI, 15000, 0)) },
            supports, (0, 0, 0), count);

    static void Near(double expected, double measured, double tolerance = 2e-11) =>
        Assert.InRange(Math.Abs(measured - expected), 0, tolerance);

    static void Peak(MemberPeak peak, double exact, double location)
    {
        Near(exact, peak.UpperBound);
        Near(exact, peak.SampleValue);
        Assert.True(peak.UpperBound >= peak.SampleValue);
        Near(location, peak.Position, 0.0001);
    }

    [Theory]
    [InlineData(false, 1)]
    [InlineData(true, 1)]
    [InlineData(false, 7)]
    [InlineData(true, 7)]
    public void EccentricPointLoadHasOffGridPeak(bool rotated, int count)
    {
        foreach (var storage in new[] { MatrixStorage.Dense, MatrixStorage.Sparse })
        {
            var model = Beam(rotated, count, new FrameSupport("A", FrameDofs.Translations | FrameDofs.Rx | FrameDofs.Ry),
                new FrameSupport("B", rotated ? FrameDofs.Ux : FrameDofs.Uy));
            var frame = PreparedFrame.Prepare(model with { Storage = storage });
            var solution = frame.Solve(new[] { new MemberWrench("AB", A, rotated ? P : 0, rotated ? 0 : -P, 0) });
            var peaks = frame.EvaluateMemberPeaks(solution, "AB");

            // On the right span, w = P L^3 a u (1 - a^2 - u^2) / (6 EI), u = 1 - x/L.
            var u = Math.Sqrt((1 - A * A) / 3);
            var maximum = P * L * L * L * A * u * u * u / (3 * EI);
            var slope = P * L * L * (1 - A) * A * (2 - A) / (6 * EI);
            Peak(peaks.TranslationM, maximum, 1 - u);
            Peak(peaks.ChordDeviationM, maximum, 1 - u);
            Peak(peaks.RotationRad, slope, 0);
            Near(maximum, solution.MaxTranslationM);
            Near(slope, solution.MaxRotationRad);
            Near(-slope, solution.Node("A").Rz);
            var d = frame.EvaluateMember(solution, "AB", peaks.TranslationM.Position).Displacement;
            Near(rotated ? maximum : 0, d.X);
            Near(rotated ? 0 : -maximum, d.Y);
            Near(0, d.Z);
            var axis = rotated ? 0 : 1;
            var sign = rotated ? -1 : 1;
            Near(sign * P * (1 - A), solution.Reactions["A"][axis], 1e-7);
            Near(sign * P * A, solution.Reactions["B"][axis], 1e-7);
            if (count == 1) Near(0, solution.MaxNodeTranslationM);
            Assert.Equal(CheckStatus.Failed, FrameVerification.MemberDeflection(solution, "AB", 2 * L / maximum).Status);
        }
    }

    [Fact]
    public void EqualSpringSettlementsTranslateWithoutBending()
    {
        const double k = 60000;
        FrameSupport Support(string id) => new(id, FrameDofs.All & ~FrameDofs.Uy, new double[] { 0, k, 0, 0, 0, 0 });
        var model = Beam(false, 3, Support("A"), Support("B"));
        var frame = PreparedFrame.Prepare(model);
        var solution = frame.Solve(new[] { new MemberWrench("AB", 0, 0, -P, 0), new MemberWrench("AB", 1, 0, -P, 0) });
        var peaks = frame.EvaluateMemberPeaks(solution, "AB");
        Near(P / k, peaks.TranslationM.UpperBound);
        Near(0, peaks.ChordDeviationM.UpperBound);
        Near(0, peaks.RotationRad.UpperBound);
        Near(-P / k, frame.EvaluateMember(solution, "AB", 0.43).Displacement.Y);
        Assert.Throws<ArgumentException>(() => PreparedFrame.Prepare(model).EvaluateMemberPeaks(solution, "AB"));
    }

    [Fact]
    public void UnsupportedRotationIsAMechanism()
    {
        var frame = PreparedFrame.Prepare(Beam(false, 1, new FrameSupport("A", FrameDofs.Translations)));
        Assert.Equal(FrameStatus.Mechanism, frame.Status);
        Assert.Throws<InvalidOperationException>(() => frame.Solve(Array.Empty<MemberWrench>()));
    }
}
