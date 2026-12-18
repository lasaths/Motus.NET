using Motus.Construction.Structures;

namespace Motus.Core.Tests;

public class StructuralReferenceTests
{
    // Independent numerical integration and sparse LU in scripts/structures/reference_beam.py.
    [Theory]
    [InlineData(1, 0, 0, 0, -0.00010516643854, -0.00039592070979, 79.318755, 39.6593775)]
    [InlineData(1, 0, 0, 250, -0.00041713609013, -0.0013318296646, 329.318755, 164.6593775)]
    [InlineData(1, 0, 1, 0, -1.2372522181e-05, 4.9490088724e-05, 49.574221875, 9.914844375)]
    [InlineData(1, 0, 1, 250, -8.0615883467e-05, 0.00028346732742, 221.44922187, 56.789844375)]
    [InlineData(1, 1, 0, 0, -9.7786337589e-06, -3.6813680033e-05, 79.318755, 39.6593775)]
    [InlineData(1, 1, 0, 250, -3.8786338205e-05, -0.00012383679337, 329.318755, 164.6593775)]
    [InlineData(1, 1, 1, 0, -1.150427501e-06, 4.6017100042e-06, 49.574221875, 9.914844375)]
    [InlineData(1, 1, 1, 250, -7.4958628487e-06, 2.6357488339e-05, 221.44922187, 56.789844375)]
    [InlineData(2, 0, 0, 0, -0.0016826630166, -0.0031673656783, 158.63751, 158.63751)]
    [InlineData(2, 0, 0, 250, -0.0041784202294, -0.0069110014975, 408.63751, 408.63751)]
    [InlineData(2, 0, 1, 0, -0.0001979603549, 0.00039592070979, 99.14844375, 39.6593775)]
    [InlineData(2, 0, 1, 250, -0.00074390724518, 0.0013318296646, 271.02344375, 133.4093775)]
    [InlineData(2, 1, 0, 0, -0.00015645814014, -0.00029450944027, 158.63751, 158.63751)]
    [InlineData(2, 1, 0, 250, -0.00038851977571, -0.00064260189362, 408.63751, 408.63751)]
    [InlineData(2, 1, 1, 0, -1.8406840017e-05, 3.6813680033e-05, 99.14844375, 39.6593775)]
    [InlineData(2, 1, 1, 250, -6.9170322798e-05, 0.00012383679337, 271.02344375, 133.4093775)]
    [InlineData(3, 0, 0, 0, -0.0085184815216, -0.010689859164, 237.956265, 356.9343975)]
    [InlineData(3, 0, 0, 250, -0.016941662115, -0.019113039757, 487.956265, 731.9343975)]
    [InlineData(3, 0, 1, 0, -0.0010021742967, 0.0013362323956, 148.72266563, 89.233599375)]
    [InlineData(3, 0, 1, 250, -0.0028447450514, 0.0034420275438, 320.59766563, 229.85859937)]
    [InlineData(3, 1, 0, 0, -0.00079206933447, -0.0009939693609, 237.956265, 356.9343975)]
    [InlineData(3, 1, 0, 250, -0.0015752773545, -0.001777177381, 487.956265, 731.9343975)]
    [InlineData(3, 1, 1, 0, -9.3184627585e-05, 0.00012424617011, 148.72266562, 89.233599375)]
    [InlineData(3, 1, 1, 250, -0.00026451138197, 0.00032004817513, 320.59766562, 229.85859937)]
    public void RolledBeamsMatchIndependentPlanarFem(double length, int strong, int prop, double load,
        double displacement, double slope, double reaction, double moment)
    {
        var section = EuropeanSections.IPE100.WithMaterial(ElasticMaterial.StructuralSteel);
        var supports = new List<FrameSupport> { new("A") };
        if (prop == 1) supports.Add(new("B", FrameDofs.Uy));
        var model = new FrameModel(new[] { new FrameNode("A", 0, 0, 0), new FrameNode("B", length, 0, 0) },
            new[] { new FrameMember("AB", "A", "B", section) { RollRad = strong * Math.PI / 2 } },
            supports, (0, -9.81, 0), 5);
        foreach (var storage in new[] { MatrixStorage.Dense, MatrixStorage.Sparse })
        {
            var frame = PreparedFrame.Prepare(model with { Storage = storage });
            var solution = frame.Solve(new[] { new MemberWrench("AB", .5, 0, -load, 0) });
            var mid = frame.EvaluateMember(solution, "AB", .5);
            Assert.InRange(Math.Abs(mid.Displacement.Y - displacement), 0, 1e-10);
            Assert.InRange(Math.Abs(solution.Node("B").Rz - slope), 0, 1e-10);
            Assert.InRange(Math.Abs(solution.Reactions["A"][1] - reaction), 0, 1e-7);
            Assert.InRange(Math.Abs(solution.Reactions["A"][5] - moment), 0, 1e-7);
        }
    }
}
