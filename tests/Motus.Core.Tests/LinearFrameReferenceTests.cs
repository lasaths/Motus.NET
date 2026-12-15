using System.Globalization;
using System.Text.Json;
using Motus.Construction.Structures;
using Xunit.Abstractions;

namespace Motus.Core.Tests;

/// <summary>
/// Linear frame against an independent solver: PyNite 3.3.0 results committed in tests/fixtures/structures
/// (script: tools/structures/pynite_reference.py). Same geometry, section, supports, self-weight and wrenches.
/// </summary>
public class LinearFrameReferenceTests
{
    readonly ITestOutputHelper output;
    public LinearFrameReferenceTests(ITestOutputHelper output) => this.output = output;

    static string Fixture(string name)
    {
        for (var dir = new DirectoryInfo(AppContext.BaseDirectory); dir is not null; dir = dir.Parent)
        {
            var p = Path.Combine(dir.FullName, "tests", "fixtures", "structures", name);
            if (File.Exists(p)) return p;
        }
        throw new FileNotFoundException(name);
    }

    [Fact]
    public void Displacements_And_Reactions_Match_PyNite()
    {
        using var spec = JsonDocument.Parse(File.ReadAllText(Fixture("reference_cases.json")));
        var root = spec.RootElement;
        var s = root.GetProperty("section");
        var section = FrameSection.Tube(s.GetProperty("youngPa").GetDouble(), s.GetProperty("shearPa").GetDouble(),
            s.GetProperty("densityKgM3").GetDouble(), s.GetProperty("outerRadiusM").GetDouble(), s.GetProperty("wallM").GetDouble());
        var g = root.GetProperty("gravity").EnumerateArray().Select(e => e.GetDouble()).ToArray();
        var reference = File.ReadAllLines(Fixture("reference_pynite.csv")).Skip(1).Select(l => l.Split(',')).ToList();
        var compared = 0;
        foreach (var c in root.GetProperty("cases").EnumerateArray())
        {
            var id = c.GetProperty("id").GetString()!;
            string Str(JsonElement e, int i) => e[i].GetString()!;
            double Num(JsonElement e, int i) => e[i].GetDouble();
            var model = new FrameModel(
                c.GetProperty("nodes").EnumerateArray().Select(n => new FrameNode(Str(n, 0), Num(n, 1), Num(n, 2), Num(n, 3))).ToList(),
                c.GetProperty("members").EnumerateArray().Select(m => new FrameMember(Str(m, 0), Str(m, 1), Str(m, 2), section)).ToList(),
                c.GetProperty("supports").EnumerateArray().Select(n => new FrameSupport(n.GetString()!)).ToList(),
                (g[0], g[1], g[2]), 8);
            var loads = c.GetProperty("wrenches").EnumerateArray()
                .Select(w => new MemberWrench(Str(w, 0), Num(w, 1), Num(w, 2), Num(w, 3), Num(w, 4), Num(w, 5), Num(w, 6), Num(w, 7))).ToList();
            var sol = PreparedFrame.Prepare(model).Solve(loads);
            foreach (var row in reference.Where(r => r[0] == id))
            {
                var expected = row.Skip(3).Select(v => double.Parse(v, CultureInfo.InvariantCulture)).ToArray();
                double[] actual;
                if (row[2] == "disp") { var n = sol.Node(row[1]); actual = new[] { n.X, n.Y, n.Z, n.Rx, n.Ry, n.Rz }; }
                else actual = sol.Reactions[row[1]];
                // Tolerance: 1e-6 of the largest translation (or force) and of the largest rotation (or moment) in the row.
                var scaleT = expected.Take(3).Max(Math.Abs);
                var scaleR = expected.Skip(3).Max(Math.Abs);
                var worst = 0.0;
                for (var i = 0; i < 6; i++)
                {
                    worst = Math.Max(worst, Math.Abs(expected[i] - actual[i]) / (i < 3 ? scaleT : scaleR));
                    var tol = 1e-6 * (i < 3 ? scaleT : scaleR);
                    Assert.True(Math.Abs(expected[i] - actual[i]) <= tol,
                        $"{id} {row[1]} {row[2]}[{i}]: PyNite {expected[i]:E9}, Motus {actual[i]:E9}");
                }
                output.WriteLine($"{id} {row[1]} {row[2]}: largest difference / row scale = {worst:E2}");
                compared++;
            }
        }
        Assert.Equal(9, compared);
    }
}
