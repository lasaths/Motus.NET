using System.Globalization;
using System.Text.Json;
using Motus.Construction.Structures;
using Motus.Geometry;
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

    static readonly string[] Dofs = { "ux", "uy", "uz", "rx", "ry", "rz" };

    /// <summary>Optional 4th member item: {"releaseA": "ry rz"} gives a connection with 0 on the named local DOFs.</summary>
    static FrameEndConnection? Release(JsonElement member, string end)
    {
        if (member.GetArrayLength() < 4 || !member[3].TryGetProperty(end, out var r)) return null;
        var names = r.GetString()!.Split(' ', StringSplitOptions.RemoveEmptyEntries);
        double K(string n) => names.Contains(n) ? 0 : double.PositiveInfinity;
        return new FrameEndConnection(K("ux"), K("uy"), K("uz"), K("rx"), K("ry"), K("rz"));
    }

    /// <summary>A node name (all DOFs fixed) or {"node", "fixed": "ux ...", "springs": {"uz": k}}.</summary>
    static FrameSupport Support(JsonElement s)
    {
        if (s.ValueKind == JsonValueKind.String) return new FrameSupport(s.GetString()!);
        var fixedNames = s.TryGetProperty("fixed", out var f) ? f.GetString()!.Split(' ', StringSplitOptions.RemoveEmptyEntries) : Array.Empty<string>();
        var dofs = FrameDofs.None;
        for (var d = 0; d < 6; d++) if (fixedNames.Contains(Dofs[d])) dofs |= (FrameDofs)(1 << d);
        var springs = new double[6];
        if (s.TryGetProperty("springs", out var sp))
            foreach (var p in sp.EnumerateObject()) springs[Array.IndexOf(Dofs, p.Name)] = p.Value.GetDouble();
        return new FrameSupport(s.GetProperty("node").GetString()!, dofs, springs);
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
                c.GetProperty("members").EnumerateArray().Select(m => new FrameMember(Str(m, 0), Str(m, 1), Str(m, 2), section,
                    Release(m, "releaseA"), Release(m, "releaseB"))).ToList(),
                c.GetProperty("supports").EnumerateArray().Select(Support).ToList(),
                (g[0], g[1], g[2]), 8);   // grips at t = 0.3 and 0.7 lie inside elements: exact through the in-element term
            var loads = c.GetProperty("wrenches").EnumerateArray()
                .Select(w => new MemberWrench(Str(w, 0), Num(w, 1), Num(w, 2), Num(w, 3), Num(w, 4), Num(w, 5), Num(w, 6), Num(w, 7))).ToList();
            var frame = PreparedFrame.Prepare(model);
            FrameSolution sol;
            var gripPoints = new List<(string Member, double T)>();
            var rel = 1e-6;
            if (c.TryGetProperty("robot", out var robot))
            {
                // Rigid robot body on rigid grips; PyNite models it as a star of members 1e6 times stiffer.
                rel = 1e-4;
                gripPoints = robot.GetProperty("grips").EnumerateArray().Select(gp => (Str(gp, 0), Num(gp, 1))).ToList();
                var refs = gripPoints.Select(gp => frame.EvaluateMember(frame.SelfWeight!, gp.Member, gp.T).ReferenceFrame).ToList();
                var inv0 = Transforms.Inverse(refs[0]);
                var com = robot.GetProperty("com").EnumerateArray().Select(e => e.GetDouble()).ToArray();
                Transforms.TransformPointInto(inv0, com[0], com[1], com[2], out var lx, out var ly, out var lz);
                var tree = new KinematicTree("body", new[] { new KinematicLink("body") }, Array.Empty<KinematicJoint>(), 0, Array.Empty<int>());
                var grips = refs.Select((rf, i) => new RobotGrip(gripPoints[i].Member, gripPoints[i].T, "body", Transforms.Multiply(inv0, rf))).ToList();
                var res = StructureMountedRobot.EvaluateGrips(frame, new TreeForwardKinematics(tree),
                    new[] { new LinkMass("body", robot.GetProperty("massKg").GetDouble(), lx, ly, lz) }, Array.Empty<double>(), grips,
                    new CouplingOptions { MaxIterations = 1 });
                // One iteration: PyNite applies the weight on the undeformed geometry (linear analysis).
                sol = frame.Solve(loads.Concat(res.GripLoads.Select(l => new MemberWrench(l.MemberId, l.T, l.Force.X, l.Force.Y, l.Force.Z, l.Moment.X, l.Moment.Y, l.Moment.Z))).ToList());
            }
            else if (c.TryGetProperty("stages", out var st))
            {
                // Sequential self-weight per stage; the wrenches act on the final structure.
                var stages = st.EnumerateArray().Select((m, i) => new AssemblyStage($"s{i}", m.EnumerateArray().Select(x => x.GetString()!).ToList())).ToList();
                var staged = StagedFrame.Prepare(model, stages);
                Assert.Equal(FrameStatus.Success, staged.Status);
                sol = staged.Stage(stages.Count - 1).Solve(loads);
            }
            else sol = frame.Solve(loads);
            Assert.Equal(FrameStatus.Success, frame.Status);
            var rows = reference.Where(r => r[0] == id).ToList();
            Assert.True(rows.Count > 0, $"No independent reference rows for {id}");
            foreach (var row in rows)
            {
                var expected = row.Skip(3).Select(v => double.Parse(v, CultureInfo.InvariantCulture)).ToArray();
                double[] actual;
                if (row[2] == "disp" && row[1].StartsWith('G') && gripPoints.Count > 0)
                {
                    var p = frame.EvaluateMember(sol, gripPoints[int.Parse(row[1][1..])].Member, gripPoints[int.Parse(row[1][1..])].T);
                    actual = new[] { p.Displacement.X, p.Displacement.Y, p.Displacement.Z, p.Rotation.X, p.Rotation.Y, p.Rotation.Z };
                }
                else if (row[2] == "disp") { var n = sol.Node(row[1]); actual = new[] { n.X, n.Y, n.Z, n.Rx, n.Ry, n.Rz }; }
                else actual = sol.Reactions[row[1]];
                // Tolerance: rel (1e-6, or 1e-4 for the stiff-member robot model) of the largest translation (or force)
                // and of the largest rotation (or moment) in the row.
                var scaleT = expected.Take(3).Max(Math.Abs);
                var scaleR = expected.Skip(3).Max(Math.Abs);
                var worst = 0.0;
                for (var i = 0; i < 6; i++)
                {
                    worst = Math.Max(worst, Math.Abs(expected[i] - actual[i]) / (i < 3 ? scaleT : scaleR));
                    var tol = rel * (i < 3 ? scaleT : scaleR);
                    Assert.True(Math.Abs(expected[i] - actual[i]) <= tol,
                        $"{id} {row[1]} {row[2]}[{i}]: PyNite {expected[i]:E9}, Motus {actual[i]:E9}");
                }
                output.WriteLine($"{id} {row[1]} {row[2]}: largest difference / row scale = {worst:E2}");
                compared++;
            }
        }
        Assert.Equal(reference.Count, compared);
    }
}
