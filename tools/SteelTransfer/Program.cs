using System.Globalization;
using System.Text.Json;
using Motus.Construction.Structures;
using Motus.Geometry;
using Motus.Presets;

// Replay the CAD trajectory through the independent demonstration mass model.
// Coordinate mappings apply only to the two pinned fixtures and are checked at every sample.
CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
var tree = UrdfRobotLoader.LoadTree(args[0]);
var fk = new TreeForwardKinematics(tree);
var arm = LinkMass.FromTree(tree).ToList();
if (arm.Count != 7) throw new InvalidDataException("Expected seven arm inertials.");
arm.Add(new LinkMass("base_link", 0));
arm.Add(new LinkMass("tool0", 0));
var model = new FrameModel(new[] { new FrameNode("O", 0, 0, 0), new FrameNode("B", 1, 0, 0) },
    new[] { new FrameMember("base", "O", "B", new FrameSection(1e9, 1e6, 1e6, 1e6, 0)) },
    new[] { new FrameSupport("O") }, (0, 0, -9.81), 1);
var frame = PreparedFrame.Prepare(model);
var basePose = Transforms.FromRpy(0, 0, 0, 0, 0, Math.PI);
var attachment = new RobotAttachment("base", 0, basePose);
var toolCorrection = Transforms.FromRpy(0, 0, 0, -Math.PI / 2, 0, 0);
var steel = EuropeanSections.IPE100.WithMaterial(ElasticMaterial.StructuralSteel);
var payloadKg = steel.MassPerMetre * 0.6;
var payloadN = payloadKg * 9.81;
var armN = arm.Sum(l => l.MassKg) * 9.81;
using var doc = JsonDocument.Parse(File.ReadAllText(args[1]));
var root = doc.RootElement;
var samples = root.GetProperty("Frames");
var names = root.GetProperty("Names").EnumerateArray().Select(v => v.GetString()).ToArray();
var joints = root.GetProperty("Joints").EnumerateArray().Select(v => v.GetString()).ToArray();
var order = tree.DriverJointIndices.Select(i => Array.IndexOf(joints, tree.Joints[i].Name)).ToArray();
if (order.Length != 6 || order.Any(i => i < 0) || order.Distinct().Count() != 6)
    throw new InvalidDataException("Arm driver mapping failed.");
var offset = root.GetProperty("ToolToPayload").Deserialize<double[]>()!;
var local = Transforms.Multiply(toolCorrection, offset);
var loaded = arm.Append(new LinkMass("tool0", payloadKg, local[3], local[7], local[11])).ToArray();
var owners = new HashSet<string>();
var maxPose = 0.0;
var maxMoment = 0.0;
var peak = 0.0;
var last = -1.0;
using var csv = new StreamWriter(args[2]);
csv.WriteLine("time_s,owner,base_Fz_N,base_Mx_Nm,base_My_Nm,source_Fz_N,destination_Fz_N,force_residual_N,moment_residual_Nm");
foreach (var sample in samples.EnumerateArray())
{
    var t = sample.GetProperty("Time").GetDouble();
    if (t < last) throw new InvalidDataException("Decreasing sample time.");
    last = t;
    var q = sample.GetProperty("Q").Deserialize<double[]>()!;
    var cad = sample.GetProperty("Links").Deserialize<double[][]>()!;
    var part = sample.GetProperty("Block").Deserialize<double[]>()!;
    var owner = sample.GetProperty("Owner").GetString()!;
    var isCarried = owner == "arm";
    owners.Add(owner);
    var result = StructureMountedRobot.Evaluate(frame, fk, isCarried ? loaded : arm,
        order.Select(i => q[i]).ToArray(), attachment);
    if (result.Status != FrameStatus.Success || !result.WithinLimits)
        throw new InvalidDataException($"Arm solve at {t}: {string.Join(", ", result.Diagnostics)}");

    double[] Cad(string name) => cad[Array.IndexOf(names, name)];
    double[] Mass(string name) => result.LinkFrames![tree.IndexOfLink(name)];
    void Compare(double[] actual, double[] expected)
    {
        for (var i = 0; i < 16; i++)
        {
            var error = Math.Abs(actual[i] - expected[i]);
            if (!(error <= 1e-7)) throw new InvalidDataException($"Pose mismatch at {t}, component {i}, error {error}");
            maxPose = Math.Max(maxPose, error);
        }
    }

    var expectedX = 0.0;
    var expectedY = 0.0;
    foreach (var link in arm.Where(l => l.MassKg > 0))
    {
        var m = Cad(link.Link);
        Compare(Mass(link.Link), m);
        var x = m[0] * link.ComX + m[1] * link.ComY + m[2] * link.ComZ + m[3];
        var y = m[4] * link.ComX + m[5] * link.ComY + m[6] * link.ComZ + m[7];
        expectedX += y * link.MassKg * 9.81;
        expectedY -= x * link.MassKg * 9.81;
    }
    var tcp = Transforms.Multiply(Mass("tool0"), toolCorrection);
    Compare(tcp, Cad("tool0"));
    if (isCarried)
    {
        var com = Transforms.Multiply(tcp, offset);
        for (var i = 0; i < 3; i++)
            if (!(Math.Abs(com[4 * i + 3] - part[i]) <= 1e-7))
                throw new InvalidDataException($"Payload centre mismatch at {t}");
        expectedX += part[1] * payloadN;
        expectedY -= part[0] * payloadN;
    }
    var a = result.Solution!.Reactions["O"];
    var source = owner == "source" ? payloadN : 0;
    var destination = owner == "destination" ? payloadN : 0;
    var force = Math.Max(Math.Max(Math.Abs(a[0]), Math.Abs(a[1])), Math.Abs(a[2] + source + destination - armN - payloadN));
    var moment = Math.Max(Math.Abs(a[5]), Math.Max(Math.Abs(a[3] - expectedX), Math.Abs(a[4] - expectedY)));
    if (!(force <= 1e-7 && moment <= 1e-5)) throw new InvalidDataException($"Equilibrium at {t}: {force} N, {moment} Nm");
    maxMoment = Math.Max(maxMoment, moment);
    peak = Math.Max(peak, Math.Sqrt(a[3] * a[3] + a[4] * a[4]));
    csv.WriteLine($"{t:R},{owner},{a[2]:R},{a[3]:R},{a[4]:R},{source:R},{destination:R},{force:R},{moment:R}");
}
if (!owners.SetEquals(new[] { "source", "arm", "destination" })) throw new InvalidDataException("Incomplete transfer.");
Console.WriteLine($"Aligned {samples.GetArrayLength()} samples, worst pose component {maxPose:G8}, peak pedestal moment {peak:G8} Nm, worst moment residual {maxMoment:G8} Nm");
