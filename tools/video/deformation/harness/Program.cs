using System.Text.Json;
using Motus.Construction.Structures;
using Motus.Core;
using Motus.Geometry;
using Motus.Presets;

// Demo harness (not part of Motus.NET). Real solver output for the video.
var dir = AppContext.BaseDirectory;
var urdfPath = args.Length > 0 ? args[0] : "ur10e_mass.urdf";
var outPath = args.Length > 1 ? args[1] : "demo.json";

const double E = 15e9, G = 0.8e9, Rho = 700, Ro = 0.045, Wall = 0.009, StressLimit = 40e6;
var sec = FrameSection.Tube(E, G, Rho, Ro, Wall);
double W = 3.0, Dp = 2.0, H = 2.4;
var nodes = new[]
{
    new FrameNode("F1", 0, 0, 0), new FrameNode("F2", W, 0, 0), new FrameNode("F3", W, Dp, 0), new FrameNode("F4", 0, Dp, 0),
    new FrameNode("T1", 0, 0, H), new FrameNode("T2", W, 0, H), new FrameNode("T3", W, Dp, H), new FrameNode("T4", 0, Dp, H),
};
var members = new[]
{
    new FrameMember("P1", "F1", "T1", sec), new FrameMember("P2", "F2", "T2", sec),
    new FrameMember("P3", "F3", "T3", sec), new FrameMember("P4", "F4", "T4", sec),
    new FrameMember("B3", "T2", "T3", sec), new FrameMember("B4", "T4", "T1", sec),
    new FrameMember("B2", "T3", "T4", sec), new FrameMember("B1", "T1", "T2", sec),
};
var supports = new[] { "F1", "F2", "F3", "F4" }.Select(n => new FrameSupport(n)).ToArray();
var model = new FrameModel(nodes, members, supports, (0, 0, -9.81), 10);
var stages = new[]
{
    new AssemblyStage("posts and side beams", new[] { "P1", "P2", "P3", "P4", "B3", "B4" }),
    new AssemblyStage("back beam", new[] { "B2" }),
    new AssemblyStage("front beam", new[] { "B1" }),
};
var staged = StagedFrame.Prepare(model, stages, StagingMode.Accumulate);
if (staged.Status != FrameStatus.Success) throw new Exception(staged.Note);

var tree = UrdfRobotLoader.LoadTree(urdfPath);
var fk = new TreeForwardKinematics(tree);
var masses = LinkMass.FromTree(tree).ToList();
const double PayloadKg = 4.0;
masses.Add(new LinkMass("tool0", PayloadKg, 0, 0, 0.10)); // carried element at the tool
masses.Add(new LinkMass("base_link", 0)); // a frame without a body
var robotMass = masses.Sum(m => m.MassKg);
var mount = Transforms.Multiply(Transforms.Identity(), new double[] { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, Ro, 0, 0, 0, 1 });
var attach = new RobotAttachment("B1", 0.5, mount);

double[][] keys =
{
    new[] { -1.57, -2.2, 1.9, -1.3, -1.57, 0.0 },
    new[] { -1.57, -0.25, 0.15, -1.5, -1.57, 0.0 },
    new[] { 0.0, -0.25, 0.15, -1.5, -1.57, 0.0 },
    new[] { 1.57, -0.9, 1.4, -2.1, -1.57, 0.0 },
};
const int PerLeg = 30;
var path = new List<IReadOnlyList<double>>();
for (var k = 0; k + 1 < keys.Length; k++)
    for (var i = 0; i < PerLeg; i++)
    {
        var a = (double)i / PerLeg;
        var s = 0.5 - 0.5 * Math.Cos(Math.PI * a);
        path.Add(keys[k].Zip(keys[k + 1], (x, y) => x + s * (y - x)).ToArray());
    }
path.Add(keys[^1]);

var frame = staged.Stage(stages.Length - 1);
var opts = new TrajectoryCheckOptions { Coupling = new CouplingOptions { MaxStressPa = StressLimit }, TcpLink = "tool0" };
var report = StructureTrajectoryValidator.Validate(frame, fk, masses, path, attach, opts);

const int Seg = 20;
double[] Pt(double[] m) => new[] { m[3], m[7], m[11] };
object MemberGeom(PreparedFrame f, FrameSolution sol, string id) =>
    Enumerable.Range(0, Seg + 1).Select(k =>
    {
        var p = f.EvaluateMember(sol, id, (double)k / Seg);
        return new[] { p.Displacement.X, p.Displacement.Y, p.Displacement.Z };
    }).ToArray();

// Stress indicator along each member from the end forces and the member loads (independent of the solver's own
// sampling; the maximum is compared with FrameSolution.MaxStressPa below).
double[] MemberUtil(PreparedFrame f, FrameSolution sol, string id, (double T, double[] F, double[] M)? point)
{
    var refFrame = f.EvaluateMember(sol, id, 0).ReferenceFrame;
    double[] ex = { refFrame[0], refFrame[4], refFrame[8] }, ey = { refFrame[1], refFrame[5], refFrame[9] }, ez = { refFrame[2], refFrame[6], refFrame[10] };
    double Dot(double[] a, double[] b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    double[] Loc(double[] v) => new[] { Dot(ex, v), Dot(ey, v), Dot(ez, v) };
    var mem = members.First(m => m.Id == id);
    var na = nodes.First(n => n.Id == mem.NodeA); var nb = nodes.First(n => n.Id == mem.NodeB);
    var L = Math.Sqrt(Math.Pow(nb.X - na.X, 2) + Math.Pow(nb.Y - na.Y, 2) + Math.Pow(nb.Z - na.Z, 2));
    var q = Loc(new[] { 0, 0, -9.81 * sec.MassPerMetre });
    var ends = sol.EndForces(id).EndA;
    var u = new double[Seg + 1];
    for (var k = 0; k <= Seg; k++)
    foreach (var incl in new[] { false, true })
    {
        var x = L * k / Seg;
        double fx = ends[0], fy = ends[1], fz = ends[2], my = ends[4] + x * ends[2], mz = ends[5] - x * ends[1];
        fx += q[0] * x; fy += q[1] * x; fz += q[2] * x; var dd = -x / 2; my += -dd * q[2] * x; mz += dd * q[1] * x;
        if (point is { } pl && (pl.T * L < x - 1e-12 || (incl && pl.T * L <= x + 1e-12)))
        {
            var fl = Loc(pl.F); var ml = Loc(pl.M); var d = pl.T * L - x;
            fx += fl[0]; fy += fl[1]; fz += fl[2]; my += ml[1] - d * fl[2]; mz += ml[2] + d * fl[1];
        }
        var sigma = Math.Abs(fx) / sec.AreaM2 + Math.Abs(my) / sec.Wy + Math.Abs(mz) / sec.Wz;
        u[k] = Math.Max(u[k], sigma / StressLimit);
    }
    return u;
}

var refGeom = members.ToDictionary(m => m.Id, m => Enumerable.Range(0, Seg + 1).Select(k =>
{
    var a = nodes.First(n => n.Id == m.NodeA); var b = nodes.First(n => n.Id == m.NodeB); var t = (double)k / Seg;
    return new[] { a.X + t * (b.X - a.X), a.Y + t * (b.Y - a.Y), a.Z + t * (b.Z - a.Z) };
}).ToArray());

var stageOut = new List<object>();
for (var k = 0; k < stages.Length; k++)
{
    var sf = staged.Stage(k); var st = staged.StateAfter(k);
    var active = stages.Take(k + 1).SelectMany(s => s.AddedMembers).ToList();
    stageOut.Add(new
    {
        name = stages[k].Name,
        members = active,
        disp = active.ToDictionary(id => id, id => MemberGeom(sf, st, id)),
        util = active.ToDictionary(id => id, id => MemberUtil(sf, st, id, null)),
        maxDeflMm = st.MaxTranslationM * 1000,
        maxUtil = st.MaxStressPa / StressLimit,
    });
}

var mats = new double[tree.Links.Count][];
for (var i = 0; i < mats.Length; i++) mats[i] = new double[16];
var chain = new[] { "base_link_inertia", "shoulder_link", "upper_arm_link", "forearm_link", "wrist_1_link", "wrist_2_link", "wrist_3_link", "tool0" };
var chainIdx = chain.Select(tree.IndexOfLink).ToArray();
var samples = new List<object>();
double worstUtilCheck = 0;
for (var i = 0; i < path.Count; i++)
{
    var r = StructureMountedRobot.Evaluate(frame, fk, masses, path[i], attach, opts.Coupling);
    if (r.Status != FrameStatus.Success) throw new Exception($"sample {i}: {r.Status}");
    var sol = r.Solution!;
    var at = r.Attachment!;
    var baseRef = Transforms.Multiply(at.ReferenceFrame, mount);
    fk.ComputeLinkTransformsInto(path[i], mats);
    var rigid = chainIdx.Select(li => Pt(Transforms.Multiply(baseRef, mats[li]))).ToArray();
    var tool = Transforms.Multiply(baseRef, mats[chainIdx[^1]]);
    var point = (0.5, new[] { r.Force.X, r.Force.Y, r.Force.Z }, new[] { r.Moment.X, r.Moment.Y, r.Moment.Z });
    var util = members.ToDictionary(m => m.Id, m => MemberUtil(frame, sol, m.Id, m.Id == "B1" ? point : null));
    var maxU = util.Values.SelectMany(v => v).Max();
    worstUtilCheck = Math.Max(worstUtilCheck, Math.Abs(maxU - sol.MaxStressPa / StressLimit) / (sol.MaxStressPa / StressLimit));
    var s = report.Samples[i];
    samples.Add(new
    {
        q = path[i],
        disp = members.ToDictionary(m => m.Id, m => MemberGeom(frame, sol, m.Id)),
        util,
        attachRef = Pt(at.ReferenceFrame),
        attachDisp = new[] { at.Displacement.X, at.Displacement.Y, at.Displacement.Z },
        attachRot = new[] { at.Rotation.X, at.Rotation.Y, at.Rotation.Z },
        links = rigid,
        toolAxes = new[] { new[] { tool[0], tool[4], tool[8] }, new[] { tool[1], tool[5], tool[9] }, new[] { tool[2], tool[6], tool[10] } },
        maxDeflMm = sol.MaxTranslationM * 1000,
        maxUtil = sol.MaxStressPa / StressLimit,
        utilMember = sol.MaxStressMember,
        tcpDriftMm = s.TcpDriftM * 1000,
        tcpDriftMrad = s.TcpDriftRad * 1000,
        baseDispMm = Math.Sqrt(at.Displacement.X * at.Displacement.X + at.Displacement.Y * at.Displacement.Y + at.Displacement.Z * at.Displacement.Z) * 1000,
        gripForce = new[] { r.Force.X, r.Force.Y, r.Force.Z },
        gripMoment = new[] { r.Moment.X, r.Moment.Y, r.Moment.Z },
        reactions = supports.ToDictionary(sp => sp.NodeId, sp => sol.Reactions[sp.NodeId]),
        iterations = r.Iterations,
    });
}

// Planner check with a deflection limit between the lightest and the heaviest posture.
var defl = report.Samples.Select(s => s.MaxTranslationM).ToArray();
var limitM = Math.Round((defl.Min() + 0.6 * (defl.Max() - defl.Min())) * 1e5) / 1e5;
var limited = StructureTrajectoryValidator.Validate(frame, fk, masses, path, attach,
    opts with { Coupling = opts.Coupling with { MaxTranslationM = limitM } });
var robot = new RobotModel(new RobotPreset { AxisCount = 6, JointLimits = Enumerable.Range(0, 6).Select(_ => new JointLimit(-6.3, 6.3)).ToArray() });
PlanningResult Plan(ICollisionChecker c) => new JointLinearPlanner().Plan(new PlanningRequest(robot, new JointState(keys[0]), new JointState(keys[2]),
    new PlanningOptions { CollisionChecker = c, CollisionScene = new CollisionScene(), MaxJointStepRadians = 0.05 }));
var free = new AlwaysFree();
var planOpen = Plan(new StructuralFeasibilityChecker(free, frame, fk, masses, attach, opts));
var limitedChecker = new StructuralFeasibilityChecker(free, frame, fk, masses, attach,
    opts with { Coupling = opts.Coupling with { MaxTranslationM = limitM } });
var planLimited = Plan(limitedChecker);

if (!report.AllValid || limited.AllValid || !planOpen.Success || planLimited.Success ||
    limitedChecker.StructuralRejects == 0)
    throw new InvalidOperationException($"Unexpected structural pilot results. Open path {report.AllValid}, limited path {limited.AllValid}, open plan {planOpen.Success}, limited plan {planLimited.Success}, rejects {limitedChecker.StructuralRejects}");

var json = new
{
    note = "Experimental sampled quasi-static analysis. SI inputs, displacement display in mm. Collision checking disabled for this structural example.",
    section = new { outerDiameterMm = Ro * 2000, wallMm = Wall * 1000, youngGPa = E / 1e9, shearGPa = G / 1e9, density = Rho, stressLimitMPa = StressLimit / 1e6 },
    robot = new { name = "UR10e", massKg = robotMass, payloadKg = PayloadKg, attachMember = "B1", attachT = 0.5 },
    members = members.Select(m => new { id = m.Id, a = m.NodeA, b = m.NodeB }),
    refGeom,
    stages = stageOut,
    samples,
    legs = new[] { "reach out (torsion)", "swing along the beam", "place inside the frame" },
    perLeg = PerLeg,
    limit = new
    {
        maxDeflMm = limitM * 1000,
        valid = limited.Samples.Select(s => s.Valid).ToArray(),
        firstFailure = limited.FirstFailure,
        plannerOpenSuccess = planOpen.Success,
        plannerLimitedSuccess = planLimited.Success,
        plannerLimitedFailure = limitedChecker.LastFailure,
        plannerGoalSample = 2 * PerLeg,
    },
    utilCheckMaxRelDiff = worstUtilCheck,
};
File.WriteAllText(outPath, JsonSerializer.Serialize(json));
Console.WriteLine($"robot {robotMass:F2} kg, samples {path.Count}, valid(all, stress) {report.AllValid}");
Console.WriteLine($"stages maxDefl mm: {string.Join(", ", stageOut.Select(s => ((dynamic)s).maxDeflMm.ToString("F3")))}");
Console.WriteLine($"path maxDefl mm {defl.Min() * 1000:F3}..{defl.Max() * 1000:F3}; maxUtil {report.Samples.Min(s => s.Utilisation):F3}..{report.PeakUtilisation:F3}; tcp drift mm {report.Samples.Min(s => s.TcpDriftM) * 1000:F2}..{report.Samples.Max(s => s.TcpDriftM) * 1000:F2}");
Console.WriteLine($"limit {limitM * 1000:F1} mm: first failure {limited.FirstFailure}, failing {limited.Samples.Count(s => !s.Valid)}; planner open {planOpen.Success}, limited {planLimited.Success} ({limitedChecker.LastFailure})");
Console.WriteLine($"util check rel diff {worstUtilCheck:E2}");

sealed class AlwaysFree : ICollisionChecker { public bool IsCollisionFree(JointState state, CollisionScene scene) => true; }
