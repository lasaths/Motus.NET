using System.Text.Json;
using Motus.Core;
using Motus.Geometry;
using Motus.Presets;

// The steel experiment writes to a separate output directory. Default viewer inputs stay unchanged.
var steel = args.Length == 4 && args[3] == "--steel-reference";
if (args.Length != 3 && !steel) throw new ArgumentException("Expected URDF, output, pad inset and optional --steel-reference");
var ur = UrdfRobotLoader.Load(args[0]);
var links = ur.CollisionModel?.Links ?? throw new InvalidDataException("Missing arm collision meshes");
if (links.Count != 6) throw new InvalidDataException("Incomplete UR10e collision geometry");
// Motus boxes take half-extents. Export the corresponding full sizes for Three.js.
var tool = CollisionObject.Box("gripper", new Frame(0, 0, .095), .09, .05, .095);
var robot = new RobotModel(ur.Preset, new RobotCollisionModel(links, tool), ur.JointNames);
var start = new JointState(new double[] {
    -.70119853432, -1.37730962976, 1.59854280480, -1.79202950184, -Math.PI/2, -.70119853432
});
CartesianPose Target(double y) => new(new Frame(.72, y, steel ? .275 : .26, 0, -Math.Sqrt(.5), Math.Sqrt(.5), 0));
CollisionObject Station(string name, double y) =>
    CollisionObject.Box(name, new Frame(.72, y, .025), .13, .13, .025);
// Tool X closes along world Y. The IPE envelope is 600 x 55 x 100 mm in XYZ.
var block = steel
    ? CollisionObject.Box("block", new Frame(.72, -.38, .100), .300, .0275, .050)
    : CollisionObject.Box("block", new Frame(.72, -.38, .0925), .03, .03, .0425);
var scene = new CollisionScene(new[] { block, Station("source", -.38), Station("destination", .38) },
    new[] { (CollisionBodies.Attached("block"), "source"), (CollisionBodies.Attached("block"), "destination") });
EndEffectorState Width(double metres) => new(new Dictionary<string, double> { ["width"] = metres });
var open = Width(.083);
var closedWidth = steel ? .055 : .060;
var program = PickPlaceCycle.Expand(Target(-.38), Target(.38), .28, open, Width(closedWidth), block,
    setDurationSeconds: 1.2, options: new PickPlaceOptions { TouchBodies = new[] { "gripper" } });
var result = new IndustrialMotionPlanner(ur.Preset, ur.Chain).Plan(
    new MotionProgramRequest(robot, start, program, new PlanningOptions {
        CollisionScene = scene, CollisionChecker = new DiagnosticChecker(new RobotMeshCollisionChecker(robot, ur.Chain)),
        TimeStepSeconds = .02
    }) { InitialToolState = open, ReportProgress = progress => Console.WriteLine($"Stage {progress}") });
if (!result.Success) throw new InvalidOperationException(string.Join("; ", result.Errors));
var path = result.Trajectory!;
var span = path.AttachSpans.Single();
var release = span.ReleaseWorldPose ?? throw new InvalidDataException("Missing release pose");
if (steel)
{
    var expected = new[] { .72, .38, .1 };
    var actual = new[] { release.X, release.Y, release.Z };
    var error = Math.Sqrt(actual.Zip(expected, (x, y) => (x - y) * (x - y)).Sum());
    if (!double.IsFinite(error) || error > 0.001) throw new InvalidDataException($"Release centre error {error:G8} m");
    Console.WriteLine($"IPE 100: {path.Points.Count} planned points, release centre error {error:G8} m");
}
var body = span.Bodies.Single();
var points = path.Points;
var tree = ur.Tree!;
var fk = new TreeForwardKinematics(tree);
var names = tree.Links.Select(l => l.Name).ToArray();
var drivers = ur.JointNames.Append("robotiq_left_knuckle").ToArray();
var order = fk.BindDrivers(drivers);
var driverValues = new double[order.Length];
var toolIndex = tree.IndexOfLink("tool0");
var left = tree.IndexOfLink("robotiq_left_finger_tip");
var right = tree.IndexOfLink("robotiq_right_finger_tip");
double inset = double.Parse(args[2], System.Globalization.CultureInfo.InvariantCulture);
var articulated = CadCollision.Load(Path.GetDirectoryName(Path.GetFullPath(args[1]))!, tree, ur, drivers);
var pads = new[] { (CollisionBodies.RobotLink(left), block.Name), (CollisionBodies.RobotLink(right), block.Name) };
var sample = names.Select(_ => new double[16]).ToArray();
var joints = new double[7];
double Pose(double angle)
{
    joints[6] = angle;
    for (int i = 0; i < order.Length; i++) driverValues[i] = joints[order[i]];
    fk.ComputeLinkTransformsInto(driverValues, sample);
    var a = sample[left];
    var b = sample[right];
    double d = 0;
    for (int i = 3; i < 12; i += 4) d += Math.Pow(a[i] - b[i], 2);
    return Math.Sqrt(d) - inset;
}

var offset = Transforms.FromFrame(body.TcpLocalPose);
var frames = new List<object>();
var audit = new List<object>();
// Classify LIN motion by commanded displacement, independent of program indices.
var phases = new List<string>();
var target = Target(-.38).Tcp;
foreach (var segment in program)
{
    phases.Add(segment switch {
        SetToolStateSegment set => set.State.Values["width"] < open.Values["width"] ? "Close jaws" : "Release",
        LinSegment move when Math.Abs(move.Goal.Tcp.Y - target.Y) > 1e-6 => "Transfer",
        LinSegment move when move.Goal.Tcp.Z < target.Z => target.Y < 0 ? "Approach" : "Lower",
        LinSegment => target.Y < 0 ? "Lift" : "Retract",
        _ => segment.Type.ToString()
    });
    if (segment is LinSegment lin) target = lin.Goal.Tcp;
}
var transfer = points.Where(p => p.SegmentIndex is int index && phases[index] == "Transfer").ToArray();
if (transfer.Length == 0) throw new InvalidDataException("Missing carry segment");
double carry = transfer[transfer.Length / 2].TimeSeconds;
for (int i = 0; i < points.Count; i++)
{
    var b = points[i];
    var a = points[Math.Max(0, i - 1)];
    int count = Math.Max(1, (int)Math.Ceiling((b.TimeSeconds - a.TimeSeconds) * 50));
    for (int k = 1; k <= count; k++)
    {
        double t = (double)k / count;
        double time = k == count ? b.TimeSeconds : a.TimeSeconds + (b.TimeSeconds - a.TimeSeconds) * t;
        var state = TrajectorySampler.AtTime(path, time, out _);
        state.Positions.CopyTo(joints, 0);
        double width = TrajectorySampler.AtTimeToolState(path, time)?.Values["width"]
            ?? throw new InvalidDataException($"Missing jaw command at {time}");
        // Solve for jaw separation using the actual mimic joints and CAD pad faces.
        double low = 0, high = .8;
        for (int n = 0; n < 21; n++)
        {
            double mid = (low + high) / 2;
            if (Pose(mid) > width) low = mid;
            else high = mid;
        }
        double gap = Pose((low + high) / 2);
        if (Math.Abs(gap - width) > .00001)
            throw new InvalidDataException($"Unreachable jaw gap {width}, measured {gap}");
        bool held = span.IsHeldAt(time);
        var tcp = sample[toolIndex];
        var part = held ? Transforms.ToFrame(Transforms.Multiply(tcp, offset))
            : time < span.StartSeconds ? block.Pose : release;
        var workpiece = CollisionObject.Box(block.Name, part, block.ExtentX, block.ExtentY, block.ExtentZ);
        var obstacles = new CollisionScene(new[] { workpiece, scene.Objects[1], scene.Objects[2] },
            width <= closedWidth + .0001 ? pads : null);
        if (!articulated.IsCollisionFree(JointState.Wrap(joints), obstacles))
            throw new InvalidDataException($"CAD collision at {time}: {articulated.LastHit}");
        if (held && Math.Abs(gap - closedWidth) > .00001)
        {
            // The release dwell opens the pads before the detach event.
            if (b.SegmentIndex is not int si || program[si] is not SetToolStateSegment)
                throw new InvalidDataException("Open jaws during transport");
        }
        if (steel)
        {
            // The destination takes gravity at the start of jaw opening, before logical detach.
            var owner = time < span.StartSeconds ? "source" : held && (b.SegmentIndex ?? 0) < 7 ? "arm" : "destination";
            audit.Add(new { Time = time, Owner = owner, Q = joints.Take(6).ToArray(),
                Links = sample.Select(m => (double[])m.Clone()).ToArray(), Block = new[] { part.X, part.Y, part.Z } });
        }
        frames.Add(new {
            Time = time, Links = sample.Select(m => m.Select(x => (float)x).ToArray()).ToArray(),
            Block = Transforms.FromFrame(part), Held = held, GapMm = (int)Math.Round(gap*1000),
            Phase = time >= path.DurationSeconds ? "Placed" : i == 0 ? "Hover" : phases[b.SegmentIndex!.Value]
        });
    }
}
if (steel)
    File.WriteAllText(Path.ChangeExtension(args[1], ".audit.json"), JsonSerializer.Serialize(new {
        Frames = audit, Names = names, Joints = ur.JointNames, ToolToPayload = offset
    }));
File.WriteAllText(args[1], JsonSerializer.Serialize(new {
    Boxes = scene.Objects.Select(o => new {
        Name = o.Name, Size = new[] { 2*o.ExtentX, 2*o.ExtentY, 2*o.ExtentZ },
        Position = new[] { o.Pose.X, o.Pose.Y, o.Pose.Z }
    }),
    Frames = frames, Grasp = span.StartSeconds, Place = span.EndSeconds, Carry = carry, Names = names
}));

sealed class DiagnosticChecker(RobotMeshCollisionChecker inner) : ICollisionChecker
{
    public bool IsCollisionFree(JointState state, CollisionScene scene)
    {
        if (inner.IsCollisionFree(state, scene)) return true;
        foreach (var hit in inner.FindContacts(state, scene))
            Console.WriteLine($"Contact {hit.BodyA} / {hit.BodyB}");
        return false;
    }

    public bool SegmentCollisionFree(JointState from, JointState to, CollisionScene scene, double stepRadians) =>
        inner.SegmentCollisionFree(from, to, scene, stepRadians);
}
