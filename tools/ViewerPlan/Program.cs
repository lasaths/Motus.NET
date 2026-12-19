using System.Text.Json;
using Motus.Core;
using Motus.Geometry;
using Motus.Presets;

var ur = UrdfRobotLoader.Load(args[0]);
var links = ur.CollisionModel?.Links ?? throw new InvalidDataException("Missing arm collision meshes");
if (links.Count < 7) throw new InvalidDataException("Incomplete UR10e collision geometry");
var tool = CollisionObject.Box("gripper", new Frame(0, 0, .095), .18, .10, .19);
var robot = new RobotModel(ur.Preset, new RobotCollisionModel(links, tool), ur.JointNames);
var start = new JointState(new double[] {
    -.70119853432, -1.37730962976, 1.59854280480, -1.79202950184, -Math.PI/2, -.70119853432
});
CartesianPose Target(double y) => new(new Frame(.72, y, .26, 0, -Math.Sqrt(.5), Math.Sqrt(.5), 0));
CollisionObject Station(string name, double y) =>
    CollisionObject.Box(name, new Frame(.72, y, .025), .26, .26, .05);
var block = CollisionObject.Box("block", new Frame(.72, -.38, .0925), .06, .06, .085);
var scene = new CollisionScene(new[] { block, Station("source", -.38), Station("destination", .38) },
    new[] { (CollisionBodies.Attached("block"), "source"), (CollisionBodies.Attached("block"), "destination") });
EndEffectorState Width(double metres) => new(new Dictionary<string, double> { ["width"] = metres });
var open = Width(.083);
var program = PickPlaceCycle.Expand(Target(-.38), Target(.38), .28, open, Width(.060), block,
    setDurationSeconds: 1.2, options: new PickPlaceOptions { TouchBodies = new[] { "gripper" } });
var result = new IndustrialMotionPlanner(ur.Preset, ur.Chain).Plan(
    new MotionProgramRequest(robot, start, program, new PlanningOptions {
        CollisionScene = scene, CollisionChecker = CollisionCheckerFactory.Create(robot, ur.Chain),
        TimeStepSeconds = .02
    }) { InitialToolState = open });
if (!result.Success) throw new InvalidOperationException(string.Join("; ", result.Errors));
var path = result.Trajectory!;
var span = path.AttachSpans.Single();
var release = span.ReleaseWorldPose ?? throw new InvalidDataException("Missing release pose");
var points = path.Points.Select(p => new {
    Time = p.TimeSeconds, Q = p.JointState.Positions, Segment = p.SegmentIndex ?? 0,
    Width = p.ToolState?.GetValueOrDefault("width") ?? .083
}).ToArray();
foreach (var group in points.GroupBy(p => p.Segment))
    Console.WriteLine($"Segment {group.Key}: {group.Count()} points through {group.Last().Time}s, width {group.Last().Width}");
File.WriteAllText(args[1], JsonSerializer.Serialize(new {
    Points = points, Grasp = span.StartSeconds, Place = span.EndSeconds,
    Release = new[] { release.X, release.Y, release.Z }, Names = ur.JointNames
}));
