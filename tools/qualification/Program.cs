using System.Diagnostics;
using System.Reflection;
using Motus.Construction.Structures;
using Motus.Geometry;

// Use an already compiled 2.4 consumer. Rebuilding it against the candidate would hide ABI errors.
if (args.Length != 1) throw new ArgumentException("Supply the path to Motus.Bambino.dll built with Motus 2.4.");
var consumer = Assembly.LoadFrom(Path.GetFullPath(args[0]));
var reference = consumer.GetReferencedAssemblies().Single(a => a.Name == "Motus.Geometry");
if (reference.Version != new Version(2, 4, 0, 0)) throw new InvalidOperationException(reference.FullName);
var ensure = consumer.GetType("Motus.Bambino.MainGripperParams", true)!
    .GetMethod("EnsureLink", BindingFlags.Static | BindingFlags.NonPublic)
    ?? throw new MissingMethodException("MainGripperParams.EnsureLink");
var links = new List<KinematicLink>();
ensure.Invoke(null, [links, "sample"]);
if (links.Single().Name != "sample") throw new InvalidOperationException("Consumer link mismatch");
Console.WriteLine($"Legacy consumer passed with {typeof(KinematicLink).Assembly.FullName}");

var body = new TreeForwardKinematics(new KinematicTree("body", [new KinematicLink("body")], [], 0, []));
LinkMass[] masses = [new("body", 4, 0.1, 0.05, 0)];
foreach (var count in new[] { 1, 2, 4 })
{
    var indices = Enumerable.Range(0, count).ToArray();
    var section = FrameSection.Tube(12e9, 4.6e9, 700, 0.03, 0.005);
    var model = new FrameModel(
        indices.SelectMany(i => new[] { new FrameNode($"S{i}", 0, i * .2, 0), new FrameNode($"T{i}", 1, i * .2, 0) }).ToArray(),
        indices.Select(i => new FrameMember($"C{i}", $"S{i}", $"T{i}", section)).ToArray(),
        indices.Select(i => new FrameSupport($"S{i}")).ToArray(), (0, 0, -9.81), 8);
    var frame = PreparedFrame.Prepare(model);
    var grips = indices.Select(i =>
    {
        var transform = Transforms.Identity();
        transform[7] = .2 * i;
        return new RobotGrip($"C{i}", 1, "body", transform);
    }).ToArray();
    double[] ms = new double[50];
    long bytes = 0;
    int iterations = 0;
    double cold = 0;
    for (int i = -5; i < ms.Length; i++)
    {
        var before = GC.GetAllocatedBytesForCurrentThread();
        var start = Stopwatch.GetTimestamp();
        var result = StructureMountedRobot.EvaluateGrips(frame, body, masses, [], grips);
        var elapsed = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
        var allocated = GC.GetAllocatedBytesForCurrentThread() - before;
        if (result.Status != FrameStatus.Success || !result.WithinLimits ||
            !(Math.Abs(result.GripLoads.Sum(g => g.Force.Z) + 4 * 9.81) < 1e-6))
            throw new InvalidOperationException(string.Join(", ", result.Diagnostics));
        if (i == -5) cold = elapsed;
        if (i < 0) continue;
        ms[i] = elapsed;
        bytes += allocated;
        iterations += result.Iterations;
    }
    Array.Sort(ms);
    Console.WriteLine($"{count} grips, first {cold:F3} ms, median {(ms[24]+ms[25])/2:F3} ms, p95 {ms[47]:F3} ms, {bytes/ms.Length} bytes/query, {iterations} iterations over {ms.Length} queries");
}
