using System.Security.Cryptography;
using System.Text.Json;
using BenchmarkDotNet.Attributes;
using Motus.Construction;
using Motus.Geometry;

namespace Motus.Benchmarks;

/// <summary>Plan the first two members on the shipped Warren fixture; no embedded plan or replay cache.</summary>
[MemoryDiagnoser]
public class WarrenTwoMemberBenchmarks
{
    private string _urdfPath = null!;
    private BambooTrussPlanner _planner = null!;

    [GlobalSetup]
    public void Setup()
    {
        var root = new DirectoryInfo(AppContext.BaseDirectory);
        while (root is not null)
        {
            var candidate = Path.Combine(root.FullName, "tests", "fixtures", "bamboo_icd", "bamboo_icd.urdf");
            if (File.Exists(candidate)) { _urdfPath = candidate; break; }
            root = root.Parent;
        }
        if (root is null) throw new DirectoryNotFoundException("tests/fixtures/bamboo_icd not found.");
        RobotMeshCollisionChecker.BoxPrefilter = false;
    }

    [IterationSetup]
    public void Prepare()
    {
        var cell = BambooIcdCell.LoadFile(_urdfPath, BambooTrussLayout.StrutLength);
        BambooTrussLayout.Configure(cell);
        _planner = new BambooTrussPlanner(cell) { VerifyWorkers = 1 };
    }

    [Benchmark]
    public int PlanTwoMembers()
    {
        if (!_planner.Start()) throw new InvalidOperationException("Could not plan the Warren starting pose.");
        var built = 0;
        foreach (var member in BambooTrussLayout.Members)
        {
            if (built == 2) break;
            var checkpoint = _planner.SaveDeep();
            if (_planner.BuildMember(member)) built++;
            else _planner.RollbackDeep(checkpoint);
        }
        if (built != 2) throw new InvalidOperationException("Warren benchmark requires two completed members.");
        return _planner.Checks;
    }

    // Called outside the timed interval when comparing before/after results on the same platform.
    public string PlanFingerprint() => Convert.ToHexString(SHA256.HashData(JsonSerializer.SerializeToUtf8Bytes(_planner.Keys)));
}
