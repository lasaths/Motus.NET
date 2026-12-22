using System.Text.Json;
using System.Text.RegularExpressions;
using Xunit;

namespace Motus.Core.Tests;

public sealed class StructuralViewerExamplesTests
{
    private static string ExamplesDir()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null && !Directory.Exists(Path.Combine(dir.FullName, "src", "Motus.Viewer", "wwwroot", "examples")))
            dir = dir.Parent;
        Assert.NotNull(dir);
        return Path.Combine(dir!.FullName, "src", "Motus.Viewer", "wwwroot", "examples");
    }

    [Fact]
    public void ManifestAndAllPreplannedScenes_AreValidAndZeroCollisionVerified()
    {
        var root = ExamplesDir();
        var manifestPath = Path.Combine(root, "preplanned", "manifest.json");
        Assert.True(File.Exists(manifestPath), "Missing preplanned/manifest.json");

        using var manifestDoc = JsonDocument.Parse(File.ReadAllText(manifestPath));
        var entries = manifestDoc.RootElement.EnumerateArray().ToList();
        Assert.True(entries.Count >= 3, $"Expected at least 3 structural examples, found {entries.Count}");
        Assert.Contains(entries, e => e.GetProperty("id").GetString() == "portal-frame-place");
        Assert.Contains(entries, e => e.GetProperty("id").GetString() == "warren-truss");
        Assert.Contains(entries, e => e.GetProperty("id").GetString() == "bamboo-bay-place");

        var phaseRx = new Regex(@"^\[\d+/\d+\]\s+[^·]+·", RegexOptions.Compiled);

        foreach (var entry in entries)
        {
            var id = entry.GetProperty("id").GetString()!;
            var file = entry.GetProperty("file").GetString()!;
            var scenePath = Path.Combine(root, file.Replace('/', Path.DirectorySeparatorChar));
            Assert.True(File.Exists(scenePath), $"Missing scene file {file}");

            using var doc = JsonDocument.Parse(File.ReadAllText(scenePath));
            var r = doc.RootElement;
            var timeline = r.GetProperty("timeline").EnumerateArray().ToList();
            var frames = r.GetProperty("uniqueFrames").EnumerateArray().ToList();
            Assert.True(timeline.Count > 10, $"{id}: expected >10 timeline frames");
            Assert.True(frames.Count > 10, $"{id}: expected >10 uniqueFrames");
            Assert.True(r.GetProperty("meshes").GetArrayLength() > 0, $"{id}: missing robot meshes");

            foreach (var fr in frames)
            {
                var pl = fr.GetProperty("phaseLabel").GetString() ?? "";
                Assert.True(phaseRx.IsMatch(pl), $"{id}: phaseLabel '{pl}' must match '[k/N] Task · detail'");
            }

            var st = r.GetProperty("structural");
            Assert.True(st.GetProperty("minElementClearanceMm").GetDouble() > 0.0, $"{id}: element clearance must be > 0");

            if (id == "portal-frame-place")
            {
                Assert.True(st.GetProperty("minRobotClearanceMm").GetDouble() > 0.0, "portal-frame-place: robot clearance must be > 0");
                Assert.True(st.GetProperty("totalReactionN").GetDouble() > 0.0, "portal-frame-place: FEA reaction must be > 0");
                var elems = r.GetProperty("staticElements").EnumerateArray().ToList();
                Assert.Contains(elems, e =>
                    e.TryGetProperty("targetHighlight", out var th) && th.GetBoolean() &&
                    e.TryGetProperty("finalMatrix", out var fm) && fm.GetArrayLength() == 16);
            }
            else if (id == "warren-truss")
            {
                Assert.True(st.GetProperty("minRobotClearanceMm").GetDouble() > 0.0, "warren-truss: robot pit clearance must be > 0");
                // Frame 0 must have outline-only missing members parked below -100
                var f0Rods = frames[0].GetProperty("rods");
                var missingCount = f0Rods.EnumerateObject().Count(p => p.Value.GetProperty("pt")[2].GetDouble() < -100.0);
                Assert.True(missingCount >= 6, $"warren-truss: expected outline-only missing members at frame 0, got {missingCount}");
            }
        }
    }
}
