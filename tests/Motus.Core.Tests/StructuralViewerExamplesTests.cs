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
        Assert.True(entries.Count >= 4, $"Expected at least 4 structural examples, found {entries.Count}");
        Assert.Contains(entries, e => e.GetProperty("id").GetString() == "portal-frame-place");
        Assert.Contains(entries, e => e.GetProperty("id").GetString() == "warren-truss");
        Assert.Contains(entries, e => e.GetProperty("id").GetString() == "pinned-beam-sweep");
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
                Assert.True(r.TryGetProperty("cadBundle", out var cb) && cb.GetProperty("binary").GetString()!.Contains("ur10e-data/links.bin"));
                Assert.Equal(17, frames[0].GetProperty("links").EnumerateObject().Count());
                var elems = r.GetProperty("staticElements").EnumerateArray().ToList();
                Assert.Contains(elems, e =>
                    e.TryGetProperty("targetHighlight", out var th) && th.GetBoolean() &&
                    e.TryGetProperty("finalMatrix", out var fm) && fm.GetArrayLength() == 16);
            }
            else if (id == "warren-truss")
            {
                Assert.True(st.GetProperty("minRobotClearanceMm").GetDouble() > 0.0, "warren-truss: robot pit clearance must be > 0");
                Assert.True(st.GetProperty("peakDisplacementMm").GetDouble() > 0.1, "warren-truss: expected real solved peak displacement > 0.1 mm");
                Assert.Equal(3, r.GetProperty("props").GetArrayLength());
                Assert.True(r.GetProperty("staticElements").GetArrayLength() >= 10, "warren-truss: expected 3D pit, abutments, hubs, and feed rack");
                var f0Rods = frames[0].GetProperty("rods");
                var missingCount = f0Rods.EnumerateObject().Count(p => p.Value.GetProperty("pt")[2].GetDouble() < -100.0);
                Assert.True(missingCount >= 6, $"warren-truss: expected outline-only missing members at frame 0, got {missingCount}");
            }
            else if (id == "pinned-beam-sweep")
            {
                Assert.True(st.GetProperty("minRobotClearanceMm").GetDouble() > 0.0, "pinned-beam-sweep: robot clearance must be > 0");
                Assert.True(st.GetProperty("peakDisplacementMm").GetDouble() > 0.5, "pinned-beam-sweep: expected real solved beam deflection > 0.5 mm");
                Assert.Equal(1, r.GetProperty("deformableBeams").GetArrayLength());
                Assert.Equal(25, frames[0].GetProperty("deformedBeams").GetProperty("pinned_beam").GetArrayLength());
            }
        }
    }
}
