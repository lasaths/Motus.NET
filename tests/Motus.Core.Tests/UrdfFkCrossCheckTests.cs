namespace Motus.Core.Tests;

public class UrdfFkCrossCheckTests
{
  private static string RepoRoot =>
    Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "..", ".."));

  [Fact]
  public void UrdfFk_MatchesUrdfLoader_Reference()
  {
    // Quarantined unless the JS reference is installed (npm ci --prefix tools/urdf-viewer): without node_modules the
    // urdf-loader reference cannot run. MOTUS_REQUIRE_URDF_FK=1 makes it mandatory.
    var modules = Path.Combine(RepoRoot, "tools", "urdf-viewer", "node_modules");
    if (!Directory.Exists(modules) && Environment.GetEnvironmentVariable("MOTUS_REQUIRE_URDF_FK") != "1")
      return;
    if (!NodeAvailable())
    {
      Assert.Fail("Node.js is required for URDF FK cross-check. Install Node 22+ and run: npm ci --prefix tools/urdf-viewer");
    }

    var report = ViewerReportGenerator.Build(RepoRoot);
    Assert.Equal(0, report.Summary.Failed);
    Assert.Equal(0, report.Summary.PlanningFailed);
    Assert.True(report.Summary.Total > 0);
    Assert.True(report.Summary.ViewerCases >= 12, "Expected multi-point FK suites for viewer fixtures");
    Assert.True(report.Summary.PlanningScenarios >= 2, "Expected RRT planning scenarios for viewer fixtures");
    // RRT sample times and intermediate waypoints vary. Compare case identity and verdicts.
    static string[] Outcomes(ViewerReportGenerator.ViewerReport value) =>
        value.Fixtures.SelectMany(f => f.Value.Cases.Select(c => $"{f.Key}/fk/{c.Id}/{c.Passed}")
            .Concat(f.Value.Scenarios.Select(s => $"{f.Key}/plan/{s.Id}/{s.Passed}")))
            .Order(StringComparer.Ordinal).ToArray();
    if (Environment.GetEnvironmentVariable("MOTUS_UPDATE_VIEWER_REPORT") != "1")
    {
      var expected = System.Text.Json.JsonSerializer.Deserialize<ViewerReportGenerator.ViewerReport>(
          File.ReadAllText(ViewerReportGenerator.ReportPath(RepoRoot)),
          new System.Text.Json.JsonSerializerOptions { PropertyNameCaseInsensitive = true });
      Assert.Equal(Outcomes(expected!), Outcomes(report));
    }
    ViewerReportGenerator.Write(RepoRoot, report);
  }

  private static bool NodeAvailable()
  {
    try
    {
      using var p = System.Diagnostics.Process.Start(new System.Diagnostics.ProcessStartInfo("node", "--version")
      {
        RedirectStandardOutput = true,
        UseShellExecute = false,
        CreateNoWindow = true,
      });
      return p?.WaitForExit(5000) == true && p.ExitCode == 0;
    }
    catch
    {
      return false;
    }
  }
}
