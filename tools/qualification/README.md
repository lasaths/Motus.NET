# Candidate checks

Run from the Motus.NET root. Supply the output directory from the Bambino core tests built against the released 2.4.0 packages. Keep that build intact while testing the candidate.

```powershell
$out = Resolve-Path ../Motus.Bambino/tests/Motus.Bambino.Tests/bin/Release/net8.0
dotnet run -c Release --project tools/qualification -- "$out/Motus.Bambino.dll"
pwsh -NoProfile -File tools/qualification/Collision.ps1 -BambinoTestOutput $out
```

The first command exercises an existing constructor call in the binary and measures grip solves. The second runs in a fresh PowerShell 7.4+ process and loads all assemblies from the supplied directory, including the robot fixture. To measure candidate collision code, repeat the second command with a separate candidate test build. Compare hit sets and verdicts before interpreting timings. Run the shipped-plan replay suite separately.
