# Structural engineering API

The [architecture decision](../adr/0005-structural-design-boundaries.md) defines the module boundaries.
The [analysis guide](../structural-analysis.md) derives the element equations, staging method and robot equilibrium.

## Worked example

A 2 m cantilever carries its own weight and a 100 N downward tip load.
The study compares the same section at two orientations and a heavier alternative.
The limits are illustrative project inputs.
Use a writable output directory for the SVG.

```csharp
using Motus.Construction.Structures;

var steel = ElasticMaterial.StructuralSteel;
var model = new FrameModel(
    new[] { new FrameNode("A", 0, 0, 0), new FrameNode("B", 2, 0, 0) },
    new[] { new FrameMember("AB", "A", "B", EuropeanSections.IPE100.WithMaterial(steel)) },
    new[] { new FrameSupport("A") }, (0, -9.81, 0))
    { Storage = MatrixStorage.Sparse };

SectionCandidate Option(string name, SectionProfile section, double roll) =>
    new(name, new[] { new SectionChoice("AB", steel, section, roll) });

var options = new[]
{
    Option("IPE weak", EuropeanSections.IPE100, 0),
    Option("IPE strong", EuropeanSections.IPE100, Math.PI / 2),
    Option("HEA strong", EuropeanSections.HEA100, Math.PI / 2)
};
var stages = new[] { new AssemblyStage("Install", new[] { "AB" }) };
var load = new StageLoad(0, "Tip", new[] { new MemberWrench("AB", 1, 0, -100, 0) });
var limits = new DesignCriteria(MaxTranslationM: 0.005, SpanDivisor: 300);
var study = SectionSearch.Run(model, stages, options, new[] { load }, limits, workers: 2);
foreach (var design in study.Results)
    foreach (var c in design.Checks)
        Console.WriteLine($"{design.Id} {c.Stage} {c.Name} {c.Check.Criterion} {c.Check.Status}");

if (study.Best is { } winner)
{
    var frame = StagedFrame.Prepare(winner.Model, stages).Stage(load.Stage);
    var solution = frame.Solve(load.Loads);
    var peaks = frame.EvaluateMemberPeaks(solution, "AB");
    Console.WriteLine($"Translation bound {peaks.TranslationM.UpperBound:G6} m");
    Console.WriteLine($"Sample {peaks.TranslationM.SampleValue:G6} m at x/L = {peaks.TranslationM.Position:G6}");
    File.WriteAllText("cantilever.svg", FrameSvg.Render(solution, amplification: 100));
}
```

## Interpretation

The x axis points from A to B.
The zero-roll local y axis is the projection of global Y onto the transverse plane, with global X used when the absolute Y component of local x reaches 0.9.
Positive roll follows the right-hand rule about local x.
For a horizontal member along global X, vertical Y loading at zero roll bends about local z.
A quarter turn engages the larger IPE second moment about local y.
Member connection directions and member-relative mount transforms rotate with the section.
To keep a robot at a fixed world pose, recompute its mount for each orientation.

The dashed line is the reference centreline.
Colour indicates the larger sampled endpoint translation on each plotted segment, relative to the calculated peak.
The legend gives percentages and the header gives physical millimetres.
The SVG is an oblique projection and magnifies displacements only.
It cannot establish clearances, display actual flange geometry or resolve geometry parallel to the viewing direction.

## Member extrema

Call `EvaluateMemberPeaks` on the frame that produced the solution.
Translation and chord deviation are in metres. Rotation is in radians.
Each field has its own governing location. `Position` is the fraction from
member end A of the largest evaluated sample. Use `UpperBound` for limit checks.
The difference from `SampleValue` measures the remaining magnitude interval.
Flat fields can have many valid locations.

The solver splits each element at point loads and bounds polynomial fields
with Bernstein control points. Recursive subdivision stops within 10⁻¹² in
the field's SI unit or at depth 20. The upper bound survives the depth cap.
This bounds the interpolated model. It does not bound modelling error or
the uncertainty in the peak location.

## Verification criteria

- `MaxTranslationM` limits the absolute first-order translation magnitude, including rigid movement of a member with the surrounding frame.
- `SpanDivisor` limits each member's first-order displacement relative to its displaced end chord at matching axial parameters. The reference length excludes rigid offsets. This three-dimensional norm includes axial variation. A rigidly rotating cantilever can exhibit large tip travel with little chord deviation. Keep an absolute limit for that case.
- `MaxRotationRad`, `MaxStressPa` and `MaxShearPa` specify independent elastic limits. The shear formula requires circular section properties.
- The bamboo adapter accepts `SpanDivisor` and `Storage` through `BambooFrameStability.Settings`. A span check remains first-order even when second-order global drift is enabled. The general trajectory utilisation includes the chord ratio. The bamboo optimiser enforces it as a hard constraint only.
- An empty criteria set produces `InsufficientData`. Requested Eurocode resistance produces `Unsupported`. A failed stage or robot query prevents selection. Invalid input throws. Only explicit passes are eligible.

## Section study contract

Each candidate replaces the section and roll of named members.
Omitted members retain their original definitions.
Stages are zero-based and must install every member once.
The study checks permanent weight at every stage and each specified load case separately on top of that state.
Put simultaneous forces in the same case.
Optional `StageRobotPose` entries couple a single mounted robot to each candidate at a specified stage and configuration.
Supply every link mass, including explicit zeros.
Robot poses and static load cases are separate alternatives.
The caller supplies pose sampling, contacts and any required collision validation.
The winning design minimises physical member mass among passing candidates, with equal masses resolved in input order.
Connections, supports and robot masses do not contribute to this objective.
An empty feasible set yields a null winner.

Use `PreparedFrame.SolveCases` for repeated loads on one immutable model.
Use the study's worker count for separate design evaluations.
Each design owns its factors and kinematics.
A custom analysis provider must be thread-safe when workers exceed one.
Sparse Cholesky stores the lower triangle in sorted columns and introduces fill during elimination.
It uses the same relative pivot test as the dense solver.
Buckling and second-order tangent calculations still allocate dense matrices.

See [catalogue sources](catalogue.md), [validation](validation.md), [module dependencies](dependencies.md) and [remaining work](limitations.md).

## Warren robot mass

The opt-in bamboo check assumes 15 kg for the complete robot including grippers.
This scenario is unmeasured. The six segments retain the uniform mass-per-length
assumption. The cane is a separate payload. Override RobotMassKg and RobotComInBase
when measured data is available. The 5 mm screening limit is unchanged.
The historical viewer regression explicitly uses 1 kg. Its 2.35424 mm result
does not apply to the 15 kg scenario. The separate 15 kg diagnostic follows
the same motion past the first exceedance solely to quantify demand.

## Warren placement report

Enable structural search and retain peak fields only when rendering is needed.

```csharp
var search = new BambooBuildSearch.Options
{
    Stability = new BambooFrameStability.Settings { RobotMassKg = 1, RetainPeakFields = true }
};
var result = BambooBuildSearch.Run(cell, search);
if (result.Complete && result.StructuralPeaks.Count > 0)
    File.WriteAllText("warren-peaks.html", BambooPeakReport.Render(result.StructuralPeaks, 100));
```

Use a configured Warren cell and the Motus.Construction namespace.
StructuralPeaks on the search result and AssemblyPlan describes the accepted
trajectory only. A placement includes its preceding reposition, when present.
Each row represents the maximum first-order translation bound over sampled
states with an active structural solution. The report retains the earliest
segment and fraction for ties. Rigid external supports transmit no robot load
to the frame. A parked relay can change the active frame before final release.

KeyIndex points to the segment end. SegmentFraction interpolates between the
previous and current keys **linearly**. PlaybackFraction inverts the viewer's
smoothstep interpolation on the final normalised timeline, including clamp
pauses. It has no time unit. Use LoadState (0 empty, 1 held, 2 released)
to distinguish the exact sampled side of a release. HoldingPayload is a convenience flag. The sample bound applies to
the entire active frame, so the placement name need not identify the most
displaced member.

TranslationM and SelfWeightTranslationM are metres. The report converts to mm
and amplifies only the displaced geometry. The two maxima may occur at different
locations. Their difference does not measure local robot-induced deflection.
The report shows first-order geometry even if a separate second-order drift
check is enabled. These are sampled static states with ideal supports.

The default omits retained fields to avoid keeping solver factors in memory.
JSON always omits the solver object graph. The structural evidence workflow
exports a self-contained HTML report and JSON metadata for the Warren test.
The workflow also exports `warren-replay.json` (schema version 2 with retained fields). Open
the Warren viewer's **Structural samples** panel and select this file. The
import must match the layout and the complete nominal task/key/cycle/build
identity; matching a timestamp alone is insufficient. Inspecting a peak
seeks through the existing collision scan. If the sampled side of a load
transition cannot be represented by ordinary playback, the viewer reports
that limitation instead of displaying the wrong load state. Changing the
motion invalidates the imported evidence. The viewer reports the sampled
magnitude and load state. Version 1 remains readable for nominal inspection.
Version 2 samples each active member at 33 evenly spaced stations in the
Warren viewer coordinate system (Y up). Each point stores reference XYZ and
displacement XYZ in metres. Cyan dashed lines show reference centrelines and
amber lines show reference plus 1, 10 or 100 times displacement. Only 1×
shows physical scale. Lines are drawn through occluding objects for visibility.
The robot and collision scan stay nominal. Sampling can miss intermediate
extrema. The importer limits this fixture to 32 curves and 100 m per component. Imported values are not authenticated or recalculated
by the viewer; use only the evidence workflow's own artifacts. Default
playback and the cached plan are unchanged.
