# Structural verification and reproducibility

## Independent planar finite elements

[Reference generator](../../scripts/structures/reference_beam.py) uses Python, NumPy 2.3.5 and SciPy 1.17.0 for the recorded snapshot.
It interpolates cubics by inverting the endpoint value and slope matrix, integrates curvature products and self-weight with five Gauss points and solves the constrained sparse system by LU.
The reference mesh uses 12 elements and puts the transverse load at an internal node.
Motus uses five spatial elements and applies the same force within its middle element.
The reference shares input data and beam theory with Motus and imports no Motus code.

Reproduce the 24 rows and run the cross-checks from the repository root.

```bash
python scripts/structures/reference_beam.py
dotnet test tests/Motus.Core.Tests/Motus.Core.Tests.csproj -c Release --filter "FullyQualifiedName~StructuralReferenceTests|FullyQualifiedName~StructuralDomainTests"
```

[Reference tests](../../tests/Motus.Core.Tests/StructuralReferenceTests.cs) combine three spans (1, 2 and 3 m), two IPE orientations, two midpoint forces (0 and 250 N downward) and two support conditions.
The optional tip prop restrains global Y translation alone.
All cases include self-weight.
Each case checks both matrix storage modes against midpoint translation, end rotation, support shear and root moment.
Absolute error limits are 10⁻¹⁰ m or rad and 10⁻⁷ N or N·m.
Direct error comparisons avoid decimal rounding boundaries.
The first case gives a 79.318755 N vertical reaction, equal to 8.0855 kg/m times 1 m times 9.81 m/s².

[Domain tests](../../tests/Motus.Core.Tests/StructuralDomainTests.cs) exercise conditioning, sparse buckling, parallel right-hand sides, staged robot loading, deterministic selection, unavailable checks, SI conversions and SVG parsing.
Existing frame tests cover beam solutions, connection releases, construction history and Euler buckling.

The planar cases assert midpoint Uy, tip Rz, root Fy and root Mz.
The 24 cases give 192 scalar comparisons across the two storage modes.

## Spatial frame comparisons

[LinearFrameReferenceTests](../../tests/Motus.Core.Tests/LinearFrameReferenceTests.cs)
reads the [case definitions](../../tests/fixtures/structures/reference_cases.json)
and compares Motus with [PyNite outputs](../../tests/fixtures/structures/reference_pynite.csv).
Each displacement row checks global Ux, Uy, Uz (m) and Rx, Ry, Rz (rad).
Each reaction row checks Fx, Fy, Fz (N) and Mx, My, Mz (N·m).
All seven cases include tube self-weight along negative global Z.
Positions along members are fractions measured from the first end.
Listed supports are fixed in all six degrees of freedom unless specified.

| Case | Restraints and additional loading | Displacements | Reactions |
| --- | --- | --- | --- |
| cantilever | A fixed. Force and moment in all three axes at 0.37 AB, including axial torque | B | A |
| lframe | A fixed. Force on AB at 0.25 and vertical force with three moments at 0.6 BC | B, C | A |
| portal | A and D fixed. Y and Z forces and Y moment at 0.3 BC | B, C | A, D |
| dualgrip | A and B fixed. Eccentric 5 kg payload at grips 0.3 and 0.7 AB | G0, G1 | A, B |
| released | Portal loading plus X force at 0.5 AB. Local Ry and Rz released at both BC ends | B, C | A, D |
| springsupport | A fixed. C restrains Ux with springs in Uz (20 000 N/m) and Rx (800 N·m/rad). Y force on AB and Z force on BC | B, C | A, C |
| staged | A and D fixed. Introduce AB and BC, then CD, adding only new self-weight each time. Apply −100 N in Z at midspan BC | B, C | A, D |

For each of 25 rows, split the six components into two triples by unit.
Each absolute error must be at most the largest absolute reference component
in its triple times 10⁻⁶ (10⁻⁴ for dualgrip). A zero triple requires exact
agreement. These 150 assertions check selected responses. The staged case
checks accumulated output only.

The [PyNite generator](../../tools/structures/pynite_reference.py) connects
the mass centre to both grips using massless members with elastic and shear
moduli multiplied by 10⁶. Motus uses rigid-body equilibrium for one iteration
on the undeformed structure and interpolates grip motion. Finite link compliance
and numerical conditioning limit agreement. The larger tolerance applies only
to this approximation. Individual grip loads remain unchecked.

## Reproduction

Run in a clean Python 3.12 environment with the repository .NET SDKs on Linux.

```bash
python -m pip install numpy==2.4.3 scipy==1.17.0 PyNiteFEA==3.3.0
python scripts/structures/check_references.py
./scripts/build-native-stub.sh
MOTUS_NATIVE_STUB=1 dotnet test tests/Motus.Core.Tests/Motus.Core.Tests.csproj -c Release --filter "FullyQualifiedName~StructuralReferenceTests|FullyQualifiedName~LinearFrameReferenceTests" --logger "console;verbosity=detailed"
```

The Python check compares regenerated values with stored values in a temporary
workspace using the same acceptance limits. The .NET tests independently compare
Motus with the stored values. Neither command refreshes the fixtures.

[Linux run at 6149ad3](https://github.com/lasaths/Motus.NET/actions/runs/50608565383/job/156159470258)
reproduced all 49 rows with zero differences at stored precision.
All 25 focused .NET tests passed. The largest spatial error divided by its
triple scale was 7.41 × 10⁻⁵ at dualgrip support B. Outside dualgrip it was
5.90 × 10⁻¹¹ at staged support A. The planar tests report acceptance bounds only.

## Remaining limits

Endpoint responses under combined torsion and bending do not isolate torsional
stiffness. These comparisons do not verify the maximum displacement along a
member or its location, local stresses, geometric nonlinearity, general joint
compliance or physical behaviour of grips, steel frames or bamboo assemblies.

## Closed-form member extrema

[MemberPeakReferenceTests](../../tests/Motus.Core.Tests/MemberPeakReferenceTests.cs)
uses two independent solutions of the small-displacement Euler–Bernoulli equations.
Lengths are in metres, forces in newtons, angles in radians and rigidities in N·m².

- A simply supported beam carries a downward force P at fraction a = 0.3.
  On the longer side, with u measured from the right support as a fraction of L,
  the deflection magnitude is P L³ a u (1 − a² − u²) / (6 EI).
  Its derivative vanishes at u = √((1 − a²) / 3). The maximum slope magnitude
  occurs at the left support. Rotate the model and load by 90° and check the
  signed reactions and displaced components, with one and seven elements.
- For a cantilever with transverse tip loads the translation vector scales with
  t²(3 − t)/2 relative to its tip value, where t = x/L. Subtract the chord t.
  The deviation peaks at t = 1 − 1/√3 with magnitude 1/(3√3) times tip translation.
  Unequal bending rigidities and a simultaneous torque check axis assignment,
  end rotations and the twist T L / GJ for one, four and twelve elements.
- Equal loads on equal springs move both ends by P/k. Absolute displacement
  remains nonzero while rotation and chord deviation vanish. A single pinned
  support leaves a mechanism and must prevent a solve.

Both bending cases use dense and sparse storage. Compare sampled and bounded
norms within 2 × 10⁻¹¹ m or rad, allowing for the 10⁻¹² subdivision threshold
and floating-point solution error. Test the peak coordinate within 10⁻⁴ of
the span for these curved profiles only. The logs include the relative solver
residual and minimum scaled pivot. The pivot is a diagnostic, not a condition number.

[Linux run at 25ab9fc](https://github.com/lasaths/Motus.NET/actions/runs/50610357780/job/156165102352)
located the eccentric-load maximum within 1.07 × 10⁻⁵ of the span and
bounded its magnitude within 3.62 × 10⁻¹³ m of the analytical result
(0.80190227 mm at x/L ≈ 0.449243). Dense and sparse results agreed to
the displayed precision. With 12 cantilever elements the scaled minimum
pivot fell to 3.76 × 10⁻⁴ and the relative residual rose to 3.07 × 10⁻¹².

## Prescribed payload transfer

[PayloadTransferReferenceTests](../../tests/Motus.Core.Tests/PayloadTransferReferenceTests.cs)
models two massless cantilevers fixed at (0, 0, 0) and (0, 0.1, 0) m.
The robot has mass 8 kg, with its centre at (1, 0, 0) m.
The 5 kg payload acts at (1.25, 0.1, 0) m. Gravity acts along negative Z at
9.81 m/s². A single rigid attachment supports the robot. The second cantilever
carries the fraction remaining on the shelf.

For prescribed robot shares of 0, 25, 50, 75 and 100 percent, the total applied
force is (0, 0, −127.53) N and the moment at the common origin is
(−4.905, 139.7925, 0) N·m. Translate each reaction using r × F before summing.
The grip wrench is internal to the combined system. Count it once when
checking the robot alone and exclude it from the overall external load.

The [Linux run](https://github.com/lasaths/Motus.NET/actions/runs/50610053116/job/156164143965)
measured maximum absolute component residuals of 5.69 × 10⁻¹³ N and
4.11 × 10⁻¹¹ N·m, rounded up. The 10⁻⁶ acceptance thresholds match the
rigid grip equilibrium check. Reuse the focused workflow with
`FullyQualifiedName~PayloadTransferReferenceTests` to print each wrench.

The split is an imposed load path at a fixed pose. Contact compatibility
between shelf and payload, force-controlled transfer, slip and acceleration
are outside this experiment. No physical load sharing is inferred.

## Loaded clearance counterexample

[ClearanceReferenceTests](../../tests/Motus.Core.Tests/ClearanceReferenceTests.cs)
uses two aligned boxes with half extents 15.625 mm. The faces initially have
15 mm of clearance. Each guide has two identical springs of 10 000 N/m.
Apply 120 N per spring along the face normal. Both ends translate by 12 mm.
Equal endpoint travel gives zero curvature and zero rotation, verified from
the solved field. This synthetic guide has no stops or friction. Spring
linearity over the travel is an assumption.

| Lower load per end (N) | Upper load per end (N) | Gap (mm) | At least 5 mm |
| ---: | ---: | ---: | --- |
| 0 | 0 | 15 | Yes |
| 120 | 0 | 3 | No |
| −120 | 0 | 27 | Yes |
| 120 | 120 | 15 | Yes |

For aligned boxes the Euclidean separation is the distance from the lower
centre to the upper box expanded by the lower half extents. The test compares
the Geometry kernel with the spring calculation and brackets first contact
with box intersection queries 1 µm either side. A positive gap can still
violate the project clearance.

The [Linux planner run](https://github.com/lasaths/Motus.NET/actions/runs/50610246908/job/156164753416)
checks an XY slide traversing from −125 to +125 mm at 15.625 mm intervals
every 0.1 s. The direct loaded path first fails at 0.6 s between slide and
stop, at 3 mm. A second candidate retracts 15.625 mm before traversing and
then returns. With only 1 mm of retraction both candidates fail. A one-route
budget cannot resolve the second candidate. Rebuild the fixture for each
replay and compare verdicts before and after rendering at 1× and 100×.

This uses JointLinearPlanner and a fixture-specific clearance checker. The
route set is finite and verification is sampled. This does not certify the
intervals between samples, rotating solids, contact transitions or the Warren
assembly. Run the evidence workflow or filter on `ClearanceReferenceTests`.
