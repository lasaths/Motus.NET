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

This comparison covers linear planar bending only.
Independent 3D torsion, geometric nonlinearity, joint compliance, multi-grip experiments and physical steel or bamboo assemblies remain unvalidated.
