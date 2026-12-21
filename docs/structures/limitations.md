# Implementation coverage and remaining work

All nine areas are experimental.
A passing result applies only to the specified calculations.

| Phase | Current implementation | Outstanding work |
| --- | --- | --- |
| 1. Domain | Materials and section records, frame and stage preparation interface | External solver result interchange and independent assemblies |
| 2. Orientation | Right-handed member roll, principal-axis stiffness, member and attachment frames | Explicit reference vectors, shear-centre eccentricity and section-aware collision solids |
| 3. Catalogue | Three manufacturer I/H profiles, steel elasticity, parameterised tube and bamboo approximation | Full EN catalogue, formed corners, channels, angles, strength grades and tested bamboo lots |
| 4. Verification | Bounded translation, rotation and member chord deviation with sampled locations, elastic stress and circular shear | National Annexes, load combinations, resistance, local and lateral-torsional buckling, connection checks |
| 5. Integration | Accumulated stages, individual robot configurations, bamboo span limits | Steel handling geometry, automated regrasp and collision revalidation after section changes |
| 6. Validation | Independent planar SciPy FE cases, analytic and regression tests | External 3D solver benchmarks and physical measurements |
| 7. Visualisation | SVG centreline and translation contours with amplification and member tooltips | Interactive viewer controls, profile solids, stress and mode animations |
| 8. Optimisation | Minimum mass among supplied material, section and orientation assignments | Automatic combination generation, joint path and sizing optimisation, cost and carbon |
| 9. Scaling | Sparse static stiffness, parallel load cases and design studies | Fill-reducing ordering, sparse stability analysis, memory benchmarks and parallel bamboo planning |

Member span limits require an explicit project value.
The method uses the physical beam chord and is not a general building serviceability rule.
No Eurocode compliance or execution clearance follows from solving these models.
