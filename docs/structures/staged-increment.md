# S14.2 staged increment check

Run the structural evidence workflow. The Warren test extracts the gravity
force and moment at AM from the 15 kg MD sample. It checks that applying
this load reproduces the retained staged linear solution. The Python check
takes md-wrench.json as its second input and applies the same load to an
unstaged mesh with a node at the clamp. The C# mesh uses consistent nodal
loads. Allow 0.001 mm linear difference and 0.1 mm nonlinear difference
for the different clamp discretisations. These are fixture tolerances.

The original Python linear study uses the nominal robot lever arm.
StructureMountedRobot iterates the lever arm with attachment displacement.
At the original key 85 fraction this changes the global moments from
(27.6224, 0, -5.3157) to (28.6217, 0, -6.0460) N m. The force stays
(0, -147.15, 0) N. Compare load conventions before attributing differences
to geometric nonlinearity.

CorotationalIncrement is an internal diagnostic for rigid-ended beams.
The initial geometry and end resultants come from linear stage history.
The initial internal gradient is balanced at zero increment. Newton steps
use central energy differences and a positive definite tangent, stopping
at 2e-6 per free component in N or N m. The 12 and 24 increment results
must agree within 0.001 mm. The reported displacement is a nodal maximum.

The mass sweep scales the converged 15 kg force and moment together.
It does not re-equilibrate the robot at each mass or install members
nonlinearly. Keep this diagnostic separate from collision and acceptance.
