# S14.1 experimental fixed-stage comparison

Run from the root with NumPy and SciPy as pinned in structural-evidence.yml.
Use the 15 kg diagnostic file from the same commit.

    python tools/structures/nonlinear/test_corotational.py
    OPENBLAS_NUM_THREADS=1 python tools/structures/nonlinear/warren.py path/to/warren-15kg-over-limit.json

This independent 3D circular-section beam experiment uses SI units. The chord
and averaged cross-section director define a moving frame. Axial extension,
relative twist and end bending rotations give the quadratic local elastic
energy. Central differences supply the gradient and tangent. Load-controlled
Newton steps use backtracking and require a positive definite free tangent.
The residual threshold is 2e-6 per component in N or N m. Failure to converge
or a non-positive tangent stops the run. This does not trace post-buckling paths.

The fixture fixes A and uses AT1, T1M, AM, T1T2 and MT2 with rigid hubs,
30 mm rigid offsets and lumped self-weight. It reconstructs the six-segment
uniform mass centre from the shipped joints at the exported key 85 fraction.
The offset follows clamp rotation under gravity. The grip is empty.
Each mass uses that same posture. Reference geometry starts stress-free
without staged installation history. Values are maximum nodal translations,
elastic axial plus bending end stresses and A reactions. The 5 mm screen
is diagnostic. No contact update, physical calibration or design approval.

Check the independent planar elastica, rigid rotation, linear limit, twist,
iteration failure and the 15 kg refinement (8 to 16 divisions and increments,
0.1 mm tolerance or 2% of the screen). A split at the clamp adds one element.
The comparison is internal to this model. The staged Motus continuous member
bound may differ. Do not feed this experiment into planning or collision verdicts.
