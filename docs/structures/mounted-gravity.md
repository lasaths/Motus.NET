# S14.3 mounted gravity diagnostic

The robot posture is fixed relative to a single clamp. Base and centre
coordinates are in metres in the undeformed world frame. Evaluate the
section translation and rotation with the element Hermite operators.
Rotate both offsets with the exponential of the interpolated rotation vector.
The potential is minus the gravity force dotted with centre displacement.
Central differences on the attachment element provide the gradient and
symmetric tangent. Translation probes are 1e-4 times element length and
rotation probes are 1e-4 rad. The line search uses the same potential.
The retained linear self-weight equilibrium is the starting state.
The mounted mass replaces the fixed point wrench.

The structural evidence workflow writes md-mounted-gravity.json in SI units.
Compare 12 and 24 increments within 1e-6 m at 15 kg. The residual threshold
is 2e-6 N and N m per free component. The 5 mm screen uses a nodal maximum
at one posture. Other poses may govern. The interpolation does not reconstruct
within-element fixed-end load corrections or finite-rotation beam curvature.
No nonlinear installation, jaw slip, support flexibility, collision update,
or physical calibration is included.
