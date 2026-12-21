# Temporary supports

For each static event supply the original permanent model, all current external loads and the complete active spring list. Self-weight is included once. Omit a prop to release it. Each spring acts in one global coordinate with reaction k(rest − displacement). Units are N/m or N m/rad. Installation captures the current coordinate. A prescribed datum models forced fit. Changing stiffness retains the datum. Additional fasteners may instead capture separate datums.

LinearFrameReferenceTestsTemporarySupports uses a 1 m cantilever of tip stiffness 30 kN/m with a 147.15 N benchmark force. A matching prop at zero datum halves deflection. Fitting at the displaced tip leaves the full displacement and produces zero initial reaction. A second load increment checks load sharing and removal using force and moment balance.

This internal calculation assumes unchanged elastic members, small displacements and bilateral springs. It does not carry staged member strains, model unilateral contact or predict release dynamics. The returned solution is the event result. Reusing its prepared frame alone would discard the spring datums.
