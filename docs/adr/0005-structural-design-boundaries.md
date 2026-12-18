# ADR 0005 — Separate section data, elastic response and verification

## Status

Experimental extension to [ADR 0004](0004-deformation-aware-assembly-core.md).

## Decision

Keep the existing public namespace and assembly for source compatibility.
Use folders within [Structures](../../src/Motus.Construction/Structures) to isolate the following dependencies.

- **Catalogues** convert traceable material and section data to SI stiffness, mass and elastic stress properties.
- **Analysis** prepares the existing frame model and the chronological stages. A factor belongs to one stiffness and support configuration.
- **Design** evaluates an existing solution against explicit criteria. Unsupported checks cannot contribute a pass.
- **Optimisation** enumerates discrete assignments, prepares each design independently and retains all case results. It cannot change the user’s acceptance limits.
- **Visualisation** reads solved fields. Displacement magnification has no effect on design checks or collision geometry.

The bamboo adapter supplies geometry, supports, gravity and motion states.
The generic frame remains independent of the bamboo planner.
The existing assembly objective selects a path for a fixed bamboo design.
Section search selects a design for fixed load cases, stages and optional robot states.
Combining these searches requires a geometry-aware outer loop that regenerates paths when profiles change.

## Consequences

The preparation interface returns existing prepared frame types and preserves factor reuse.
A third-party solver with a different result representation will need an additional mapping layer.
Sparse storage is opt-in because natural ordering may create substantial fill.
Use separate frames for concurrent designs and share a read-only prepared factor for concurrent right-hand sides.
Callers must keep model collections, load lists and mount arrays immutable during evaluation.
Parallel candidate execution excludes the process-wide bamboo planning state.
Tests compare both storage modes with an independently assembled beam model.
