# known_gaps
What this version does not do, so you can tell the user.

- Milestone 1 implements single Components: parameters, dimensions, sketches with constraints, extrude, layers,
  materials, analytic anchors, checks, exposure records, revisions and save. Instances, mates, 3D views and
  measurements (milestone 2), modifiers (3), labels, fillets and revolve (4), joints and poses (5), envelopes (6),
  libraries and import (7), loops (8), git, export and drawings (9) are not available yet.
- Contact between bodies is not modelled; shapes do not depend on poses (later milestones will repeat this).
- Nothing physical is computed: no mass, volume, centre of mass, strength or stability.
- The solver is numeric: "no solution found" is not proof; DOF counts are estimates near special configurations.
