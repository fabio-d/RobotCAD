# known_gaps
What this version does not do, so you can tell the user.

- Available: parameters, dimensions, sketches with constraints, extrude and revolve, layers, materials, analytic
  anchors, checks, instances, exposure, mates, 3D views, measurements, revisions and save. Not yet: modifiers and
  exposed layers that fuse across instances (milestone 3), labels, query anchors, fillets and sweeps (4), joints and
  poses (5), envelopes (6), libraries, import and mirroring (7), loops (8), git, export and drawings (9).
- Bodies of different instances are separate bodies; they do not fuse even when they share a material and touch.
- A parent's system includes every instance below it, so very large assemblies solve slowly (no caching yet).
- Contact between bodies is not modelled; shapes do not depend on poses (later milestones will repeat this).
- Nothing physical is computed: no mass, volume, centre of mass, strength or stability.
- The solver is numeric: "no solution found" is not proof; DOF counts are estimates near special configurations.
