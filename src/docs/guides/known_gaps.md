# known_gaps
What this version does not do, so you can tell the user.

- Available: parameters, dimensions, sketches with constraints (rectangles included), extrude and revolve, layers,
  materials, layer merges, modifiers (cut, intersect) with the through extent, keep-outs, analytic anchors, checks,
  instances, exposure, mates, 3D views, measurements, revisions and save. Not yet: labels, query anchors, fillets
  and sweeps (milestone 4), joints and poses (5), envelopes (6), libraries, import and mirroring (7), loops (8), git,
  export and drawings (9).
- Bodies of different instances fuse only when a parent's layer merges them (guide "layers").
- Thin walls left by a cut are detected only when the leftover is a separate thin piece; a thin wall still attached to
  a part is not reported yet.
- Interference between parts, clearance and containment are not checked yet (keep-outs are).
- A parent's system includes every instance below it, so very large assemblies solve slowly (no caching yet).
- Contact between bodies is not modelled; shapes do not depend on poses (later milestones will repeat this).
- Nothing physical is computed: no mass, volume, centre of mass, strength or stability.
- The solver is numeric: "no solution found" is not proof; DOF counts are estimates near special configurations.
