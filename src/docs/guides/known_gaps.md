# known_gaps
What this version does not do, so you can tell the user.

- Available: parameters, dimensions, sketches with constraints (rectangles included), extrude, revolve (about any
  axis anchor), path sweep, fillet and chamfer, layers, materials, layer merges, modifiers (cut, intersect) with the
  through extent, keep-outs, analytic anchors, face and edge labels, query anchors, checks, instances, exposure,
  mates, 3D views (with query highlights), measurements, interference checks, branch retry, revisions and save.
  Not yet: joints and poses (5), envelopes (6), libraries, import and mirroring (7), loops (8), git, export and
  drawings (9).
- Fillets and chamfers round edges of a layer's own features, before merges and modifiers: an edge made by a
  modifier cut (a hole's rim) cannot be rounded yet.
- A sweep labels all faces made by one profile curve alike, whichever path curve they follow (count them with
  {count: N}).
- Query anchors cannot place things (mates, sketch planes): use analytic anchors.
- Bodies of different instances fuse only when a parent's layer merges them (guide "layers").
- Thin walls left by a cut are detected only when the leftover is a separate thin piece; a thin wall still attached to
  a part is not reported yet.
- Clearance and containment are not checked yet (interference and keep-outs are, at the current position).
- A parent's system includes every instance below it, so very large assemblies solve slowly (builds are cached).
- Contact between bodies is not modelled; shapes do not depend on poses (later milestones will repeat this).
- Nothing physical is computed: no mass, volume, centre of mass, strength or stability.
- The solver is numeric: "no solution found" is not proof; DOF counts are estimates near special configurations.
