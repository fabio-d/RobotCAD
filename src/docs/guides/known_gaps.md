# known_gaps
What this version does not do, so you can tell the user.

- Available: parameters, dimensions, sketches with constraints (rectangles included), extrude, revolve (about any
  axis anchor), tapered extrude, path sweep, loft, fillet, chamfer and bevel, layers, materials, layer merges, modifiers (cut, intersect) with the
  through extent, keep-outs, analytic anchors, face and edge labels, query anchors, checks, instances, exposure,
  mates, joints and poses (open chains), get_mechanism, solve_pose, check_motion, 3D views (with query highlights
  and poses), measurements, interference checks, branch retry, revisions, save, and mesh export (the export_mesh
  tool: STL, one file per part, OBJ with material names and colours, a standalone HTML page with joint sliders, poses and cables, or a Gazebo
  model folder with format "sdf"), mirrored instances and mirror() anchors
  (guide "mirroring").
  Not yet: envelopes, snapshots and at_pose checks (6), libraries, import and the free joint (7), closed
  loops, goal-defined poses, couplings and motion tables (8), STEP and URDF export and drawings (9; Gazebo SDF export is available).
- Mechanisms are open chains: a joint inside one link, or one that closes a loop, is rejected. Poses are by value.
- A sweep labels all faces made by one profile curve alike, whichever path curve they follow (count them with
  {count: N}).
- Query anchors cannot place things (mates, sketch planes): use analytic anchors.
- Bodies of different instances fuse only when a parent's layer merges them (guide "layers").
- Thin walls left by a cut are detected only when the leftover is a separate thin piece; a thin wall still attached to
  a part is not reported yet.
- Clearance and containment are not checked yet (interference and keep-outs are, at the current position).
- A parent's system includes every instance below it, so very large assemblies solve slowly (builds are cached).
- Contact between bodies is not modelled; shapes do not depend on poses. check_motion checks sampled poses only;
  a collision between samples is not excluded.
- Only known masses are counted (mass_properties); no strength or stability is computed, and the Gazebo export
  spreads each mass uniformly over its parts' volume for inertia.
- The solver is numeric: "no solution found" is not proof; DOF counts are estimates near special configurations.
