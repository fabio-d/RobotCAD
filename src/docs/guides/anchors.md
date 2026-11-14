# anchors
Anchors, the anchor vocabulary, and exposure.

An anchor is a named point, axis, plane or frame used for referencing. It is defined from how the geometry was
constructed, never as a pointer into the built solid: when two bodies of the same material fuse, the face between them
stops existing, but an analytic anchor for that plane still works.

## Vocabulary (declare_anchor definitions)
- `origin` - the Component's own frame. `origin.xy`, `origin.xz`, `origin.yz` - its planes (normals +Z, -Y, +X).
  `origin.x`, `origin.y`, `origin.z` - its axes. `F.origin` - the point of a named frame F.
- Members (`.origin`, `.xy`, `.z`, ...) follow a name, never a function call: `translate(origin, 0mm, 0mm, h).origin`
  is a syntax error. A frame expression can be declared directly as a point, axis or plane: declared as a point
  it gives its origin, as an axis its z axis, as a plane its xy plane. So a tip point is
  `declare_anchor(C, "tip_point", "point", "translate(origin, 0mm, 0mm, height)", ...)`.
- another anchor by name, and its members the same way (`top_frame.xy`).
- `section.outline.centre` - a sketch point, on its sketch plane.
- `offset(plane, d)`, `translate(frame, dx, dy, dz)`, `rotate(frame, x|y|z, angle)`,
  `frame_at(point, frame)`, `axis_through(point, axis)`, `midpoint(p, q)`.
- `cylinder(axis, r)` and `sphere(point, r)` - surfaces (type surface), for mate_tangent.
- `mirror(anchor, plane)` - the mirror image of an anchor about a plane. A mirrored frame is left-handed and mates
  only to mirrored frames (guide "mirroring").
- `inst.anchor` - an anchor an instance exposes, in this Component's frame, with members (`cyl.top_frame.xy`).
Lengths and angles are expressions with units and may use dimensions: `offset(origin.xy, wall)`.
`offset(plane, d)` moves the plane along its own normal: a positive d goes the way the normal points, a negative d
the other way. The normal of `origin.xy` is +Z, of `origin.xz` -Y, of `origin.yz` +X; for any other plane,
list_anchors (or the edit reply) shows it. So for a plane `front_plane` whose normal is -Y (it faces backwards),
the plane 60 mm in front of it towards +Y is `offset(front_plane, -60mm)`. Say in a plane's doc which way its
normal points.

## Good anchors
Name them for what and where they are (`top_frame`, `mount_hole_a_axis`), and say in the doc which way they point.
A frame lets a parent fix all six DOF with one mate. A Component with rotational symmetry must expose a
frame or a reference direction, not only its axis, or nothing can constrain its spin.
Name members by role, not by side (`inboard_hole`, not `left_hole`): a Component may be mirrored later, and its
names then appear on both sides (guide "mirroring").
A mirrored instance's frames, origin included, are mirrored (left-handed) frames; list_anchors marks them
`mirrored: true` (guide "mirroring").

## Exposure
Nothing is public unless exposed. expose_anchor / expose_dimension / expose_layer make a member public to parents,
optionally renamed ({as: "seam_frame"}). Exposure is selective: of two coincident anchors expose one. The same member
may be exposed several times under different names. A child's exposed member is exposed again as
`cyl.top_frame` (guide "instances"). Expose is not export.
