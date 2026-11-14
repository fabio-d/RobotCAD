# instances
Instances, exposure, and solving across levels.

A Component is like a C++ class; an instance is an object of it. The same Component can be used any number of times,
at any level. Two bodies that move relative to each other must come from separate instances.

## Adding an instance
`add_instance("Arm", "servo", "parts::Servo", {doc: "Shoulder servo", bind: {horn: "long"}})`.
- It starts at the containing Component's origin with 6 free placement DOF. Mates place it (guide "mates").
- `bind` sets the child's parameters, as expressions over the containing Component's parameters (never over
  dimensions). Change one later with `set_binding`.
- `reference: true` makes an instance that is drawn ghosted and is not part of the product.
- `mirror: "origin.xz"` (or origin.xy, origin.yz: a plane of the child's own frame) makes the instance the
  Component's mirror image: the other-hand part. Its frames become mirrored (left-handed) frames, which mate only to
  mirrored frames, and its joints turn the other way. Read guide "mirroring" before using it.
- A Component cannot contain itself, directly or through others.
- `move_instance` changes only the starting placement, like dragging. Directions fixed by mates snap back. Use it to
  start near the intended branch, or to set a placement DOF you leave free on purpose.

## Exposure: nothing is public unless exposed
From outside, only exposed members of a child can be used: `cyl.radius`, `cyl.top_frame`, `cyl.top_frame.xy`.
Naming a private member is rejected, with the call that would expose it.
- `expose_dimension`, `expose_anchor` and `expose_layer` expose own members, or a child's exposed ones
  (`expose_anchor("Stack", "cyl.top_frame", {as: "seam_frame"})`). Exposure may rename.
- Expose selectively. Of two coincident anchors (a cylinder's top and the cone's base on it), expose one.
- The same member may be exposed several times under different names. It costs nothing.
- `expose_through("Robot", "arm/wrist/servo.shaft_axis", {as: "tool_axis"})` exposes one member through every level in
  one call.
- Public names are for users of the Component, not for the Component itself. Inside `Stack`, which exposes
  `cyl.top_frame` as `seam_frame`, write `cyl.top_frame`; whoever contains a stack writes `stack.seam_frame`.
- Expose frames, so that one `mate_fixed` attaches a part. A part with rotational symmetry must expose a frame or a
  reference direction, not only its axis.

## What is solved where
A Component's system holds its own unknowns and those of every instance below it. Paths are instance paths:
`stack/cyl.radius` is the radius of instance `cyl` inside instance `stack`.
- A child whose dimensions are determined is a rigid body. Only its 6 placement unknowns matter.
- A free dimension that the child exposes stays free until a user of the child constrains it. Example: a stack exposes
  `radius`, and whoever uses the stack sets it.
- A free dimension that is not exposed can never be set from above. It is reported as a design DOF by its full path.
  Constrain it in its own Component, or expose it.
- `equation("cyl.radius = cone.radius")` makes the two one shared value (bit-identical).
- Stored values cascade. A parent stores a child's value only when it differs from the child's own stored value.

## Changes propagate
An edit to a Component re-solves and re-validates every Component that contains it, in every context. If the edit
breaks a parent, it is rejected and the reply names the parent. Change both in one script if needed.

## No patterns
There is no array or pattern of instances. Four standoffs are four instances, made in a loop in the script and named
`standoff_front_left`, ... (guide "repetition"). Use composition to reuse: a `DriveSide` with two wheels, used twice.
