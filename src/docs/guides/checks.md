# checks
Declared checks and check_design: establishing soundness with numbers.

## Declared checks
add_check(C, name, "hole_radius < wall - 2mm", doc) declares a test. It removes no DOF. Every edit re-evaluates it; an
edit that would violate it is rejected with the check's name and the measured values. Use checks to catch a wrongly
assembled branch: "these two points are on the same side of this line" catches a flipped shape mechanically.

## check_design
Like compile plus lint for one Component: it solves, rebuilds, and reports every problem with severity, the members
involved, measured values and a hint. It covers solving, redundancy, references, anchors, body validity (valid solid,
positive volume), layer merges and modifiers, keep-outs, interference and declared checks, plus the DOF count. It
states what it does not check yet: clearance, containment and floating bodies (later milestones).

## Interference
Two different parts (bodies in material layers) must not share volume. Touching is fine. Each overlap is reported
with both body paths, the common volume, its centre and its extent, so you can see which way to move. Bodies of one
layer are fused into one part, so parts that are meant to be one piece belong in one layer (merge instance layers
with declare_layer {merge}). A part meant to sit in a pocket of another makes its own pocket: cut it out with its
layer as the operand (guide "layers", Parts that overlap); the hint writes the modifier out. Construction layers and reference instances never count. Run check_design after placing
anything next to something else: a part sketched on the wrong plane shows up here first.
Cables' wires are tested too (`cable_interference`, touching allowed), with their limits and lengths (guide "cables").
Interference and keep-out problems are reported, not rejected: the edit is applied, and check_design (and the
Problems panel) list them until you fix them. Only declared checks and errors (broken references, invalid bodies)
reject an edit. To require that two values are equal within a tolerance, write one check:
`abs(lid.lid_length - box.box_length) < 0.01mm`.

Nothing physical is checked: no mass, strength or stability.
