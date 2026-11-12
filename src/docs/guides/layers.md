# layers
Layers, materials, merges, modifiers, keep-outs, and the "one Component, several outputs" pattern.

A layer is a named set of bodies in a Component. Each feature puts its result in one layer. Geometry in the same layer
fuses into bodies; geometry in different layers never fuses, even when it touches.

- Material layer: real bodies (parts). It refers to a material element by qualified name. Mixed materials need
  separate layers.
- Construction layer: never in the product. Role `operand` (the cutting shape of a modifier) or `keep_out` (a volume
  that must stay empty: check_design reports any part, from outside the instance that declares it, that enters it).

Materials are elements, one file each, with a name and a colour only (create_material). No density or other physical
data exists; nothing physical is computed. Changing a colour rebuilds nothing.

## Order of building in a Component
1. Features, in order, each into its layer.
2. Layer merges (below).
3. Modifiers, in the order they were added. Cut-then-merge is not possible in one Component: merge in a parent.
Every instance's geometry is its own copy: a cut a parent makes in `left_plate` changes that instance only.

## Merging layers of instances
Bodies of different instances never fuse on their own, even when they touch and share a material: two PLA parts that
touch are still two parts. To make one body, the parent declares a layer that collects them:
    declare_layer(S, "solid", "material", "materials::PLA", "The stack as one body", {merge: ["cyl.solid", "cone.solid"]});
- The children must expose those layers (expose_layer); the result is one body in the parent's layer, and the face
  where they met is gone. Anchors stay valid: they are computed from dimensions, not from faces.
- Only layers of the same material (or construction layers) can merge: a body has one material.
- The merged bodies must share a face or overlap. Bodies that touch only along a line or at a point, or that are
  apart by less than the minimum feature size (0.01 mm), are rejected: make them touch with a mate, or move them
  clearly apart.

## Modifiers
    add_modifier(C, "hollow", "cut", "cavity", ["walls"], "Removes the interior");
- op `cut` removes the operand from each target layer; `intersect` keeps only what is inside it. The material of what
  remains does not change.
- Operand and targets are own layers, or instances' exposed layers (`servo.screw_clearance`, `plate.solid`); a layer
  deep in a child must be exposed up to this level.
- The operand is usually a construction layer and stays as it is (still usable, and shown ghosted).
- Problems are named: a cut that misses its target (warning), a cut that leaves nothing, a sliver thinner than 0.01 mm,
  a kernel failure (classified as a likely design error or a kernel limitation).

## Through extent
An operand extruded with `extent: "through"` has a profile and a direction but no length: the engine sizes it to pass
right through the targets of the modifier that uses it. It starts at its sketch plane and goes forward along the
sketch normal (`reverse: true`: the other way; `symmetric: true`: both ways), and ends 1 mm beyond the target's far
side, so that no face of it lies on a face of the target. Put the sketch where the hole starts, e.g. a part's base
plane with `reverse: true` for screw holes going down into what it stands on. It is drawn at the size it was used
at. Never make operands "a bit longer to be safe": use through.

## Several outputs from one Component
A through-hole shape used for subtraction belongs to the Component that owns the hole's position, as a construction
layer, exposed together with the main body. Whoever mounts that Component cuts the exposed volume into its own part,
so both sides line up by construction:
    // in parts::Servo: a construction layer `screw_clearance` (through, downwards), exposed
    // in the assembly:
    add_modifier(M, "servo_screw_holes", "cut", "servo.screw_clearance", ["base_plate.solid"], "Holes for the servo screws");
The same applies to keep-outs: a servo exposes the space its horn sweeps, and check_design keeps it empty.
