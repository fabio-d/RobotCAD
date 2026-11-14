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

## Build order
A Component is built in this order [BLD-1]:
1. Instances, each built completely (its own cuts included) and placed.
2. Layer merges (below): child bodies join this Component's layers.
3. Features and modifiers, in ONE sequence, in the order you added them. Each step works on the geometry left by the
   steps before it: a feature fuses with what its layer holds at that moment, a modifier cuts what exists at that
   moment, a fillet or chamfer rounds the edges that exist at that moment (edges made by earlier cuts included).

So order decides the result. A boss added before a cavity cut is cut away; added after it, it stays and fuses with the
walls and floor. add_feature and add_modifier take {before: "name"} or {after: "name"} to place a step; by default it
goes at the end. move_operation(C, name, {before | after}) moves an existing step without removing it. To change a
step (a longer distance, another profile, one more target), call add_feature or add_modifier again with the same
name and `{replace: true}`: it keeps its place. Removing and re-adding it would move it to the end.

Example: an open box with screw bosses in its corners, fused to the walls.

    add_feature(C, extrude("block", {sketch: "outline_sketch", distance: "height", layer: "shell"}));
    add_feature(C, extrude("cavity_block", {sketch: "cavity_sketch", distance: "height", layer: "cavity"}));
    add_modifier(C, "hollow", "cut", "cavity", ["shell"], "Hollows the box");          // 1. cut the cavity
    add_feature(C, extrude("boss_front_left", {sketch: "boss_sketch", profile: ["boss_front_left_rim"],
                                               distance: "boss_height", layer: "shell"}));  // 2. bosses after the cut
    add_feature(C, extrude("pilot_volume", {sketch: "pilot_sketch", distance: "pilot_depth", reverse: true, layer: "pilots"}));
    add_modifier(C, "drill", "cut", "pilots", ["shell"], "Pilot holes in the bosses"); // 3. then the pilot holes

Draw each boss as a plain circle that overlaps the walls; it fuses with them because it comes after the cut. Do not try
to keep material standing by leaving holes in the cavity's profile.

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
- The operand is usually a construction layer and stays as it is (still usable; render_view shows it with
  `construction: true`).
- Problems are named: a cut that misses its target (warning), a cut that leaves nothing, a sliver thinner than 0.01 mm,
  a kernel failure (classified as a likely design error or a kernel limitation).

## Parts that overlap
A part that sits in a pocket of another (a battery in its holder, a bearing in a housing, a servo in a frame) is
best modelled whole and in place, and the pocket cut with the part itself: a material layer can be the operand of a
cut, and stays as it is.
    add_modifier(M, "room_for_battery", "cut", "battery.solid", ["holder.solid"], "Pocket in the holder for the battery");
- The pocket then has exactly the part's shape and follows it when the part moves or changes size.
- The operand is the whole layer. To cut a looser pocket (clearance), or only part of the shape, draw a construction
  operand instead.
- An instance's layer is named `instance.layer`; the instance must expose it (expose_layer), up through every level.
- check_design reports overlapping parts as `interference`; its hint writes out this modifier for the two parts it
  found, cutting the smaller from the larger (swap the layers for the other way round).
- The cut is a step like any other: put it after both parts exist (the default: at the end).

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
