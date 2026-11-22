// [MIR-*] An asymmetric bracket with a hinged flap, used twice: once as is, once mirrored. The
// mirrored one is placed with an explicitly mirrored frame (mirror-to-mirror mate).
create_material("m::PLA", "#E0C060", "PLA");
const F = "arm::Flap";
create_component(F, "A small flap. Origin at its hinge, Z along the hinge axis.", {supply_method: "manufactured", manufacturing_process: "fdm"});
declare_layer(F, "flap", "material", "m::PLA", "The flap");
create_sketch(F, "s", "origin.xy");
add_sketch_entity(F, "s", rectangle("r", {width: 10, height: 8, centre: [0, -5]}));
add_constraint(F, sketch("s", equation("r.width = 10mm")));
add_constraint(F, sketch("s", equation("r.height = 8mm")));
add_constraint(F, sketch("s", equation("r.centre.x = 0mm")));
add_constraint(F, sketch("s", equation("r.centre.y = -5mm")));
add_feature(F, extrude("plate", {sketch: "s", distance: 2, layer: "flap"}));
expose_anchor(F, "origin", {as: "hub_frame"});

const B = "arm::Bracket";
create_component(B, "A plate with an off-centre hole and a hinged flap. Origin at the mounting corner, Z up.", {supply_method: "manufactured", manufacturing_process: "fdm"});
declare_layer(B, "plate", "material", "m::PLA", "The plate");
declare_layer(B, "hole", "construction", {role: "operand"}, "The hole");
create_sketch(B, "s", "origin.xy");
add_sketch_entity(B, "s", rectangle("r", {width: 40, height: 20, centre: [0, 0]}));
add_constraint(B, sketch("s", coincident("r.centre", "origin")));
add_constraint(B, sketch("s", equation("r.width = 40mm")));
add_constraint(B, sketch("s", equation("r.height = 20mm")));
add_feature(B, extrude("slab", {sketch: "s", distance: 5, layer: "plate"}));
create_sketch(B, "h", "origin.xy");
add_sketch_entity(B, "h", circle("inboard_hole", {centre: [12, 5], radius: 3}));
add_constraint(B, sketch("h", equation("inboard_hole.radius = 3mm")));
add_constraint(B, sketch("h", equation("inboard_hole.centre.x = 12mm")));
add_constraint(B, sketch("h", equation("inboard_hole.centre.y = 5mm")));
add_feature(B, extrude("hole_volume", {sketch: "h", distance: 3, layer: "hole"}));   // blind: the plate has no mirror symmetry [BOM-10]
add_modifier(B, "drill", "cut", "hole", ["plate"], "The off-centre hole");
declare_anchor(B, "mount_frame", "frame", "origin", "Mounting corner, Z up");
declare_anchor(B, "hinge_frame", "frame", "rotate(translate(origin, -20mm, 0mm, 5mm), x, -90deg)", "Hinge on the -X edge, Z along +Y");
expose_anchor(B, "mount_frame");
add_instance(B, "flap", F, {doc: "The flap"});
add_joint(B, "fold", "revolute", "hinge_frame", "flap.hub_frame", {range: [-90, 90], doc: "Flap fold; positive lifts it"});
expose_joint(B, "fold");

declare_anchor("Main", "left_mount_frame", "frame", "translate(origin, 0mm, 30mm, 0mm)", "Left mount, Z up");
add_instance("Main", "bracket_l", B, {doc: "Left bracket"});
add_constraint("Main", mate_fixed("bracket_l.mount_frame", "left_mount_frame"));
return add_instance("Main", "bracket_r", B, {mirror: "origin.xz", doc: "Right bracket: the mirror image"});
