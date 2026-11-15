// Shared clearance volumes: a servo exposes the volume its screws need; the
// parent cuts it into the plate the servo sits on, in that instance only.
create_material("materials::Aluminium", "#A8B0BC", "Aluminium plate stock");
const P = "demo::Plate";
create_component(P, "Rectangular plate. Origin at the bottom front-left corner, Z up.", {supply_method: "manufactured", manufacturing_process: "fdm"});
declare_layer(P, "solid", "material", "materials::Aluminium", "The plate body");
create_sketch(P, "outline", "origin.xy");
add_sketch_entity(P, "outline", rectangle("edge", {width: 60, height: 40, corner: [0, 0]}));
add_constraint(P, sketch("outline", coincident("edge.bottom_left", "origin")));
add_constraint(P, sketch("outline", equation("edge.width = 60mm")));
add_constraint(P, sketch("outline", equation("edge.height = 40mm")));
add_feature(P, extrude("body", {sketch: "outline", distance: 5, layer: "solid"}));
declare_anchor(P, "top_frame", "frame", "translate(origin, 0mm, 0mm, 5mm)", "Bottom-left corner of the top face");
expose_anchor(P, "top_frame");
expose_layer(P, "solid");

const V = "demo::Servo";
create_component(V, "A servo block. Origin at the centre of its base, Z up.", {supply_method: "manufactured", manufacturing_process: "fdm"});
declare_layer(V, "case", "material", "materials::Aluminium", "The servo case");
declare_layer(V, "screw_clearance", "construction", {role: "operand"}, "Room for the two M3 mounting screws, downwards from the base");
create_sketch(V, "base", "origin.xy");
add_sketch_entity(V, "base", rectangle("footprint", {width: 40, height: 20, centre: [0, 0]}));
add_constraint(V, sketch("base", coincident("footprint.centre", "origin")));
add_constraint(V, sketch("base", equation("footprint.width = 40mm")));
add_constraint(V, sketch("base", equation("footprint.height = 20mm")));
add_feature(V, extrude("case_body", {sketch: "base", profile: ["footprint"], distance: 20, layer: "case"}));
for (const [n, x] of [["screw_left", -15], ["screw_right", 15]]) {
  add_sketch_entity(V, "base", circle(n, {centre: [x, 0], radius: 1.6}));
  add_constraint(V, sketch("base", radius(n, 1.6)));
  add_constraint(V, sketch("base", horizontal(n + ".centre", "origin")));
  add_constraint(V, sketch("base", distance(n + ".centre", "origin", 15)));
}
add_feature(V, extrude("screw_volumes", {sketch: "base", profile: ["screw_left", "screw_right"], extent: "through", reverse: true, layer: "screw_clearance"}));
declare_anchor(V, "base_frame", "frame", "origin", "Centre of the base, Z up");
declare_anchor(V, "screw_left_axis", "axis", "axis_through(base.screw_left.centre, origin.z)", "Left screw axis, up");
expose_anchor(V, "base_frame");
expose_anchor(V, "screw_left_axis");
expose_layer(V, "screw_clearance");

const M = "demo::Mount";
create_component(M, "Two identical plates; a servo sits on the left one. Origin at the left plate's bottom-left corner.", {supply_method: "manufactured", manufacturing_process: "fdm"});
add_instance(M, "left_plate", P, {doc: "Plate carrying the servo"});
add_instance(M, "right_plate", P, {doc: "Spare plate, not drilled"});
add_instance(M, "servo", V, {doc: "The servo"});
add_constraint(M, mate_offset_frame("left_plate.top_frame", "origin", [0, 0, 5]));
add_constraint(M, mate_offset_frame("right_plate.top_frame", "origin", [80, 0, 5]));
add_constraint(M, mate_offset_frame("servo.base_frame", "left_plate.top_frame", [30, 20, 0]));
add_modifier(M, "servo_screw_holes", "cut", "servo.screw_clearance", ["left_plate.solid"], "Holes for the servo's screws");
const d = check_design(M);
return {dof: d.design_dof, parts: d.parts, problems: d.problems.length, first: d.problems.map(p => p.message)};
