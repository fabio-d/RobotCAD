// Labels through every supported operation [LBL-6]: extrude (plain, symmetric,
// reverse), revolve (full, partial), fusing in a layer, instance placement,
// merging instance layers, cut and intersect modifiers, through operands.
create_material("materials::PLA", "#E0C060", "PLA");

// A peg: a full revolution of a rectangle about the sketch's y axis.
const P = "lab::Peg";
create_component(P, "Round peg, axis along Z, base at the origin", {supply_method: "manufactured", manufacturing_process: "fdm"});
declare_layer(P, "body", "material", "materials::PLA", "The peg");
create_sketch(P, "section", "origin.xz");
add_sketch_entity(P, "section", rectangle("profile", {width: 3, height: 12, corner: [0, 0]}));
add_feature(P, revolve("turned", {sketch: "section", axis: "y_axis", layer: "body"}));
// A partial revolution: a quarter ring beside it, with start and end faces.
create_sketch(P, "fin_section", "origin.xz");
add_sketch_entity(P, "fin_section", rectangle("fin_profile", {width: 2, height: 2, corner: [3, 0]}));
add_feature(P, revolve("fin", {sketch: "fin_section", axis: "y_axis", angle: "90deg", layer: "body"}));
declare_anchor(P, "base_frame", "frame", "origin", "Centre of the peg's base, Z along the axis");
expose_anchor(P, "base_frame");
expose_layer(P, "body");

// A plate: symmetric extrude, a reversed boss, two pegs merged in, a through hole and an intersect.
const M = "lab::Plate";
create_component(M, "Plate with two pegs", {supply_method: "manufactured", manufacturing_process: "fdm"});
declare_layer(M, "plate", "material", "materials::PLA", "The plate with its pegs", {merge: ["peg_a.body", "peg_b.body"]});
declare_layer(M, "drill", "construction", {role: "operand"}, "Hole operand");
declare_layer(M, "trim", "construction", {role: "operand"}, "Keeps the plate inside this box");
create_sketch(M, "outline_sketch", "origin.xy");
add_sketch_entity(M, "outline_sketch", rectangle("outline", {width: 40, height: 20, centre: [0, 0]}));
add_feature(M, extrude("slab", {sketch: "outline_sketch", distance: 4, symmetric: true, layer: "plate"}));
create_sketch(M, "foot_sketch", "origin.xy");
add_sketch_entity(M, "foot_sketch", circle("foot_rim", {radius: 4, centre: [0, 0]}));
add_feature(M, extrude("foot", {sketch: "foot_sketch", distance: 6, reverse: true, layer: "plate"}));
create_sketch(M, "drill_sketch", "origin.xy");
add_sketch_entity(M, "drill_sketch", circle("bore", {radius: 1.5, centre: [-12, 0]}));
add_feature(M, extrude("drill_hole", {sketch: "drill_sketch", extent: "through", symmetric: true, layer: "drill"}));
create_sketch(M, "trim_sketch", "origin.xy");
add_sketch_entity(M, "trim_sketch", rectangle("trim_box", {width: 36, height: 30, centre: [0, 0]}));
add_feature(M, extrude("trim_block", {sketch: "trim_sketch", distance: 60, symmetric: true, layer: "trim"}));
for (const [name, x] of [["peg_a", 10], ["peg_b", -5]]) {
  add_instance(M, name, P, {doc: "A peg standing on the plate"});
  declare_anchor(M, name + "_seat", "frame", "translate(origin, " + x + "mm, 0mm, 2mm)", "Where the peg stands");
  add_constraint(M, mate_fixed(name + ".base_frame", name + "_seat"));
}
add_modifier(M, "drill_cut", "cut", "drill", ["plate"], "Hole through the plate");
add_modifier(M, "trim_ends", "intersect", "trim", ["plate"], "Trims the plate's ends");
return "ok";
