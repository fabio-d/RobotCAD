// A block below the X axis and a hole placed at a distance from a line: on the
// "positive" branch the hole is above the axis and misses the block.
const C = "Main";
create_material("materials::PLA", "#E0C060", "PLA");
declare_layer(C, "block", "material", "materials::PLA", "The block");
declare_layer(C, "drill", "construction", {role: "operand"}, "The hole's volume");
create_sketch(C, "outline_sketch", "origin.xy");
add_sketch_entity(C, "outline_sketch", rectangle("outline", {width: 20, height: 20, corner: [0, -20]}));
add_feature(C, extrude("block_body", {sketch: "outline_sketch", distance: 5, layer: "block"}));
create_sketch(C, "drill_sketch", "origin.xy");
add_sketch_entity(C, "drill_sketch", line("ref", {from: [0, 0], to: [20, 0]}));
add_sketch_entity(C, "drill_sketch", circle("bore", {radius: 2, centre: [10, 6]}));
add_constraint(C, sketch("drill_sketch", coincident("ref.start", "origin")));
add_constraint(C, sketch("drill_sketch", horizontal("ref")));
add_constraint(C, sketch("drill_sketch", equation("ref.length = 20mm")));
add_constraint(C, sketch("drill_sketch", equation("bore.radius = 2mm")));
add_constraint(C, sketch("drill_sketch", equation("bore.centre.x = 10mm")));
add_constraint(C, sketch("drill_sketch", distance("bore.centre", "ref", 6)), {name: "bore_offset", branch: "positive"});
add_feature(C, extrude("drill_hole", {sketch: "drill_sketch", profile: ["bore"], extent: "through", symmetric: true, layer: "drill"}));
add_modifier(C, "drill_cut", "cut", "drill", ["block"], "The hole through the block");
return "ok";
