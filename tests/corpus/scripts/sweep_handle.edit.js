// A round rod carried along a path of two lines and an arc [FT-3].
const C = "Main";
create_material("materials::PLA", "#E0C060", "PLA");
declare_layer(C, "solid", "material", "materials::PLA", "The handle");
create_sketch(C, "route", "origin.xz");
add_sketch_entity(C, "route", line("leg_a", {from: [0, 0], to: [0, 20]}));
add_sketch_entity(C, "route", arc("bend", {centre: [10, 20], radius: 10, start_angle: 90, end_angle: 180}));
add_sketch_entity(C, "route", line("leg_b", {from: [10, 30], to: [30, 30]}));
create_sketch(C, "section", "origin.xy");
add_sketch_entity(C, "section", circle("rod", {radius: 3, centre: [0, 0]}));
add_feature(C, sweep("handle", {sketch: "section", path: {sketch: "route", entities: ["leg_a", "bend", "leg_b"]}, layer: "solid"}));
return "ok";
