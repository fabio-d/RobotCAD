// Chamfer then fillet on a block, edges found by query anchors [FT-4, LBL-5].
const C = "Main";
create_material("materials::PLA", "#E0C060", "PLA");
declare_layer(C, "solid", "material", "materials::PLA", "The body");
create_sketch(C, "base", "origin.xy");
add_sketch_entity(C, "base", rectangle("outline", {width: 40, height: 20, centre: [0, 0]}));
add_feature(C, extrude("block", {sketch: "base", distance: 10, layer: "solid"}));
declare_query(C, faces("block_top", {feature: "block", role: "end"}), "Top face");
declare_query(C, edges("top_rim", {of: "block_top"}, {count: 5}), "Edges around the top");
declare_query(C, edges("front_left_edge", {between: [{feature: "block", entity: "outline.bottom"}, {feature: "block", entity: "outline.left"}]}), "Vertical edge at front left");
add_feature(C, chamfer("corner_bevel", {edges: "front_left_edge", distance: 2, layer: "solid"}));
add_feature(C, fillet("top_round", {edges: "top_rim", radius: 3, layer: "solid"}));
return "ok";
