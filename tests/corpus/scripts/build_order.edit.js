// [BLD-1] Steps in order: a block, the cavity cut, a boss added after the cut (it
// fuses with the wall and floor), a pilot hole cut through the boss, and a
// fillet on the rim of that hole (an edge made by a cut).
const C = "Main";
create_material("materials::ABS", "#3C6E9E", "ABS");
declare_layer(C, "shell", "material", "materials::ABS", "The box");
declare_layer(C, "cavity", "construction", {role: "operand"}, "Inside of the box");
declare_layer(C, "pilot", "construction", {role: "operand"}, "Pilot hole");
create_sketch(C, "outline_sketch", "origin.xy");
add_sketch_entity(C, "outline_sketch", rectangle("outline", {width: 40, height: 30, centre: [0, 0]}));
add_feature(C, extrude("block", {sketch: "outline_sketch", distance: 20, layer: "shell"}));
declare_anchor(C, "floor_plane", "plane", "offset(origin.xy, 2mm)", "Top of the floor, normal +Z");
create_sketch(C, "cavity_sketch", "floor_plane");
add_sketch_entity(C, "cavity_sketch", rectangle("inner", {width: 36, height: 26, centre: [0, 0]}));
add_feature(C, extrude("cavity_block", {sketch: "cavity_sketch", distance: 30, layer: "cavity"}));
add_modifier(C, "hollow", "cut", "cavity", ["shell"], "Hollows the box");
// The boss, in the corner, overlapping both walls: added after the cut, so it stays.
create_sketch(C, "boss_sketch", "floor_plane");
add_sketch_entity(C, "boss_sketch", circle("boss", {radius: 4, centre: [-16, -11]}));
add_feature(C, extrude("boss_post", {sketch: "boss_sketch", distance: 18, layer: "shell"}));
// The pilot hole, cut after the boss.
declare_anchor(C, "rim_plane", "plane", "offset(origin.xy, 20mm)", "Rim, normal +Z");
create_sketch(C, "pilot_sketch", "rim_plane");
add_sketch_entity(C, "pilot_sketch", circle("pilot_hole", {radius: 1.25, centre: [-16, -11]}));
add_feature(C, extrude("pilot_volume", {sketch: "pilot_sketch", distance: 10, reverse: true, layer: "pilot"}));
add_modifier(C, "drill", "cut", "pilot", ["shell"], "Pilot hole in the boss");
// A chamfer on the hole's rim: the edge between the rim and the hole wall, both made by cuts.
declare_query(C, edges("pilot_rim", {between: [{feature: "pilot_volume", role: "side"}, {feature: "boss_post", role: "end"}]}),
              "Rim of the pilot hole");
add_feature(C, chamfer("pilot_lead_in", {edges: "pilot_rim", distance: 0.4, layer: "shell"}));
return "ok";
