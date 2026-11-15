// Snap-fit enclosure, part 2: the lid. A plate with rounded corners and top rim,
// two lip segments that locate it between the base's bosses, a snap hook on each
// lip that catches in the base's window, and four screw clearance holes.
const L = "enclosure::Lid";
create_component(L, "Lid of the snap-fit enclosure. Origin at the centre of the plate's underside, Z up (out of the box), X along the length.", {supply_method: "manufactured", manufacturing_process: "fdm"});
const dims = [
  ["length", 80, "Outside length along X (as the base)"], ["width", 50, "Outside width along Y (as the base)"],
  ["thickness", 2, "Plate thickness"], ["corner_radius", 5, "Radius of the vertical corners (as the base)"],
  ["base_wall", 2, "Wall thickness of the base the lip fits into"], ["fit_clearance", 0.2, "Gap between the lip and the base's walls"],
  ["lip_wall", 1.5, "Thickness of a lip segment"], ["lip_depth", 5, "How far a lip segment reaches down into the base"],
  ["lip_length", 46, "Length of a lip segment along X, clear of the bosses"],
  ["hook_width", 9.6, "Length of a snap hook along X"], ["hook_height", 2.6, "Height of a snap hook"],
  ["hook_top", 2.2, "Distance from the plate's underside down to the top of a hook"],
  ["boss_inset", 6.5, "Distance of the base's boss axes from the outside faces"], ["clearance_radius", 1.7, "Clearance hole for an M3 screw"]];
for (const [n, v, d] of dims) {
  declare_dimension(L, n, "mm", v, d);
  add_constraint(L, equation(n + " = " + v + "mm"), {name: "fix_" + n});
}
declare_layer(L, "plate", "material", "materials::ABS", "The moulded lid: plate, lip and hooks");
declare_layer(L, "clearance", "construction", {role: "operand"}, "Screw clearance holes through the plate");

// Plate, rounded corners, rounded top rim.
create_sketch(L, "plate_sketch", "origin.xy");
add_sketch_entity(L, "plate_sketch", rectangle("outline", {width: 80, height: 50, centre: [0, 0]}));
add_constraint(L, sketch("plate_sketch", coincident("outline.centre", "origin")));
add_constraint(L, sketch("plate_sketch", equation("outline.width = length")));
add_constraint(L, sketch("plate_sketch", equation("outline.height = width")));
add_feature(L, extrude("plate_block", {sketch: "plate_sketch", distance: "thickness", layer: "plate"}));
declare_query(L, edges("plate_corners", {between: [{feature: "plate_block", role: "side"}, {feature: "plate_block", role: "side"}]}, {count: 4}),
              "The four vertical corners of the plate");
add_feature(L, fillet("plate_corner_round", {edges: "plate_corners", radius: "corner_radius", layer: "plate"}));
declare_query(L, faces("top_face", {feature: "plate_block", role: "end"}), "Outside (top) face of the lid, normal +Z");
declare_query(L, edges("top_rim", {of: "top_face"}, {count: 8}), "Edges around the top face");
add_feature(L, fillet("top_round", {edges: "top_rim", radius: 0.8, layer: "plate"}));

// Two lip segments below the plate, along the long walls.
create_sketch(L, "lip_sketch", "origin.xy");
for (const [n, s] of [["front", -1], ["back", 1]]) {
  add_sketch_entity(L, "lip_sketch", rectangle("lip_" + n, {width: 46, height: 1.5, centre: [0, s * 22.05]}));
  add_constraint(L, sketch("lip_sketch", equation("lip_" + n + ".width = lip_length")));
  add_constraint(L, sketch("lip_sketch", equation("lip_" + n + ".height = lip_wall")));
  add_constraint(L, sketch("lip_sketch", equation("lip_" + n + ".centre.x = 0mm")));
  add_constraint(L, sketch("lip_sketch", equation("lip_" + n + ".centre.y = " + s + " * (width / 2 - base_wall - fit_clearance - lip_wall / 2)")));
}
add_feature(L, extrude("lip", {sketch: "lip_sketch", profile: ["lip_front", "lip_back"], distance: "lip_depth", reverse: true, layer: "plate"}));

// Snap hooks: blocks on the outside of each lip, reaching into the base's windows.
for (const [n, s] of [["front", -1], ["back", 1]]) {
  declare_anchor(L, "hook_" + n + "_plane", "plane", "offset(origin.xz, " + (s > 0 ? "-" : "") + "(width / 2 - fit_clearance))",
                 "Outer face of the " + n + " hook, " + (s > 0 ? "at +Y, normal -Y (into the box)" : "at -Y, normal -Y (out of the box)"));
  create_sketch(L, "hook_" + n + "_sketch", "hook_" + n + "_plane");
  add_sketch_entity(L, "hook_" + n + "_sketch", rectangle("hook_" + n + "_profile", {width: 9.6, height: 2.6, centre: [0, -3.5]}));
  add_constraint(L, sketch("hook_" + n + "_sketch", equation("hook_" + n + "_profile.width = hook_width")));
  add_constraint(L, sketch("hook_" + n + "_sketch", equation("hook_" + n + "_profile.height = hook_height")));
  add_constraint(L, sketch("hook_" + n + "_sketch", equation("hook_" + n + "_profile.centre.x = 0mm")));
  add_constraint(L, sketch("hook_" + n + "_sketch", equation("hook_" + n + "_profile.centre.y = -(hook_top + hook_height / 2)")));
  // From the outer face inward to the middle of the lip.
  add_feature(L, extrude("hook_" + n, {sketch: "hook_" + n + "_sketch", distance: "base_wall + lip_wall / 2", reverse: s < 0, layer: "plate"}));
}

// Clearance holes over the base's bosses.
create_sketch(L, "clearance_sketch", "origin.xy");
const corners = [["front_left", -1, -1], ["front_right", 1, -1], ["back_right", 1, 1], ["back_left", -1, 1]];
for (const [n, sx, sy] of corners) {
  add_sketch_entity(L, "clearance_sketch", circle("hole_" + n, {radius: 1.7, centre: [sx * 33.5, sy * 18.5]}));
  add_constraint(L, sketch("clearance_sketch", equation("hole_" + n + ".radius = clearance_radius")));
  add_constraint(L, sketch("clearance_sketch", equation("hole_" + n + ".centre.x = " + sx + " * (length / 2 - boss_inset)")));
  add_constraint(L, sketch("clearance_sketch", equation("hole_" + n + ".centre.y = " + sy + " * (width / 2 - boss_inset)")));
}
add_feature(L, extrude("clearance_holes", {sketch: "clearance_sketch", profile: corners.map(c => "hole_" + c[0]), extent: "through", symmetric: true, layer: "clearance"}));
add_modifier(L, "drill_clearance", "cut", "clearance", ["plate"], "Clearance holes for the four screws");

declare_anchor(L, "underside_frame", "frame", "origin", "Centre of the plate's underside, axes as the lid's; sits on the base's rim");
expose_anchor(L, "underside_frame");
expose_layer(L, "plate");
return check_design(L);
