// Snap-fit enclosure, part 1: the base (DESIGN_DOC 16.11, 17.4 step 2).
// An open box with rounded vertical corners and a rounded bottom rim, four
// screw bosses left standing by the cavity's profile, a pilot hole in each
// boss, and a snap window in each long wall for the lid's hooks.
create_material("materials::ABS", "#3C6E9E", "Acrylonitrile butadiene styrene, injection moulded");
const B = "enclosure::Base";
create_component(B, "Base of the snap-fit enclosure: an open box. Origin at the centre of the outside bottom face, Z up, X along the length.", {supply_method: "manufactured", manufacturing_process: "fdm"});
const dims = [
  ["length", 80, "Outside length along X"], ["width", 50, "Outside width along Y"], ["height", 25, "Outside height along Z, floor to rim"],
  ["wall", 2, "Wall thickness"], ["floor", 2, "Floor thickness"], ["corner_radius", 5, "Outside radius of the vertical corners"],
  ["boss_radius", 3.5, "Outside radius of a screw boss"], ["boss_inset", 6.5, "Distance of a boss axis from the outside faces, in X and Y"],
  ["pilot_radius", 1.25, "Radius of the pilot hole for an M3 self-tapping screw"], ["pilot_depth", 12, "Depth of a pilot hole from the rim"],
  ["window_width", 10, "Length of a snap window along X"], ["window_height", 3, "Height of a snap window"],
  ["window_top", 2, "Distance from the rim down to the top of a snap window"]];
for (const [n, v, d] of dims) {
  declare_dimension(B, n, "mm", v, d);
  add_constraint(B, equation(n + " = " + v + "mm"), {name: "fix_" + n});
}
declare_layer(B, "shell", "material", "materials::ABS", "The moulded base: walls, floor and bosses");
declare_layer(B, "cavity", "construction", {role: "operand"}, "Inside of the box, open at the top; its holes leave the bosses standing");
declare_layer(B, "pilots", "construction", {role: "operand"}, "Pilot holes in the bosses");
declare_layer(B, "windows", "construction", {role: "operand"}, "Snap windows through the long walls");

// Outer block with rounded vertical corners and a rounded bottom rim.
create_sketch(B, "outline_sketch", "origin.xy");
add_sketch_entity(B, "outline_sketch", rectangle("outline", {width: 80, height: 50, centre: [0, 0]}));
add_constraint(B, sketch("outline_sketch", coincident("outline.centre", "origin")));
add_constraint(B, sketch("outline_sketch", equation("outline.width = length")));
add_constraint(B, sketch("outline_sketch", equation("outline.height = width")));
add_feature(B, extrude("shell_block", {sketch: "outline_sketch", distance: "height", layer: "shell"}));
declare_query(B, edges("corner_edges", {between: [{feature: "shell_block", role: "side"}, {feature: "shell_block", role: "side"}]}, {count: 4}),
              "The four vertical outside corners");
add_feature(B, fillet("corner_round", {edges: "corner_edges", radius: "corner_radius", layer: "shell"}));
declare_query(B, faces("bottom_face", {feature: "shell_block", role: "start"}), "Outside bottom face, normal -Z");
declare_query(B, edges("bottom_rim", {of: "bottom_face"}, {count: 8}), "Edges around the bottom face: four straight, four round");
add_feature(B, fillet("bottom_round", {edges: "bottom_rim", radius: 1, layer: "shell"}));

// The cavity: the inner outline with four boss circles as holes, from the floor up past the rim.
declare_anchor(B, "floor_plane", "plane", "offset(origin.xy, floor)", "Top of the floor inside the box, normal +Z");
create_sketch(B, "cavity_sketch", "floor_plane");
add_sketch_entity(B, "cavity_sketch", rectangle("inner_outline", {width: 76, height: 46, centre: [0, 0]}));
add_constraint(B, sketch("cavity_sketch", coincident("inner_outline.centre", "origin")));
add_constraint(B, sketch("cavity_sketch", equation("inner_outline.width = length - 2 * wall")));
add_constraint(B, sketch("cavity_sketch", equation("inner_outline.height = width - 2 * wall")));
const corners = [["front_left", -1, -1], ["front_right", 1, -1], ["back_right", 1, 1], ["back_left", -1, 1]];
for (const [n, sx, sy] of corners) {
  add_sketch_entity(B, "cavity_sketch", circle("boss_" + n, {radius: 3.5, centre: [sx * 33.5, sy * 18.5]}));
  add_constraint(B, sketch("cavity_sketch", equation("boss_" + n + ".radius = boss_radius")));
  add_constraint(B, sketch("cavity_sketch", equation("boss_" + n + ".centre.x = " + sx + " * (length / 2 - boss_inset)")));
  add_constraint(B, sketch("cavity_sketch", equation("boss_" + n + ".centre.y = " + sy + " * (width / 2 - boss_inset)")));
}
add_feature(B, extrude("cavity_block", {sketch: "cavity_sketch", profile: ["inner_outline", "boss_front_left", "boss_front_right", "boss_back_right", "boss_back_left"],
                                         distance: "height", layer: "cavity"}));
declare_query(B, edges("cavity_corners", {between: [{feature: "cavity_block", entity: "inner_outline"}, {feature: "cavity_block", entity: "inner_outline"}]}, {count: 4}),
              "The four inside vertical corners of the cavity");
add_feature(B, fillet("cavity_corner_round", {edges: "cavity_corners", radius: "corner_radius - wall", layer: "cavity"}));
add_modifier(B, "hollow", "cut", "cavity", ["shell"], "Hollows the box, leaving walls, floor and bosses");

// Pilot holes, down from the rim.
declare_anchor(B, "rim_plane", "plane", "offset(origin.xy, height)", "Plane of the rim, normal +Z");
create_sketch(B, "pilot_sketch", "rim_plane");
for (const [n, sx, sy] of corners) {
  add_sketch_entity(B, "pilot_sketch", circle("pilot_" + n, {radius: 1.25, centre: [sx * 33.5, sy * 18.5]}));
  add_constraint(B, sketch("pilot_sketch", equation("pilot_" + n + ".radius = pilot_radius")));
  add_constraint(B, sketch("pilot_sketch", equation("pilot_" + n + ".centre.x = " + sx + " * (length / 2 - boss_inset)")));
  add_constraint(B, sketch("pilot_sketch", equation("pilot_" + n + ".centre.y = " + sy + " * (width / 2 - boss_inset)")));
}
add_feature(B, extrude("pilot_holes", {sketch: "pilot_sketch", profile: corners.map(c => "pilot_" + c[0]), distance: "pilot_depth", reverse: true, layer: "pilots"}));
add_modifier(B, "drill_pilots", "cut", "pilots", ["shell"], "Pilot holes for the lid screws");

// Snap windows through both long walls.
create_sketch(B, "window_sketch", "origin.xz");
add_sketch_entity(B, "window_sketch", rectangle("window", {width: 10, height: 3, centre: [0, 21.5]}));
add_constraint(B, sketch("window_sketch", equation("window.centre.x = 0mm")));
add_constraint(B, sketch("window_sketch", equation("window.centre.y = height - window_top - window_height / 2")));
add_constraint(B, sketch("window_sketch", equation("window.width = window_width")));
add_constraint(B, sketch("window_sketch", equation("window.height = window_height")));
add_feature(B, extrude("window_cut", {sketch: "window_sketch", extent: "through", symmetric: true, layer: "windows"}));
add_modifier(B, "open_windows", "cut", "windows", ["shell"], "Snap windows for the lid's hooks");

// What the lid and the assembly rely on.
declare_anchor(B, "rim_frame", "frame", "translate(origin, 0mm, 0mm, height)", "Centre of the rim plane, axes as the base's");
expose_anchor(B, "rim_frame");
expose_layer(B, "shell");
declare_query(B, faces("pilot_walls", {feature: "pilot_holes", role: "side"}, {count: 4}), "Walls of the four pilot holes");
declare_query(B, faces("window_frames", {feature: "window_cut"}, {count: "any"}), "Faces of the two snap windows");
return check_design(B);
