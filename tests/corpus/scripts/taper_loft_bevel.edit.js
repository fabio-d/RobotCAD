// Tapered extrudes, lofts and bevels [FT-1, FT-7, FT-8].
create_material("materials::PLA", "#E0C060", "PLA");

// A square frustum: a 20 mm square tapered 10deg over 10 mm.
const F = "lab::Frustum";
create_component(F, "Square frustum, base on the XY plane", {supply_method: "manufactured", manufacturing_process: "fdm"});
declare_layer(F, "solid", "material", "materials::PLA", "The body");
create_sketch(F, "base", "origin.xy");
add_sketch_entity(F, "base", rectangle("outline", {width: 20, height: 20, centre: [0, 0]}));
add_feature(F, extrude("frustum", {sketch: "base", distance: 10, taper: 10, layer: "solid"}));

// A ring with a bore, tapered 5deg both ways from its middle plane: the outside narrows, the bore widens.
const R = "lab::Ring";
create_component(R, "Tapered ring, middle plane on XY", {supply_method: "manufactured", manufacturing_process: "fdm"});
declare_layer(R, "solid", "material", "materials::PLA", "The body");
create_sketch(R, "section", "origin.xy");
add_sketch_entity(R, "section", circle("rim", {radius: 10}));
add_sketch_entity(R, "section", circle("bore", {radius: 4}));
add_feature(R, extrude("ring", {sketch: "section", profile: ["rim", "bore"], distance: 6, symmetric: true, taper: 5, layer: "solid"}));

// A viewing frustum: a loft from the lens point to a 40 x 30 rectangle 60 mm ahead.
const V = "lab::View";
create_component(V, "Camera field of view, lens at the origin looking along +Z", {supply_method: "manufactured", manufacturing_process: "fdm"});
declare_layer(V, "view", "construction", {role: "keep_out"}, "Field of view; must stay empty");
declare_anchor(V, "far_plane", "plane", "offset(origin.xy, 60mm)", "Far end of the view");
create_sketch(V, "far", "far_plane");
add_sketch_entity(V, "far", rectangle("frame", {width: 40, height: 30, centre: [0, 0]}));
add_feature(V, loft("cone", {sections: [{point: "origin"}, "far"], ruled: true, layer: "view"}));

// A round-to-rectangle nozzle.
const N = "lab::Nozzle";
create_component(N, "Round inlet to rectangular outlet", {supply_method: "manufactured", manufacturing_process: "fdm"});
declare_layer(N, "solid", "material", "materials::PLA", "The body");
declare_anchor(N, "outlet_plane", "plane", "offset(origin.xy, 20mm)", "Outlet");
create_sketch(N, "inlet", "origin.xy");
add_sketch_entity(N, "inlet", circle("round", {radius: 8}));
create_sketch(N, "outlet", "outlet_plane");
add_sketch_entity(N, "outlet", rectangle("slot", {width: 16, height: 4, centre: [0, 0]}));
add_feature(N, loft("nozzle", {sections: ["inlet", "outlet"], layer: "solid"}));

// A 40 x 20 x 5 plate whose four sides slope 30deg, hinged on the top face.
const P = "lab::Plate";
create_component(P, "Plate with bevelled sides", {supply_method: "manufactured", manufacturing_process: "fdm"});
declare_layer(P, "solid", "material", "materials::PLA", "The body");
create_sketch(P, "outline_sketch", "origin.xy");
add_sketch_entity(P, "outline_sketch", rectangle("outline", {width: 40, height: 20, centre: [0, 0]}));
add_feature(P, extrude("plate", {sketch: "outline_sketch", distance: 5, layer: "solid"}));
declare_query(P, faces("plate_top", {feature: "plate", role: "end"}), "Top face");
declare_query(P, faces("plate_sides", {feature: "plate", role: "side"}, {count: 4}), "The four sides");
add_feature(P, bevel("side_bevel", {faces: "plate_sides", hinge: "plate_top", angle: 30, layer: "solid"}));
return "ok";
