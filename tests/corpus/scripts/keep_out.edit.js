// The servo keeps the space above it free (for its horn); a plate put there is reported.
const V = "demo::Servo";
declare_layer(V, "horn_space", "construction", {role: "keep_out"}, "Space the horn sweeps; must stay empty");
declare_anchor(V, "top_plane", "plane", "offset(origin.xy, 20mm)", "Top face of the case");
create_sketch(V, "horn_disc", "top_plane");
add_sketch_entity(V, "horn_disc", circle("sweep", {radius: 12}));
add_constraint(V, sketch("horn_disc", coincident("sweep.centre", "origin")));
add_constraint(V, sketch("horn_disc", radius("sweep", 12)));
add_feature(V, extrude("horn_volume", {sketch: "horn_disc", distance: 10, layer: "horn_space"}));
const M = "demo::Mount";
add_instance(M, "cover", "demo::Plate", {doc: "A cover plate, wrongly placed over the servo"});
add_constraint(M, mate_offset_frame("cover.top_frame", "left_plate.top_frame", [0, 0, 25]));
return check_design(M).problems.map(p => p.code + ": " + p.message);
