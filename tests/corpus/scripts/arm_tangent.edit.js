const A = "mech::Arm";
create_component(A, "Finger that pushes the flap and flips the switch.", {supply_method: "manufactured", manufacturing_process: "fdm"});
declare_dimension(A, "reach", "mm", 55, "Hub centre to tip centre");
create_sketch(A, "profile", "origin.xz");
add_sketch_entity(A, "profile", circle("hub_outline", {centre: [0, 0], radius: 8}));
add_sketch_entity(A, "profile", bezier("finger_top", [[8, 2], [20, 6], [35, 6], [50, 4]]));
add_constraint(A, sketch("profile", coincident("hub_outline.centre", "origin")));
add_constraint(A, sketch("profile", tangent("finger_top", "hub_outline")));
