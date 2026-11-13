// A point held at a distance from a line: two branches (left or right of the line).
const C = "Main";
create_sketch(C, "s", "origin.xy");
add_sketch_entity(C, "s", line("base", {from: [0, 0], to: [10, 0]}));
add_sketch_entity(C, "s", point("p", {at: [5, 5]}));
add_constraint(C, sketch("s", coincident("base.start", "origin")));
add_constraint(C, sketch("s", horizontal("base")));
add_constraint(C, sketch("s", equation("base.length = 10mm")));
add_constraint(C, sketch("s", equation("p.x = 5mm")));
add_constraint(C, sketch("s", distance("p", "base", 5)), {name: "p_off_base", branch: "positive"});
return list_anchors(C);
