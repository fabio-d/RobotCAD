// DESIGN_DOC 16.1: the fine-grained alternative to the second mate_fixed.
const S = "shapes::Stack2";
create_component(S, "The stack placed with fine-grained mates.", {supply_method: "manufactured", manufacturing_process: "fdm"});
add_instance(S, "cyl",  "shapes::Cylinder", {doc: "Lower section"});
add_instance(S, "cone", "shapes::Cone",     {doc: "Pointed upper section"});
add_constraint(S, mate_fixed("cyl.bottom_frame", "origin"));
add_constraint(S, mate_coaxial("cone.axis", "cyl.axis"), {candidate: "A"});
add_constraint(S, mate_point_on_plane("cone.base_frame.origin", "cyl.top_frame.xy"));
return get_dof_report(S);
