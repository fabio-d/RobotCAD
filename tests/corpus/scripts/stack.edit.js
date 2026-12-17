// The stack: cylinder and cone assembled with fixed mates.
const S = "shapes::Stack";
create_component(S, "A cylinder with a cone on top, sharing one radius.", {supply_method: "manufactured", manufacturing_process: "fdm"});
add_instance(S, "cyl",  "shapes::Cylinder", {doc: "Lower section"});
add_instance(S, "cone", "shapes::Cone",     {doc: "Pointed upper section"});
add_constraint(S, mate_fixed("cyl.bottom_frame", "origin"));
add_constraint(S, mate_fixed("cone.base_frame", "cyl.top_frame"));
add_constraint(S, equation("cyl.radius = cone.radius"));
expose_dimension(S, "cyl.radius",  {as: "radius"});
expose_dimension(S, "cyl.height",  {as: "shaft_height"});
expose_dimension(S, "cone.height", {as: "tip_height"});
expose_anchor(S, "cyl.bottom_frame", {as: "base_frame"});
expose_anchor(S, "cyl.top_frame",    {as: "seam_frame"});
expose_anchor(S, "cone.apex_point",  {as: "apex_point"});
return get_dof_report(S);
