// Snap-fit enclosure, part 3: the assembly. The lid sits on the base's rim; its
// hooks reach into the windows and its holes line up with the bosses.
const E = "enclosure::Enclosure";
create_component(E, "Snap-fit enclosure: base and lid, closed. Origin at the centre of the base's outside bottom face, Z up.", {supply_method: "manufactured", manufacturing_process: "fdm"});
add_instance(E, "base", "enclosure::Base", {doc: "The open box"});
add_instance(E, "lid", "enclosure::Lid", {doc: "The lid, closed on the base"});
add_constraint(E, mate_fixed("base.rim_frame", "lid.underside_frame"));
declare_anchor(E, "base_seat", "frame", "origin", "Where the base stands");
add_constraint(E, mate_fixed("base.rim_frame", "translate(base_seat, 0mm, 0mm, 25mm)"));
// What this assembly relies on in its parts: four clearance holes in the lid, four pilot holes in the base.
declare_query(E, faces("lid_hole_walls", {instance: "lid", feature: "clearance_holes", role: "side"}, {count: 4}),
              "Walls of the lid's four clearance holes, over the bosses");
declare_query(E, faces("base_pilot_walls", {instance: "base", feature: "pilot_holes", role: "side"}, {count: 4}),
              "Walls of the base's four pilot holes");
return check_design(E);
