// A 3 m boom on a 2 m mast: large levers (the traced wheel loader's lift arms failed past 6 degrees).
create_material("materials::Steel", "#707880", "Steel");
function block(C, sk, plane, layer, feat, w, d, h) {
  create_sketch(C, sk, plane);
  add_sketch_entity(C, sk, rectangle(sk + "_rect", {width: w, height: d, centre: [0, 0]}));
  add_constraint(C, sketch(sk, coincident(sk + "_rect.centre", "origin")));
  add_constraint(C, sketch(sk, equation(sk + "_rect.width = " + w + "mm")));
  add_constraint(C, sketch(sk, equation(sk + "_rect.height = " + d + "mm")));
  add_feature(C, extrude(feat, {sketch: sk, distance: h, layer: layer}));
}
const MAST = "crane::Mast";
create_component(MAST, "Mast. Origin at the bottom centre, Z up.", {supply_method: "manufactured", manufacturing_process: "fdm"});
declare_layer(MAST, "steel", "material", "materials::Steel", "The mast");
block(MAST, "foot", "origin.xy", "steel", "mast", 200, 200, 2000);
declare_anchor(MAST, "pivot_frame", "frame", "rotate(translate(origin, 0mm, 0mm, 2000mm), x, 90deg)", "Boom pivot at the top; Z along -Y");
expose_anchor(MAST, "pivot_frame");
expose_anchor(MAST, "origin", {as: "foot_frame"});
const BOOM = "crane::Boom";
create_component(BOOM, "Boom, 3 m. Origin at its centre, X along it; the pivot is at the +X end.", {supply_method: "manufactured", manufacturing_process: "fdm"});
declare_layer(BOOM, "steel", "material", "materials::Steel", "The boom");
block(BOOM, "section", "origin.xy", "steel", "boom", 3000, 100, 100);
declare_anchor(BOOM, "pivot_frame", "frame", "rotate(translate(origin, 1500mm, 0mm, 0mm), x, 90deg)", "Pivot at the +X end; Z along -Y");
expose_anchor(BOOM, "pivot_frame");
const C = "crane::Crane";
create_component(C, "Mast and luffing boom.", {supply_method: "manufactured", manufacturing_process: "fdm"});
add_instance(C, "mast", MAST, {doc: "The mast"});
add_instance(C, "boom", BOOM, {doc: "The boom"});
add_constraint(C, mate_fixed("mast.foot_frame", "origin"));
add_joint(C, "luff", "revolute", "mast.pivot_frame", "boom.pivot_frame", {range: [-80, 80], motor: true, doc: "Boom angle; 0 horizontal"});
define_pose(C, "home", {luff: 0}, "Horizontal");
