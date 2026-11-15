// DESIGN_DOC 16.4: the pan-tilt camera head (milestone 5 reference model).
// A servo hides its own joint; the head mates parts to servo bodies and horns
// and exposes the two shafts as `pan` and `tilt`, remapped so that 0 means
// "looking forward, level".
create_material("materials::PLA", "#D8C8A0", "PLA, printed");
create_material("materials::Servo", "#303030", "Servo case plastic");

// A centred block on a plane, w along the plane's X, d along its Y, h along its normal.
function block(C, sk, plane, layer, feat, w, d, h, doc) {
  create_sketch(C, sk, plane);
  add_sketch_entity(C, sk, rectangle(sk + "_rect", {width: w, height: d, centre: [0, 0]}));
  add_constraint(C, sketch(sk, coincident(sk + "_rect.centre", "origin")));
  add_constraint(C, sketch(sk, equation(sk + "_rect.width = " + w + "mm")));
  add_constraint(C, sketch(sk, equation(sk + "_rect.height = " + d + "mm")));
  add_feature(C, extrude(feat, {sketch: sk, distance: h, layer: layer}));
}

const CASE = "pantilt::ServoCase";
create_component(CASE, "Case of a micro servo. Origin at the bottom centre, Z up (towards the shaft), shaft offset +5.5 mm in Y.", {supply_method: "manufactured", manufacturing_process: "fdm"});
declare_layer(CASE, "case", "material", "materials::Servo", "The servo case");
block(CASE, "footprint", "origin.xy", "case", "case_block", 12, 23, 22, "");
declare_anchor(CASE, "shaft_frame", "frame", "translate(origin, 0mm, 5.5mm, 22mm)", "Shaft axis at the top face, Z out of the case");
expose_anchor(CASE, "shaft_frame");
expose_anchor(CASE, "origin", {as: "mount_frame"});

const HORN = "pantilt::ServoHorn";
create_component(HORN, "Round servo horn. Origin at the hub's bottom centre on the shaft axis, Z along the shaft, away from the servo.", {supply_method: "manufactured", manufacturing_process: "fdm"});
declare_layer(HORN, "horn", "material", "materials::Servo", "The horn disc");
block(HORN, "disc_sketch", "origin.xy", "horn", "disc", 16, 16, 2, "");
declare_anchor(HORN, "arm_frame", "frame", "translate(origin, 0mm, 0mm, 2mm)", "Top of the horn, where parts are screwed on; Z away from the servo");
expose_anchor(HORN, "origin", {as: "hub_frame"});
expose_anchor(HORN, "arm_frame");

const SERVO = "pantilt::Servo";
create_component(SERVO, "Micro servo: case and horn with the shaft joint. Origin at the case bottom centre, Z towards the horn.", {supply_method: "manufactured", manufacturing_process: "fdm"});
add_instance(SERVO, "body", CASE, {doc: "The case"});
add_instance(SERVO, "horn", HORN, {doc: "The horn on the shaft"});
add_constraint(SERVO, mate_fixed("body.mount_frame", "origin"));
add_joint(SERVO, "shaft", "revolute", "body.shaft_frame", "horn.hub_frame",
          {range: [0, 180], motor: true, doc: "Output shaft; 90 is mid travel, positive counter-clockwise seen from the horn"});
define_pose(SERVO, "home", {shaft: 90}, "Mid travel");
expose_joint(SERVO, "shaft");
expose_anchor(SERVO, "body.mount_frame", {as: "mount_frame"});
expose_anchor(SERVO, "horn.arm_frame", {as: "horn_frame"});

const BASE = "pantilt::Base";
create_component(BASE, "Base plate of the head. Origin at the bottom centre, Z up.", {supply_method: "manufactured", manufacturing_process: "fdm"});
declare_layer(BASE, "plate", "material", "materials::PLA", "The base plate");
block(BASE, "plate_sketch", "origin.xy", "plate", "plate", 60, 60, 4, "");
declare_anchor(BASE, "pan_seat_frame", "frame", "translate(origin, 0mm, -5.5mm, 4mm)", "Where the pan servo stands, so its shaft is over the plate centre; Z up");
expose_anchor(BASE, "pan_seat_frame");
expose_anchor(BASE, "origin", {as: "bottom_frame"});

const BR = "pantilt::PanBracket";
create_component(BR, "L bracket on the pan horn. Origin at the bottom centre of its foot, on the pan axis, Z up.", {supply_method: "manufactured", manufacturing_process: "fdm"});
declare_layer(BR, "bracket", "material", "materials::PLA", "Foot and upright, one printed piece");
block(BR, "foot_sketch", "origin.xy", "bracket", "foot", 40, 16, 3, "");
declare_anchor(BR, "upright_plane", "plane", "translate(origin, 18.5mm, 0mm, 3mm)", "Bottom of the upright, on top of the foot at +X");
block(BR, "upright_sketch", "upright_plane", "bracket", "upright", 3, 16, 30, "");
declare_anchor(BR, "tilt_mount_frame", "frame", "rotate(translate(origin, 17mm, -5.5mm, 18mm), y, -90deg)",
               "Where the tilt servo's case bottom sits: on the upright's inner face, Z pointing -X (the tilt shaft)");
expose_anchor(BR, "origin", {as: "horn_seat_frame"});
expose_anchor(BR, "tilt_mount_frame");

const CR = "pantilt::TiltCradle";
create_component(CR, "Cradle carrying the camera. Origin at the centre of the face screwed to the tilt horn, Z away from the horn.", {supply_method: "manufactured", manufacturing_process: "fdm"});
declare_layer(CR, "cradle", "material", "materials::PLA", "Cradle plate and camera block");
declare_layer(CR, "field_of_view", "construction", {role: "keep_out"}, "What the camera sees: must stay empty");
block(CR, "cradle_sketch", "origin.xy", "cradle", "cradle_plate", 20, 20, 3, "");
declare_anchor(CR, "fov_plane", "plane", "offset(origin.yz, 10mm)", "Edge of the cradle at +X, normal +X: the camera looks along +X");
block(CR, "fov_sketch", "fov_plane", "field_of_view", "view_cone", 16, 16, 40, "");
declare_anchor(CR, "lens_point", "point", "translate(origin, 10mm, 0mm, 3mm)", "Centre of the camera lens, at the +X edge of the cradle");
expose_anchor(CR, "origin", {as: "horn_seat_frame"});
expose_anchor(CR, "lens_point");

const H = "pantilt::PanTiltHead";
create_component(H, "Pan-tilt camera head. Origin at the bottom centre of the base, Z up.", {supply_method: "manufactured", manufacturing_process: "fdm"});
add_instance(H, "base", BASE, {doc: "Base plate"});
add_instance(H, "pan_servo", SERVO, {doc: "Pan servo, shaft vertical"});
add_instance(H, "pan_bracket", BR, {doc: "Bracket turned by the pan servo"});
add_instance(H, "tilt_servo", SERVO, {doc: "Tilt servo on the bracket, shaft horizontal"});
add_instance(H, "cradle", CR, {doc: "Camera cradle on the tilt horn"});
add_constraint(H, mate_fixed("base.bottom_frame", "origin"));
add_constraint(H, mate_fixed("pan_servo.mount_frame", "base.pan_seat_frame"));
add_constraint(H, mate_fixed("pan_bracket.horn_seat_frame", "pan_servo.horn_frame"));
add_constraint(H, mate_fixed("tilt_servo.mount_frame", "pan_bracket.tilt_mount_frame"));
add_constraint(H, mate_fixed("cradle.horn_seat_frame", "tilt_servo.horn_frame"));
expose_joint(H, "pan_servo.shaft", {as: "pan", remap: "pan = shaft - 90deg", range: [-90, 90]});
expose_joint(H, "tilt_servo.shaft", {as: "tilt", remap: "tilt = -(shaft - 90deg)", range: [-80, 60]});
define_pose(H, "home", {pan: 0, tilt: 0}, "Looking forward, level");
define_pose(H, "look_left_up", {pan: 60, tilt: 40}, "Turned left and raised");
return get_mechanism(H).text;
