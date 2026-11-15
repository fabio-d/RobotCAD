# sketches
Building a Component from sketch to body: sketches, entities, profiles, extrude (straight and tapered), revolve, sweep, loft, fillet, chamfer, bevel.

## The sequence
1. create_component(name, doc, {supply_method: "manufactured", manufacturing_process: "fdm"}) - the doc says where the origin is and which way the axes point.
2. declare_dimension(...) for every size that matters; every dimension has a default.
3. create_material(...) once per material, and declare_layer(component, "solid", "material", "materials::PLA", doc).
4. create_sketch(component, "profile", "origin.xy").
5. add_sketch_entity(...) with point(), line(), rectangle(), circle(), arc(), bezier(), expression_curve().
   Equations in a sketch may use the sketch's entities, the Component's dimensions and its parameters
   (`outline.width = length` in a template Component).
   A rectangle is axis-aligned in the sketch and is one closed loop: members width, height, centre, corners
   (bottom_left, ...) and sides (bottom, right, top, left: lines). offset(outer, inner, "-wall") shrinks it on every side. Start near the intended shape: the solver goes to the nearest solution.
6. Constrain the sketch until its geometry has no freedom you did not intend (get_dof_report). Finish the sketch before step 7.
7. add_feature(component, extrude("body", {sketch: "profile", distance: "height", layer: "solid"})).
8. Verify: check_design, get_dof_report, render_sketch + attach.

## Sketch planes
origin.xy: sketch x = X, y = Y, normal +Z. origin.xz: x = X, y = Z, normal -Y. origin.yz: x = Y, y = Z, normal +X.
A declared plane anchor can be used too, e.g. declare_anchor(C, "floor_plane", "plane", "offset(origin.xy, wall)", doc).
Inside a sketch, `origin` is the plane's origin point and `x_axis`, `y_axis` are fixed reference lines.

## Entities and their members
- point p: p, p.x, p.y
- line l (direction start -> end): l.start, l.end, l.length
- circle c: c.centre, c.radius, c.diameter
- arc a (counter-clockwise): a.centre, a.radius, a.start, a.end, a.start_angle, a.end_angle
- bezier b: b.p0 ... b.pn (control points; b.start = p0, b.end = pn). Control points are sketch points, not anchors.
- expression curve e: x(t), y(t) over [t_from, t_to], sampled to `tolerance`; e.start, e.end. It has no unknowns.
Each entity adds design DOF until constrained: point 2, line 4, circle 3, arc 5, Bezier 2 per control point.

## Profiles
Curves whose end points coincide (constrain them with coincident) chain into closed loops. A feature names the loops
it uses with `profile`, each loop by any one of its entities. Selected loops inside other selected loops become holes
(even-odd). If the sketch has exactly one loop, profile may be omitted. A plate with an outline and many cutouts is
one sketch. Construction entities ({construction: true}) never form profiles.

## Extrude
distance: mm number or expression ("height", "wall * 2"). symmetric: half to each side. reverse: against the normal.
Geometry in one layer fuses into bodies; different layers never fuse. Problems (open loops, missing layer or material,
kernel failures) are reported at the end of the edit script, with the feature named. Selected loops whose outlines
cross each other are rejected by name: make them nested (a hole) or apart, or use two features.
taper: a draft angle in degrees. Every side face slopes by it; the profile is exact at the sketch plane (with
symmetric, it narrows both ways from there). Positive narrows the outline and widens holes away from the sketch;
negative does the opposite. A taper so steep that the faces meet before the far end is rejected with how far they
move: to end in a point, use a loft from a {point} section. Labels stay those of a straight extrude.

## Revolve
revolve(name, {sketch, axis, layer, angle?}). The axis is a line of the sketch, the sketch's own x_axis or y_axis, or
any axis anchor ("origin.z", a declared axis). The profile must lie on one side of the axis (it may touch it): a
profile that crosses it is rejected with how far it reaches on each side and where the axis is in the world. On a
sketch on origin.xz, sketch x is world +X and sketch y is world +Z (the edit reply says so for every new sketch), so
its y_axis is the world Z axis. A partial angle turns counter-clockwise seen from the axis' tip and gives start and
end faces.

## Path sweep
sweep(name, {sketch, path: {sketch, entities: [...]}, layer}) carries the profile along curves of another sketch,
listed in order from the path's start, consecutive ends coincident. The profile's plane must pass through the path's
start and be perpendicular to it there; the engine does not move it for you. A path that bends tighter than the
profile's size folds the solid and is rejected.

## Loft
loft(name, {sections, layer, ruled?}) skins a solid through closed outlines on different planes, in order:
`sections: ["inlet", "outlet"]` (each sketch's only loop), `{sketch, profile}` for a loop of a sketch with several,
and `{point: anchor}` as the first or last section to end in a tip. A camera's field of view is
`loft("view", {sections: [{point: "lens_point"}, "far_frame"], ruled: true, layer: "view"})` with a rectangle of the
image's proportions on a plane in front of the lens. Curves of consecutive sections are matched in loop order from
each loop's first entity: give the sections the same number of curves to avoid a twisted skin. ruled: flat faces
between sections (exact for a pyramid); otherwise a smooth skin. One outline per section: cut holes with another
feature or a modifier. Side faces carry the first outline section's entity names; start and end are the first and
last sections.

## Fillet and chamfer
fillet(name, {edges, radius, layer}) and chamfer(name, {edges, distance, layer}) take edges query anchors (guide
"labels"), evaluated on the layer as built by the steps before them (cuts included; guide "layers", Build order). Order matters: a fillet's rim query counts the
edges that exist at that point. Rounds that meet other rounds are hard for the kernel: round connected edges in one
feature when you can. A fillet on an outside edge is a round; on an inside corner it fills. A chamfer cuts a strip
of equal width off both faces.

## Bevel
bevel(name, {faces, hinge, angle, layer}) slopes whole faces: each face named by the faces query anchors turns about
the line where it meets the hinge plane, by `angle` degrees from where it is (positive removes material). The hinge
is a faces query naming one planar face (`plate_top`) or a plane anchor. A plate with all four sides sloped 30deg
under its top face: faces("plate_sides", {feature: "plate", role: "side"}, {count: 4}), hinge "plate_top". A
cylinder's side bevelled about its base becomes a cone. Neighbouring faces stretch or shrink to meet the sloped ones;
the faces keep their labels. A face parallel to the hinge plane cannot tilt about it.

## Example
```js
const C = "shapes::Washer";
create_component(C, "Flat washer. Origin at the centre of the bottom face, Z up.", {supply_method: "manufactured", manufacturing_process: "fdm"});
declare_dimension(C, "outer_radius", "mm", 6, "Outer radius");
declare_dimension(C, "inner_radius", "mm", 3.2, "Radius of the bore for an M6 bolt with clearance");
declare_dimension(C, "thickness", "mm", 1.6, "Thickness along Z");
create_material("materials::steel::Stainless", "#B8BCC0", "Stainless steel");
declare_layer(C, "washer", "material", "materials::steel::Stainless", "The washer itself");
create_sketch(C, "section", "origin.xy");
add_sketch_entity(C, "section", circle("rim", {radius: 6}));
add_sketch_entity(C, "section", circle("bore", {radius: 3}));
add_constraint(C, sketch("section", coincident("rim.centre", "origin")));
add_constraint(C, sketch("section", concentric("bore", "rim")));
add_constraint(C, sketch("section", equation("rim.radius = outer_radius")));
add_constraint(C, sketch("section", equation("bore.radius = inner_radius")));
add_feature(C, extrude("body", {sketch: "section", profile: ["rim", "bore"], distance: "thickness", layer: "washer"}));
return get_dof_report(C);   // design DOF 3: the three dimensions are free until fixed or exposed
```
