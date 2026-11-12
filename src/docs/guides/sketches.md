# sketches
Building a Component from sketch to body: sketches, entities, profiles, extrude.

## The sequence
1. create_component(name, doc) - the doc says where the origin is and which way the axes point.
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
kernel failures) are reported at the end of the edit script, with the feature named.

## Example
```js
const C = "shapes::Washer";
create_component(C, "Flat washer. Origin at the centre of the bottom face, Z up.");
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
