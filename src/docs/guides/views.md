# views
Seeing and measuring: render_view, measure, get_bounding_box.

Pictures catch gross errors; numbers establish correctness. Measure first, then look.

## measure(C, a, b)
Operands are anchors (`"cyl.top_frame"`, `"tip_point"`, `"origin.xy"`) or bodies (`{instance: "cyl"}`,
`{layer: "solid"}`, `{body: "cyl/solid"}`), all in C's frame.
- point to point: distance. Point to plane: signed_distance (+ on the normal side). Point to axis: distance to the line.
- axes and planes: angle_deg, and the distance when they are parallel.
- frame to frame: distance, and `transform` (b in a's frame: translation, rotation rows, axis and angle_deg).
- bodies: min_distance (0 when they touch or overlap), with the closest points. `{instance}` alone is that
  instance's parts, as in get_bounding_box: its construction bodies (a hole's cutting volume, a keep-out) count only
  with `{instance, include_construction: true}` or when you name their layer.
- There is no mass, volume or centre of mass.

## get_bounding_box(C, {instance?, layer?})
The tight box in C's frame: min, max and size, in mm. Parts only by default: ghosted operands, keep-outs and reference
instances count only when you name their layer or pass include_construction: true. A child's layer is
{instance: "box_a", layer: "walls"} or {layer: "box_a/walls"}.

## Probing holes and walls
There is no volume and no face query, but a point tells a lot: measure(C, point, {instance: "box_a"}) gives 0 and
`inside: true` when the point is inside the material, and otherwise the distance to the nearest surface. A point
on a hole's axis at mid-thickness of a plate gives the hole's radius; a point in the middle of a cavity gives the
distance to the nearest wall. Write the point as an anchor expression, e.g. "translate(origin, 12mm, 0mm, 1mm)".

## render_view(C, options)
- `views: ["iso", "front", "top"]` gives one tiled image. Each standard view, as seen on the image:
  - front: looking along +Y; X to the right, Z up. back: looking along -Y; X to the left, Z up.
  - top: looking down -Z; X to the right, Y up. bottom: looking up +Z, as if the object were tipped towards you;
    X to the right, Y down.
  - left: looking along +X; Y to the left, Z up. right: looking along -X; Y to the right, Z up.
  - iso: from the +X, -Y, +Z side; Z up.
- `cameras: [{anchor: "camera.frame", fov: 60}]` puts the eye at a frame, looking along its +z with +y up.
- `cameras: [{eye: [120, -120, 90], look_at: "peg.top_point", fov: 20}]` puts the eye at a point (an anchor expression or
  [x, y, z] mm) looking at another; `look_at` also turns a frame camera. `up: [x, y, z]` sets the image's up (default
  +Z). A smaller fov zooms in.
- `region: [u0, v0, u1, v1]` zooms every view onto that part of the image it would show without it (normalised, 0, 0
  top left): render once, then look closer at a detail, e.g. `{view: "top", region: [0.5, 0, 1, 0.5]}` for the top
  right quarter.
- `items: {"cyl": {colour: "#FF0000"}, "cone": {style: "contour"}, "lid": {hidden: true}}`. An item is an instance
  path, a layer of C, or "instance/layer". Other keys: transparency 0..1, highlight, occlude: false (draw on top).
- `section: "origin.xz"` cuts away everything on the normal side of the plane.
- `anchors: ["cyl.top_frame"]` draws anchors with their names.
- `rulers: [{from: "origin", to: "cone.apex_point", colour: "#E07000", label: "height"}]` draws a ruler in its colour,
  marked only with its label (A, B, ... by default). Each ruler needs its own colour, distinct from the others and from
  the red, green and blue of anchor axes; good choices: #E07000 orange, #C000C0 magenta, #008C8C teal, #8C5A00 brown. The numbers are in the reply's table, per ruler: the true 3D distance and the distance as drawn in
  each image, so foreshortening is never misread and no number hides behind geometry. The attached image's label
  repeats them ("A = 35 mm").
- `highlight: [{query: "lid_rim", colour: "#C000C0"}]` shows a query anchor (guide "labels"): its faces in that
  colour, its edges as thick lines drawn on top (also where hidden), and a letter at each match (one letter when
  there are many). The reply's `highlights` table gives, per letter, the query and the labels it found. Labels are
  never all drawn in the image: use list_labels for the full list.
- Reference instances are ghosted. Construction layers (operands, keep-outs) are hidden; `construction: true` shows
  them ghosted, and naming one in `items` shows it in that style.
- The image reaches you only through `attach(view, "label")`.
- Blueprints (a Component's reference images, get_guide("blueprints")) are drawn behind the Component in an
  orthographic view looking straight at them: their standard view, or `view: "blueprint:<name>"`.
  `{blueprints: {scene_opacity: 0.4}}` shows the drawing through your geometry, `{opacity: 0.3}` fades it,
  `{over: true}` draws it on top, `blueprints: false` leaves it out.

## Mesh tolerance (how finely bodies are drawn)
Views, render_view and export_mesh draw bodies as triangle meshes. The mesh tolerance is how far a mesh may be from
the true surface. The default, **0.05 mm, suits small parts only** (a few cm to a few dm). For anything bigger set a
coarser one: `set_mesh_tolerance(C, 0.5)` for the whole Component, or `{layer: "body_shell"}` for one layer (a car body
coarse, its badge fine). A body with a curved face more than 20000 times its tolerance across (1 m at 0.05 mm) is refused
when the script ends, with the tolerance to set: at the default it would need millions of triangles, minutes to draw
and gigabytes of memory. Flat faces mesh to a few triangles at any size, so big flat plates and beams are fine. Geometry, measure, check_design and check_motion are exact and never use the mesh.
