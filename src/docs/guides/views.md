# views
Seeing and measuring: render_view, measure, get_bounding_box.

Pictures catch gross errors; numbers establish correctness. Measure first, then look.

## measure(C, a, b)
Operands are anchors (`"cyl.top_frame"`, `"tip_point"`, `"origin.xy"`) or bodies (`{instance: "cyl"}`,
`{layer: "solid"}`, `{body: "cyl/solid"}`), all in C's frame.
- point to point: distance. Point to plane: signed_distance (+ on the normal side). Point to axis: distance to the line.
- axes and planes: angle_deg, and the distance when they are parallel.
- frame to frame: distance, and `transform` (b in a's frame: translation, rotation rows, axis and angle_deg).
- bodies: min_distance (0 when they touch or overlap), with the closest points.
- There is no mass, volume or centre of mass.

## get_bounding_box(C, {instance?, layer?})
The tight box in C's frame: min, max and size, in mm.

## render_view(C, options)
- `views: ["iso", "front", "top"]` gives one tiled image. The views are iso, front, back, top, bottom, left and right.
- `cameras: [{anchor: "camera.frame", fov: 60}]` puts the eye at a frame, looking along its +z with +y up.
- `items: {"cyl": {colour: "#FF0000"}, "cone": {style: "contour"}, "lid": {hidden: true}}`. An item is an instance
  path, a layer of C, or "instance/layer". Other keys: transparency 0..1, highlight, occlude: false (draw on top).
- `section: "origin.xz"` cuts away everything on the normal side of the plane.
- `anchors: ["cyl.top_frame"]` draws anchors with their names.
- `rulers: [{from: "origin", to: "cone.apex_point", colour: "#E07000", label: "height"}]` draws a ruler in its colour,
  marked only with its label (A, B, ... by default). Each ruler needs its own colour, distinct from the others and from
  the red, green and blue of anchor axes; good choices: #E07000 orange, #C000C0 magenta, #008C8C teal, #8C5A00 brown. The numbers are in the reply's table, per ruler: the true 3D distance and the distance as drawn in
  each image, so foreshortening is never misread and no number hides behind geometry. The attached image's label
  repeats them ("A = 35 mm").
- Reference instances and construction layers are ghosted.
- The image reaches you only through `attach(view, "label")`.
