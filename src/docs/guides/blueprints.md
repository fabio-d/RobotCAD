# blueprints
Reference images to trace over: adding them, image coordinates, scale, checking, and what to prepare first.

## What a blueprint is
A blueprint is a member of a Component: a reference image (a technical drawing, a dimensioned sketch, a photo taken
square-on) lying on a plane of the Component, for you and the user to trace geometry over. It is saved with the
Component (the image as a file next to it, `<Name>.blueprint.<name>.<format>`), undoable, and listed in the outline.
It is never geometry: never built, exported, measured or checked. Only the open Component's own blueprints are drawn;
an instance's are not.

## Prepare the images first
RobotCAD places an image exactly as you say. It does not detect, align, straighten or rescale anything. So before
adding images, prepare them (with your own image tools, or ask the user for prepared files):

- crop each to the view it shows, and straighten it: a square-on view, never a perspective photo of a drawing;
- when there are several views of one object (front, side, top), make them **consistent**: each centred on the same
  point of the object (its origin, or the centre of its bounding box) and at the **same scale** (the same mm per
  pixel). Then every view takes the same `origin` and the same scale rule, and the views agree with each other and
  with the model.

If the views are not consistent, say so to the user instead of guessing offsets view by view.

## Adding one: the add_blueprint tool
add_blueprint is a direct tool (like export_mesh), not a script function: it reads an image file.

    add_blueprint {component: "Main", name: "front_drawing", image: "/path/front.png", on: "front",
                   width: 320, doc: "Front view from the maker's datasheet, rev B"}

- `on`: a standard view (front, back, left, right, top, bottom: the plane through the Component's origin, facing that
  view, with that view's right and up: front = X right, Z up; top = X right, Y up), or a frame anchor (its XY plane,
  seen from +Z: image right = X, up = Y). A frame anchor moves with the design, and with joints.
- Image coordinates are **normalised**: [u, v] from 0 to 1, (0, 0) the top-left corner of the whole file, (1, 1)
  the bottom-right, whatever its size in pixels. Never pixels.
- `origin`: the image point placed at the plane's origin; default [0.5, 0.5], the centre (right for prepared,
  centred images).
- The scale, one of:
  - `width`: the real width, in mm, of the **whole** image (all its pixels, before any crop);
  - `scale: {from: [u, v], to: [u, v], distance: mm}`: two image points and their real distance, e.g. the two ends
    of a dimension line.
- `crop: [u0, v0, u1, v1]`: show only part of the image (coordinates still refer to the whole file).
- `opacity`: 0..1, default 0.6.
- `replace: true` changes an existing blueprint; only the fields given change (the image stays unless you give one).

Remove one with `remove_member(C, "blueprint", name)`. An anchor a blueprint lies on cannot be removed while it is
used.

## Looking at it
- `render_view(C, {view: "front"})` draws a blueprint on "front" behind the Component; `view: "blueprint:<name>"` looks
  straight at any blueprint (for one on a frame anchor). Options: `blueprints: {scene_opacity: 0.4}` shows the drawing
  through your geometry to compare edges, `{opacity: 0.3}` fades the drawing, `{over: true}` draws it on top,
  `blueprints: false` leaves it out. The reply's `blueprints` lists the ones drawn.
- Zoom on part of it: `render_view(C, {view: "blueprint:side_drawing", region: [0.6, 0.1, 0.9, 0.4]})` frames
  exactly that part of the image ([u0, v0, u1, v1], normalised like `crop`, (0, 0) top-left), with the Component
  drawn over it at the same scale: read a small dimension, or compare a detail edge for edge. Every view of the call
  must then be a "blueprint:<name>" view; a larger width and height show more of the image's pixels.
- The window draws it behind the model in an orthographic view looking straight at it; double-clicking its outline
  row turns the view there.
- list_blueprints(C) gives each one's plane, pixels, size in mm, mm per pixel, origin, crop and the corners of the
  shown part in the Component's frame, and the view to use.

## Checking the scale
Check the scale against a dimension printed on the drawing before tracing: measure the dimension's two ends on the
image (in normalised coordinates), compute their distance with the mm per pixel from list_blueprints, and compare.
If it is off, fix it with `replace: true` and `scale: {from, to, distance}` on that dimension.

## Tracing
Read sizes from the drawing's printed dimensions wherever it has them, and use the image only for what is not
dimensioned. Make the geometry from your own sketches and constraints as usual; then render with
`scene_opacity` to compare outlines, and note in the Component (add_note) which drawing and revision you traced.
