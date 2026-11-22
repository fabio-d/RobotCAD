# cables
Cables: defining one (section, wires, limits), laying it through frames with a route (corners and through frames),
measuring it, and the checks.

## Two parts: the cable and its routes
A **cable** is defined once, in a library Component (e.g. `parts::servo::Lead`). The Component's section sketch holds
one circle per wire, on a plane normal to its X axis (`origin.yz`): the cable runs along X, and its ribbon lies across
Y. `define_cable(component, section, wires)` names the sketch and gives each wire (a circle) a material, whose colour
the wire is drawn in. A ribbon of three wires at 1.27 mm pitch is three circles at sketch x = -1.27, 0 and 1.27 mm.

A wire may also be any other **closed loop** of the section, named by any of its entities (as extrude's `profile`)
[CAB-8]. Draw a jacketed cable as its jacket alone: one body, not a row of overlapping circles.
- A flat oval mains cord or a flat telephone cord: two lines and two arcs (a stadium).
- A flat flex cable (FFC/FPC): a thin rectangle or rounded rectangle.
Lines and arcs are swept exactly; other curves as a polyline. The bend limits and the checks below work the same; a
loop's "centre line" is its centroid, and a bend folds it when its outline reaches the bend's centre. Name each loop
once; a wire inside another wire's loop (conductors inside a jacket) would overlap it, so draw one or the other.

The cable's **limits** come from its datasheet, as options of define_cable; a limit not given is not checked:
```js
define_cable("parts::servo::Lead", "section", wires, {min_bend_radius: {flat: 3, edgewise: 10}, max_twist: 4});
```
- `min_bend_radius`: the smallest radius of the innermost wire's centre line, bent `flat` (through the ribbon's
  thickness, the easy way) and `edgewise` (across its width, the stiff way), in mm or a length expression. A bend in
  between is held to a blend of the two.
- `max_twist`: the fastest twist of the ribbon about its length, in degrees per mm.

A **route** lays a cable in an assembly: `add_route(component, name, {cable, from, via, to, length?}, doc)`. It belongs
in the Component that sees both ends and every frame on the way: own anchors, or anchors its instances expose
(`"servo.cable_exit_frame"`). A route is not a part: it is not in the bill of materials or the exports.

`length` is optional: give it only for a cable with a fixed length (a bought servo lead); check_design then says when
the path needs more (`cable_too_short`). Leave it out for a cable made to measure, and read the length it needs from
get_route.

## Frames
Every frame along a cable says the same thing: **X** along the cable, **Y** across the ribbon, **Z** normal to the
ribbon's flat side.
- `from` and `to`: the two ends. The cable starts at `from`'s origin and ends at `to`'s.
- `via`: the frames on the way, in order. Each is one of two kinds, and they are different things:

| | corner: `{anchor, bend_radius}` | through frame: `{anchor, through: true}` |
|---|---|---|
| The cable at the frame's origin | does **not** touch it: it rounds the corner, passing inside it | passes **through** it |
| The frame's X | not used | the cable's direction there |
| Next to it | straight runs, joined by an arc of the bend radius | a smooth curve to a through frame or an end |
| Use it for | a cable held on one part: a groove, a channel, a turn around a post | where a cable leaves one part and enters another, especially across a joint |

To move or turn a frame of a route, declare its anchor again with `{replace: true}`: it keeps its name and exposure,
so the route follows (no unexpose, remove and expose).

- **Corner**: between frames the cable runs straight; at a corner it follows an arc of the given bend radius (of the
  centre line), tangent to both runs. The corner's origin is where the two straight runs would meet; the arc cuts
  inside it. A larger radius needs more straight run on both sides.
- **Through frame** [CAB-7]: the cable passes through the origin along the frame's +X. Between a through frame and its
  neighbour, when that neighbour is `from`, `to` or another through frame (not a corner), the cable is a **curve**: it
  leaves the first frame along its X and arrives at the second along its X, smoothly (a cubic Bezier, its handles a
  third of the distance between the frames). When the frames move with a pose, the curve follows. Next to a corner, the
  span stays straight: put the through frame where the straight run already points along its X, e.g. at a groove's
  exit with X along the groove (otherwise check_design reports `cable_kink`).
- Across a joint: a through frame at the exit of the groove on one part and another at the entry of the groove on the
  other part, both exposed by their parts, with X along the grooves. The curve between them is recomputed at every pose.
- The ribbon's direction: at each frame the ribbon lies along the frame's Y (projected normal to the cable). Between
  two frames it twists evenly, at most half a turn; it does not twist inside a corner's arc. The X of `from` and `to`
  is compared with the way the cable leaves and arrives (get_route's start_angle and end_angle); next to a through frame
  they are 0, since the curve follows them.

## Measuring: get_route
`get_route(component, "route" or "instance/route", {pose})` gives the length (what the cable needs, `length_limit` when
the route has a length), each bend and each twist:
- a **flat** bend bends the ribbon through its thickness (the easy way); an **edgewise** bend bends it across its
  width (the stiff way); `axis_to_ribbon` is the angle between the bend's axis and the ribbon's Y (0 flat, 90
  edgewise);
- each bend is a `corner` or a `curve` (a curve gives `via` and `to`, its tightest radius and its total turn);
- `innermost`: the smallest radius any wire's centre line takes in that bend; a bend whose wire would fold is refused;
  with the cable's limits, `limit` and `margin` (innermost - limit: negative is too tight);
- each twist: the angle about the direction of travel between two consecutive frames, and its rate in deg/mm.

The route is recomputed at every pose: it follows the frames when joints move, unlike a part.

## Seeing it
The wires are bodies named `<route>.<wire>`, drawn in their materials' colours, in views and images like any other
body (select one with `{body: "instance/route.wire"}`). get_bounding_box leaves them out unless the route is named as
the layer.

## Checks
check_design (and the Problems pane) checks every route at the pose, as **warnings** (the edit is applied) [CAB-6]:
- `cable_bend_too_tight`: a corner or curve whose innermost wire bends tighter than the cable's min_bend_radius;
- `cable_twist_too_fast`: a twist faster than max_twist;
- `cable_too_short`: the path needs more than the route's length;
- `cable_kink`: a straight run meets a through frame more than 2 degrees off its X;
- `cable_interference` (check_design only, like parts' interference): a wire overlaps a part or another route's wire.
  Touching is allowed: each wire is tested at 99 % of its diameter (a loop: scaled to 99 % about its centroid), so a
  lead lying in a groove of exactly its size is fine. The wires of one route are not tested against each other.

Not yet: these checks across motion (check_motion); a cable's shape from its length (a loop of spare cable).
