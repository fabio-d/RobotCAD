# cables
Cables: defining one (section, wires), laying it through frames with a route, and measuring it.

## Two parts: the cable and its routes
A **cable** is defined once, in a library Component (e.g. `parts::servo::Lead`). The Component's section sketch holds
one circle per wire, on a plane normal to its X axis (`origin.yz`): the cable runs along X, and its ribbon lies across
Y. `define_cable(component, section, wires)` names the sketch and gives each wire (a circle) a material, whose colour
the wire is drawn in. A ribbon of three wires at 1.27 mm pitch is three circles at sketch x = -1.27, 0 and 1.27 mm.

A **route** lays a cable in an assembly: `add_route(component, name, {cable, from, via, to}, doc)`. It belongs in the
Component that sees both ends and every frame on the way: own anchors, or anchors its instances expose
(`"servo.cable_exit_frame"`). A route is not a part: it is not in the bill of materials, the exports or the
interference checks (yet), and cables have no length limit yet.

## Frames
Every frame along a cable says the same thing: **X** along the cable (the way it leaves `from`), **Y** across the
ribbon, **Z** normal to the ribbon's flat side.
- `from` and `to`: the two ends. The cable starts at `from`'s origin and ends at `to`'s.
- `via`: a corner the cable turns at, with a **bend radius** (of the centre line). Between frames the cable runs
  straight; at a via it follows an arc of that radius, tangent to both runs. So the via's origin is the corner the
  arc rounds: the cable passes inside it, not through it. A larger radius needs more straight run on both sides.
- The ribbon's direction: at each frame the ribbon lies along the frame's Y (projected normal to the cable). Between
  two frames it twists evenly, at most half a turn. The X axes of the vias are not used; those of `from` and `to` are
  compared with the first and last runs (get_route's start_angle and end_angle).

## Measuring: get_route
`get_route(component, "route" or "instance/route", {pose})` gives the length, each bend and each twist:
- a **flat** bend bends the ribbon through its thickness (the easy way); an **edgewise** bend bends it across its
  width (the stiff way); `axis_to_ribbon` is the angle between the bend's axis and the ribbon's Y (0 flat, 90
  edgewise);
- `innermost`: the smallest radius any wire's centre line takes in that bend; a bend whose wire would fold is refused;
- each twist: the angle about the direction of travel between two consecutive frames, and its rate in deg/mm.

The route is recomputed at every pose: it follows the frames when joints move, unlike a part.

## Seeing it
The wires are bodies named `<route>.<wire>`, drawn in their materials' colours, in views and images like any other
body (select one with `{body: "instance/route.wire"}`). get_bounding_box leaves them out unless the route is named as
the layer.
