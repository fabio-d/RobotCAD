# mates
Placing instances: the mate vocabulary, DOF, branches, spin.

Mates are Component-level constraints between anchors: an instance's exposed anchors, or this Component's own
(`origin`, `origin.xy`, declared anchors). Add them with `add_constraint(C, mate_...(...))`, without `sketch()`.
The first reference's instance is the one that moves.

| Mate | Anchors | DOF removed |
|---|---|---|
| mate_fixed(a, b) | frame, frame | 6 |
| mate_offset_frame(a, b, [dx, dy, dz]) | frame, frame (offset along b's axes) | 6 |
| mate_coincident(p, q) | point, point | 3 |
| mate_plane_coincident(a, b) | plane, plane | 3 |
| mate_coaxial(a, b) | axis, axis | 4 |
| mate_point_on_line(p, axis) | point, axis | 2 |
| mate_parallel(a, b) | two axes or two planes | 2 |
| mate_point_on_plane(p, plane) | point, plane | 1 |
| mate_distance_point_plane(p, plane, d) | signed, + on the normal side | 1 |
| mate_distance_along_axis(p, q, axis, d) | (p - q) along the axis | 1 |
| mate_angle_about_axis(a, b, axis, angle) | angle from b's direction to a's | 1 |
| mate_tangent(a, b) | surface and plane, or two surfaces | 1 |
| mate_symmetric(a, b, plane) | points 3, planes 3, axes 4 | 3 or 4 |

Write a frame's members as `f.origin` (point), `f.x` / `f.y` / `f.z` (axes) and `f.xy` / `f.xz` / `f.yz` (planes).
Surfaces are anchors declared as `cylinder(axis, r)` or `sphere(point, r)`.

## Mirrored frames
A frame of a mirrored instance, or one made with mirror(), is left-handed. mate_fixed and mate_offset_frame need two
frames of the same handedness: a mirrored frame and an ordinary one are refused, because no rigid placement can make
them coincide. Mate it to a mirrored frame (`mirror(ordinary_frame, plane)`) or with points, axes and planes
(guide "mirroring").

## The simplest attachment
One `mate_fixed` between two exposed frames removes all 6 DOF. Prefer it. Use the fine-grained mates when a part must
keep some freedom, or when it is placed by features rather than by a frame.

## Names
A mate without `{name}` is named after its type and its references in full, every character that is not a letter or
digit written as `_`: `mate_fixed("servo.bottom_frame", "seat")` is `mate_fixed_servo_bottom_frame_seat`. The reply of
add_constraint gives it. If you will change or remove the mate later, name it yourself: `{name: "servo_on_seat"}`.

## Redundancy
Each mate must remove exactly its count, or it is rejected [RED-2]. After `mate_coaxial` (4), a `mate_coincident` of
two points on the axis removes only 1 of 3: "removes 1 of 3; 2 already fixed by `coaxial_...`". Use
`mate_point_on_plane` or `mate_distance_along_axis`, which remove exactly the 1 that is missing.

## Branches
Coaxial, parallel and plane-coincident mates have two branches: the same direction or the opposite one. Tangent
mates have two branches as well: which side, or external versus internal. If both branches are possible, the script
stops with candidates and preview images; rerun with `{candidate: "A"}` or an affinity. Better, choose up front by
the branch's name: `add_constraint(S, mate_coaxial(a, b), {branch: "same_direction"})`.
- coaxial, parallel axes: `same_direction`, `opposite_direction`
- plane-coincident: `same_normal`, `facing` (normals opposed, the planes face each other)
- parallel planes: `same_normal`, `opposite_normal`
- tangent to a plane: `positive` (on the normal side), `negative`; two surfaces: `external`, `internal` The chosen branch is kept by
the stored values. When a mate is added, the moving instance may be turned to start on the requested branch.

## The spin that never shows
A cylinder mated coaxially can still spin about its axis. Nothing visible changes, but it is a design DOF, reported
as "`cyl` is free to rotate about `cyl.axis`". Nothing removes it automatically. Add
`mate_angle_about_axis("cyl.base_frame.x", "origin.x", "origin.z", 0)` and add a note saying why.

## Checking
After every mate, read `design_dof` in the reply, measure what you placed (`measure`), and look (`render_view`).
