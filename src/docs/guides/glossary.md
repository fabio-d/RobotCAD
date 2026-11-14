# glossary
The words of this program. Several differ from what you will assume. Read this first.

## Words that are easy to get wrong

| Word | Meaning here | Common mistake |
|---|---|---|
| Component | A reusable definition, like a class. A grouping, not a physical piece. | Calling it a "part", "assembly" or "object". |
| Part | One body in a material layer: a real, manufactured piece. | Using "part" for a Component. |
| Body | One connected solid, real or not. | Using body and part interchangeably; a construction body is not a part. |
| Instance | One use of a Component inside another Component. | Calling it a "component", "copy" or "object". |
| Anchor | A named geometric reference: point, axis, plane, frame. | Calling it a "control point" (that is a Bezier control point), "datum" or "connector". |
| Parameter | A template value bound when a Component is instantiated. Flows down. | Using "parameter" for any number. |
| Dimension | A continuous value with a unit, found by solving. | Calling it a "parameter" or "variable". |
| Expose | Make a member public to the parent level. | Saying "export". |
| Export | Write a file for use outside the program (STL, OBJ, STEP, URDF). | Using it for visibility. |
| Mate | A constraint between anchors of different instances that removes design DOF. | Calling it a "joint". |
| Mirrored instance | An instance that is the mirror image of its Component (add_instance {mirror}): the other-hand part, a different manufactured part. | Making a second Component for the other side; mirroring a symmetric part (turn it instead) or a bought part. |
| Mirrored frame | A left-handed frame: one of a mirrored instance, or one made with mirror(frame, plane). Mates (fixed) and joints only to mirrored frames. | Expecting it to fix to an ordinary frame, or an axis to be flipped to make it fit. |
| Blueprint | A reference image (drawing, photo) a Component carries on a plane, to trace over (add_blueprint tool). Never geometry. | Expecting RobotCAD to align or scale several views: prepare them centred and at one scale first. |
| Joint | A relation between two links that deliberately leaves motion. | Calling a rigid attachment a "joint". |
| Link | A maximal set of bodies that cannot move relative to each other. Computed. | Thinking a link is one Component or one body. |
| Envelope | A construction body covering everything a moving set of bodies passes through. | Calling it a "sweep". |
| Sweep | A path-sweep feature: a profile moved along a path. | Using it for motion envelopes. |
| Fillet | Any rounded edge, made by fillet(): a round on an outside edge (convex, removes material) or a fillet proper in an inside corner (concave, adds material). | Looking for a separate "round" feature: a round is a fillet on an outside edge. |
| Chamfer | A small flat cut along an edge, equal setback on both faces, made by chamfer(); most of each face stays. | Using chamfer to slope a whole face: that is a bevel. |
| Bevel | A whole face sloped about a hinge line, made by bevel(); no square part of that face is left. | Calling a small corner cut a bevel (that is a chamfer). |
| Taper | Side faces of an extrude sloped by a draft angle (extrude {taper}); "draft" in moulding. | Looking for a separate draft feature. |
| Loft | A solid skinned through outlines on different planes, or from a point to an outline (a pyramid, a field of view). | Using a sweep for a change of cross-section. |
| Operand | The body a modifier cuts or intersects with. | Calling it the "tool" (a tool is an MCP tool). |
| Revision | One in-memory undo snapshot of the whole project. | Calling it a "state" or "commit". |
| Pose | A set of joint variable values. | Calling it a "state" or "position". |
| Layer | A named set of bodies inside a Component. Not a drawing layer. | Assuming it is only for visibility. |

The word "object" is not a term here and is not used.

## Naming members
Name by place, not by count. Four screw bosses are `boss_front_left`, `boss_front_right`, `boss_back_left`,
`boss_back_right`, not `boss_1` .. `boss_4`: a reader (and the next session) can tell which one is meant without
looking, and an error message naming one points at a place. Use the words of the Component's frame: front/back
(-y/+y), left/right (-x/+x), bottom/top (-z/+z), or the side of a named feature (`bore_inner`, `rim_outer`).
Numbers are right only for a long uniform series whose position is its index: gear teeth (`tooth_17`), vent slots
(`vent_slot_4`). Then write a note saying where counting starts and which way it runs, e.g. "teeth are numbered from
0 at +x, counter-clockwise seen from +z".

## Project structure
- Project: a root directory. Folder: a directory, acting as a namespace.
- Element: anything that lives in a folder, one file each: Components and materials (imports later).
- Qualified name: folder::sub::Name. Library: a read-only directory of elements (later milestone).
- Revision: one in-memory undo snapshot, not a file on disk (save writes the current one).

## Definition and use
- Component, Template Component (has parameters), Main (by convention the output; nothing special).
- Instance, reference instance, instance path `a/b/c.member`.
- Member: anything named inside a Component; private unless exposed. Doc: its required description. Note: optional searchable text.

## Values
- Parameter, Dimension, Placement (position and orientation of an instance).
- Expression: a formula in the expression language (guide "expressions").
- Resolved value: the solved value of a dimension or sketch value, stored and used as the start of the next solve.
- Design DOF: freedom left in dimensions and placements; must reach zero for a finished design. Joint DOF: freedom left deliberately by joints. Fully constrained: zero design DOF.

## Geometry
- Sketch: a planar drawing on a plane anchor. Sketch entity: point, line, arc, circle, Bezier curve, expression curve.
- Feature: an operation that makes geometry: extrude (straight or tapered), revolve, sweep, loft, fillet, chamfer,
  bevel (import later).
- Layer: material layer (has a material) or construction layer (role operand or keep_out). Geometry in one layer fuses.
- Material: an element with a name and a colour, nothing else.
- Modifier, operand (milestone 3); envelope, snapshot: later milestones.

## Motion
- Joint: deliberate motion between two links (revolute, prismatic, ...); one variable per DOF, each with a range.
- Link: everything mated together; computed (get_mechanism). Fixed link: the one holding the Component's origin.
- Pose: named joint values; `home` is required and is where geometry is evaluated. Joint DOF: freedom left by joints.
- Exposed joint: a child's joint made public, optionally renamed and remapped (`tilt = -(shaft - 90deg)`).
- Face, edge, vertex; label: the provenance name of a face or edge (milestone 4).

## References
- Anchor; frame (position and full orientation); origin (a Component's own frame).
- Analytic anchor (from dimensions and sketch entities), derived anchor (from other anchors), query anchor (found on built geometry, milestone 4), fitted anchor (on an imported mesh, later).

## Relations
- Constraint: anything the solver enforces. Sketch constraint, mate, equation.
- Check: an inequality or test; removes no DOF; a violation rejects the edit.
- Joint, coupling (later milestones).

## Solving and feedback
- Branch: one of several distinct solutions. Candidate: a branch offered to you to choose. Affinity: a one-off preference to pick a branch; not stored.
- Proposal: a change that needs your explicit choice. Rejection: a refused edit with a reason. Flag: a notice that is not an error. Problem: any rejection, flag or failed check.

## Inspection
- View: a 3D rendering. Drawing: a 2D orthographic output (later). Ruler: a measurement drawn in a view.
- Monitor: the user's log of your MCP calls, each linked to the revision it produced.
