# labels
Face and edge labels, and query anchors: naming built geometry so it can be referenced and re-checked.

## Labels
Every face of a built body knows where it came from [LBL-1]. Its label is

    [instance/]feature:entity:role

- feature: the feature that made the face (`outer_block`).
- entity: the sketch curve that made it; a rectangle's sides are `outline.bottom`, `outline.right`, `outline.top`,
  `outline.left`. Faces made by the whole profile have no entity.
- role: `side` (made by a profile curve), `start` (the profile itself), `end` (its copy at the far end of an extrude
  or a partial revolve, the last section of a loft), `fillet` or `chamfer` (then the entity is the edge the face
  replaced). A taper or a bevel slopes faces without relabelling them.
- instance: present for faces that come from a child instance (`lid/outer_block:outline.top:side`).

Labels are carried through every later operation: fusing features in a layer, merging instance layers, modifier
cuts, placing instances [LBL-3]. A face that a cut splits keeps its label on every piece [LBL-4]; faces that become
one (two coplanar faces fused) keep all their labels. A face cut by a modifier's operand gets the operand's labels:
the walls of a hole are labelled by the feature that made the hole.

An edge is labelled by the two faces that meet there: `A | B`, sorted, with `#1`, `#2`... when the same two faces
meet in several separate edges [LBL-2]. Seam edges of round faces are not listed.

list_labels(C, {body: "walls", edges: true}) lists every face (labels, type, area, centre, normal for planes) and
edge of a body. Read it before writing a query: never guess labels.

## Query anchors
A query anchor is a named selection of faces or edges with an expected count [ANC-4]:

    declare_query(C, faces("lid_top_face", {feature: "lid_plate", role: "end"}), "Top face of the lid, +Z");
    declare_query(C, edges("lid_rim", {of: "lid_top_face"}, {count: 4}), "The four edges around the top face");
    declare_query(C, edges("wall_seam", {between: [{feature: "wall", role: "side"}, "lid_top_face"]}, {count: "any"}), "...");

- faces(name, selector, {count}): selector fields feature, entity, role, instance; each left out means any. entity
  `outline` also matches `outline.top`.
- edges(name, {between: [a, b]}, {count}): edges where face a meets face b. edges(name, {of: a}): the whole boundary
  of face a. A face is a declared faces query (by name) or an inline selector.
- count: exactly 1 by default [QRY-3]; a number N; or "any" (at least one). Be strict: the count is what catches an
  edit that splits or removes the geometry you rely on.

When a query finds the wrong count, the error lists what it does match, with labels and centres [QRY-4]: fix the
selector or the count in one step.

## Referential integrity
Every edit re-checks every query anchor, in the edited Component and in every Component that uses it [REF-1, REF-5].
An edit that makes a query vanish, split or change its count is rejected, naming the query, what happened and the
Component it breaks. That can refuse an edit to a small part because of a fillet far above it; that is intended.
Change both in one edit script if the change is wanted.

A query used by a fillet or chamfer is evaluated on the geometry just before that feature (the fillet replaces the
edges it rounds); every other query is evaluated on the finished geometry, after merges and modifiers.

## What query anchors can and cannot do
They are read-only inputs [ORD-3]: use them in fillet, chamfer and bevel, measure (measure(C, "lid_top_face", ...)),
render_view highlight and list_anchors. They cannot place anything: no mates, sketch planes or anchor expressions,
because the geometry they come from is built from the very values a mate would change. For placing, declare an
analytic anchor from the same dimensions.
