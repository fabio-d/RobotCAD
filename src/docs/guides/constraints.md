# constraints
Constraints, the DOF report, starting values, moving free elements, and what "no solution found" means.

## Kinds
- Sketch constraints between entities: coincident (2 DOF), point_on_curve (1), horizontal/vertical (1), parallel (1),
  perpendicular (1), tangent (1), equal (1), symmetric (2), midpoint (2), concentric (2), distance (1), angle (1),
  radius/diameter (1), offset (2 for lines, 3 for circles), equation (1).
- Equations over dimensions at Component level: add_constraint(C, equation("a + b = 100mm")).
- `c := f(a, b)` is a one-way definition: it defines dimension c and removes nothing from a and b.
- Mates between instances come in milestone 2; joints later.
Every accepted constraint removes exactly its nominal DOF (guide "redundancy").

## The DOF report
get_dof_report(C) lists design DOF by primitive path, never by alias: `section.outline.radius`, `radius`.
- "`x` is unconstrained": one free value.
- "`section.p` is free to move in the sketch plane (2 DOF)".
- "1 free DOF among `a`, `b`": coupled freedom (e.g. after a + b = 100mm).
- "(shared with ...)": values tied by a plain equality are one unknown.
A Component is finished when its design DOF is 0. Until then it still evaluates and renders with current values.
Nothing removes a DOF for you: a circle's centre that may slide is a DOF even if it looks harmless.

## Counts are estimates
The count comes from a numeric rank. At special configurations - tangent curves, collinear points, zero-size
geometry, coincidence written as distance 0 - it is wrong; the report says "count unreliable here". Coincidence is
always coordinate equations, never distance = 0, so that case does not arise; distance 0 is rejected.

## Starting values and the nearest solution
Every solve starts from the stored resolved values (or defaults) and lands on the nearest solution. That is how a chosen
branch persists, and why one large jump in a value can land somewhere else than several small steps. Stored values
are part of the design: saved, undone and redone with it.

## Moving free elements
set_start_value(C, path, value) moves a free dimension or sketch value and re-solves with it held. It changes only
stored values, never constraints. It is how you set a free dimension, bring geometry near the intended branch before
adding a constraint, or help a solve that did not converge. Determined values cannot be moved.

## "No solution found"
The solver is iterative and cannot tell "no solution exists" from "did not find one". The reply says "no solution found";
move elements closer to the intended shape (set_start_value) and retry, or check the values.

## Changes that need confirmation
If a solve moves a free dimension that the edit did not mention, or mirrors a loop (a branch change), the script stops
with a proposal. Look, then rerun with {candidate: "A"} to accept, or change the edit. (guide "ambiguity")
