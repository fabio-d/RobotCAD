# constraints
Constraints, the DOF report, starting values, moving free elements, and what "no solution found" means.

## Kinds
- Sketch constraints between entities: coincident (2 DOF), point_on_curve (1), horizontal/vertical (1), parallel (1),
  perpendicular (1), tangent (1), equal (1), symmetric (2), midpoint (2), concentric (2), distance (1), angle (1),
  radius/diameter (1), offset (2 for lines, 3 for circles), equation (1).
- Equations over dimensions at Component level: add_constraint(C, equation("a + b = 100mm")).
- `c := f(a, b)` is a one-way definition: it defines dimension c and removes nothing from a and b.
- Mates place instances (guide "mates"); joints come later.
Every accepted constraint removes exactly its nominal DOF (guide "redundancy").

## The DOF report
get_dof_report(C) lists design DOF by primitive path, never by alias: `section.outline.radius`, `radius`.
- "`x` is unconstrained": one free value.
- "`section.p` is free to move in the sketch plane (2 DOF)".
- "1 free DOF among `a`, `b`": coupled freedom (e.g. after a + b = 100mm).
- "(shared with ...)": values tied by a plain equality are one unknown.
A Component is finished when its design DOF is 0. Until then it still evaluates and renders with current values.
Nothing removes a DOF for you: a circle's centre that may slide is a DOF even if it looks harmless.

## Fixing a dimension
A declared dimension starts at its default and stays free until something sets it. There are three ways to deal with
it; pick by what the number means.

1. A size you choose (wall thickness, plate width): fix it with an equation. This is the recommended way.
   ```
   declare_dimension(C, "wall", "mm", 2, "Wall thickness of the shell, all four sides");
   add_constraint(C, equation("wall = 2mm"));
   ```
   The value is written in the design and reads well in the outline and in notes. The equation is named after what
   it sets (`eq_wall`, or your own {name: "fix_wall"}); change the value later in one call with
   add_constraint(C, equation("wall = 2.4mm"), {name: "eq_wall", replace: true}). Use it also for relations between chosen sizes: `equation("lid_width = shell_width")`.
2. A size that follows from others (inner width of a shell): define it one way with `:=`.
   ```
   declare_dimension(C, "inner_width", "mm", 76, "Inside width of the shell, wall to wall");
   add_constraint(C, equation("inner_width := outer_width - 2 * wall"));
   ```
   `:=` computes `inner_width` from the other two every time: it is no longer an unknown (so it is not listed by
   get_resolved_values) and it takes nothing from `outer_width` and `wall`, which still need their own equations.
   Use it when the value is a consequence and you would never set it directly. A plain `=` in the same place would
   remove 1 DOF too, but the solver could satisfy it by moving any of the three; `:=` says which one is derived.
3. A size that geometry decides (a gap that a mate closes, a length a sketch constraint already fixes): add nothing
   for the dimension itself. If a constraint already determines it, an equation on it is rejected as redundant.

Leave a dimension free only while you are still working out the shape. A free dimension is not an error: the part
keeps its current size, and get_dof_report lists it. A finished Component has design DOF 0, so before reporting the
work as done, fix each free dimension with 1. or 2.

set_start_value moves a free dimension but does not fix it: the next edit may move it again. To keep a size, use an
equation.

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
