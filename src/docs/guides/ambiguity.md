# ambiguity
Candidates, proposals, affinity and confirmation: how discrete choices are made explicit.

Many constraints have several solutions: a line tangent to a circle on either side, a point at a distance on either
side of a line, two circles touching from outside or inside, a Bezier leaving a circle clockwise or counter-clockwise.
A human drags the shape roughly into place; you cannot, so the engine makes the choice explicit.

## What happens
When add_constraint finds several valid solutions, the script stops and nothing is applied. The reply is a proposal:

    SCRIPT ABORTED, nothing applied.
    Proposal at line 9 in add_constraint: `leaves_hub` (tangent) has 2 solutions; choose one
      A: `finger_top` runs counter-clockwise along `hub_outline` at the tangent point
      B: `finger_top` runs clockwise along `hub_outline` at the tangent point

with where the key points end up and one preview image per candidate. Look at both, choose, and rerun the same
script with the choice written in:

    add_constraint(A, sketch("profile", tangent("finger_top", "hub_outline")), {candidate: "A"});

Scripts are deterministic, so candidate ids are the same on every run. The written choice is your confirmation.

Many branches also have a name, shown next to the candidate id ("A (branch: "same_direction")"). Choose by name up
front, without a first run that stops: `{branch: "same_direction"}`. Names: `same_direction` / `opposite_direction`
(coaxial, parallel axes), `same_normal` / `facing` / `opposite_normal` (planes), `external` / `internal` (two circles,
two surfaces), `positive` / `negative` (signed distances and sides: positive is left of a line seen along its
direction, or the side a plane's normal points to). A line tangent to a circle, and Bezier tangents, have letters only.

## Affinity
Instead of an id you may give an expression to minimize over the candidates, e.g. {affinity: "-tip.centre.y"} keeps
the tip high. It chooses once and is not stored.

## Confirmation is always required
Whenever the engine had to reconcile something - choose a branch, mirror a loop, move a free dimension the edit did not
mention - it asks. Nothing is confirmed for you. A single valid solution needs no choice.

## Branches persist
The chosen branch is kept by the stored resolved values: later solves start there and stay on it. No hidden constraint
is stored. Undo restores the branch too.

Continuous freedom (remaining DOF) is different: it gives a DOF report, not candidates.

## Retry over branches
Sometimes the nearest solution solves fine but is rejected once built: a query anchor vanishes or splits, a check
fails, the kernel cannot build a feature. Then, when the script ends, the engine tries other branches before giving up
[START-6]:

- Only constraints with two branches that can affect the failure take part: those connected, through shared values,
  to what the failing item reads. They can be anywhere: this Component's own constraints, mates, constraints inside
  instances (named `instance/constraint`) [START-7].
- Single flips first, then pairs, then triples; within each size, the ones that move the design least first [START-8].
- It stops after 64 combinations or at the second valid result. The bound is a count, not a time, so the same edit
  always gives the same answer [START-9].

A valid alternative comes back as a proposal: the reason the nearest solution was rejected, which constraints were
flipped and to what, how far the design moves, and a preview. To accept it, add `confirm_retry(component, "A")` to the
same script and run it again; the reply's flags say what was flipped [START-11]. If nothing valid is found, the error
says what was searched: "tried every combination ...: no valid alternative exists among these branches", or
"searched all single and double flips of 9 constraints (...), not exhaustive" when the bound was hit [START-10]. Then
change the design itself, or move elements with set_start_value and retry.
