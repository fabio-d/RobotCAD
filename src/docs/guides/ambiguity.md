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
