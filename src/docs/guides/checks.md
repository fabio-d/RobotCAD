# checks
Declared checks and check_design: establishing soundness with numbers.

## Declared checks
add_check(C, name, "hole_radius < wall - 2mm", doc) declares a test. It removes no DOF. Every edit re-evaluates it; an
edit that would violate it is rejected with the check's name and the measured values. Use checks to catch a wrongly
assembled branch: "these two points are on the same side of this line" catches a flipped shape mechanically.

## check_design
Like compile plus lint for one Component: it solves, rebuilds, and reports every problem with severity, the members
involved, measured values and a hint. In this milestone it covers solving, redundancy, references, anchors, body
validity (valid solid, positive volume) and declared checks, plus the DOF count. It states what it does not check yet:
interference, clearance, keep-outs, containment and floating bodies need instances (later milestones).

Nothing physical is checked: no mass, strength or stability.
