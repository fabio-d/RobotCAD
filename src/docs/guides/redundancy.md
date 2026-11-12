# redundancy
Why redundant constraints are rejected and how to choose a finer constraint.

Every accepted constraint must remove exactly the DOF it nominally removes. A constraint that removes fewer - fully or
partly redundant - is rejected, because redundant systems make DOF counts and diagnostics meaningless.

The test compares the rank of the system before and after the new constraint, at the current values and at nearby
points. The rejection says how much was redundant and with what:

    `joined` (coincident) removes 1 of 2 DOF; 1 already fixed by `same_height`

Then choose a constraint that removes only what is missing:
- After horizontal(p, q), do not add coincident(p, q) (2 DOF); add vertical(p, q) or a distance (1 DOF each).
- After point_on_curve(p, line), use distance along it or a horizontal/vertical, not coincident.
- After concentric(a, b), relate radii with equal or radius, not coincident centres.
- After tangent, do not add coincident at the touching point.

If the new constraint also cannot hold together with the others, the rejection says it conflicts and names the
smallest set of constraints that cannot all hold. A constraint that was useful when added can become redundant after a
parameter change; that change is then rejected.

Equal values: equation("a = b") between two plain values makes them one shared unknown, bit-identical.
