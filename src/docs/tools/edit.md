Run a JavaScript script that reads and changes the design. One call is one transaction and, if it succeeds, exactly one revision.

All or nothing: if any function rejects, the script throws, or the final validation fails, nothing is applied and the reply says why (script line, function, reason, hint, guide). Intermediate states may be invalid; the full validation (solving, references, redundancy, geometry, declared checks) runs at the end. A constraint with several solutions stops the script with candidates and preview images: choose deliberately and rerun with add_constraint(..., {candidate: "A"}). Nothing is confirmed for you.

Reply: the returned value, then "---", "Applied.", one line per changed Component with its design DOF (and what is free when 3 or fewer), flags and warnings, and the new revision number with "(unsaved)" when work is not saved.

Rules: required docs; finish a sketch before the feature that uses it; no patterns - add items individually in loops with specific names; redundant constraints are rejected, choose the one that removes exactly the missing DOF. Several small edits are better than one large one. Verify each edit, preferably in the same script, after the changes: measure, and `throw` when a requirement is not met (then nothing is applied), and attach a view when it helps (images attached before a failure still come back). Keep those checks simple: a check that fails by mistake (a misspelt anchor) cancels the edit too.

Vocabulary: Component (definition) vs part (body in a material layer); expose vs export; mate vs joint. When the user's words are wrong, use the right term in names and tell them.

Optional `time_limit`: seconds the script may run, default 120, at most 900. It covers the script, not the rebuild and checks after it.
