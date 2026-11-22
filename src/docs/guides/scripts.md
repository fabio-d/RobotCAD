# scripts
Scripts: transactions, errors, proposals, determinism, and JavaScript limits.

- `query` scripts read; `edit` scripts read and change.
- A query may also call the functions that change the design, but only on its own copy, and only to try what-ifs:
  add a probe anchor and measure to it, try a parameter value and render, open a joint's limits and run check_motion.
  Nothing is kept: the reply starts with "Nothing was applied" and the design stays at its revision. There is no final
  validation, and show_pose is refused after a change (the window shows the design). To keep a change, use an edit.
- Verify an edit in the same script, after its changes: measure and `throw` when a requirement fails, so a wrong
  edit is never applied (`if (gap < 1) throw new Error("the peg is 1 mm from the wall at least")`), and attach a view
  when it helps. Read-only functions in an edit see its changes so far. Images attached before a failure still come
  back, showing the state that was not applied. Keep such checks simple: a check that fails by mistake cancels the
  edit too.
- An edit script is one transaction: all or nothing, exactly one revision when it succeeds.
- Cheap checks run as each function is called, so errors point at the right line. The full validation - solving,
  references, redundancy, geometry, checks - runs at the end. Intermediate states may be invalid, which lets you change
  a member and everything that refers to it together.
- Errors report the script line, the function and the reason, with a hint and a guide.
- A proposal (several solutions) aborts the script; rerun with the choice written in (guide "ambiguity").
- A rejected call changes nothing and throws an Error you can catch: `try { ... } catch (e) { e.code, e.hint }`. The
  script then goes on from the state before that call, and the reply lists what was caught. Use it to try several
  poses or values in one script. Not catchable: proposals, internal errors, the time and memory limits, and the
  final validation.
- Scripts are deterministic and stateless: no clock, randomness, files, network or input; nothing survives between
  calls. The answer to "how do I do X again" is the documentation.
- Time limit 120 s and a memory limit; a script that exceeds them is stopped and nothing changes. The limit covers
  the script itself: the rebuild and checks that follow an edit are not counted. For a call that needs longer
  (a heavy query on a big assembly), pass `time_limit` in seconds (up to 900) to the query or edit tool, next to
  `script`. Calls that take 10 s or more say where the time went (script, rebuild and checks).
- Images are returned only when attached: attach(render_sketch(...), "label"). At most 8 per call.
- Return summaries, not whole reports; replies over 60000 characters are cut. Pick fields in the script:
  `list_anchors(C, {names: ["tip_point"]})`, `get_mechanism(C, {brief: true})`, `list_poses(C).map(p => p.name)`.

Advice: several small edits are better than one large one, because a failure rolls back the whole script. For
repeated items, build the first one in small, verified steps until the recipe works, then add the other copies in
one script that repeats it (one leg first, then the other five together). Finish a
sketch before adding the feature that uses it. Always verify after editing.

JavaScript: arrow functions, template strings, destructuring, array spread, for...of, classes, Map/Set and generators
work. Not available: async/await, spread inside braces `{...a}` (use Object.assign({}, a, b)), private class fields, Date,
Math.random, import and require. globalThis, Object.fromEntries and Array.prototype.flat are provided.

Maths helpers: vec_add, vec_sub, vec_dot, vec_cross, vec_scale, vec_length, vec_normalize, fit_plane,
distance_point_plane, max_distance_from_plane.
