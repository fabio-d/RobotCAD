Run a read-only JavaScript script against the design: inspect, measure, check, render. Safe to auto-approve: it cannot change anything.

The script calls registered functions (list_api lists them; describe_api explains one) and `return`s a value. Functions that change the design do not exist here (calling one gives "is not defined"; use `edit`). Each call starts a fresh interpreter: nothing survives between calls. No clock, randomness, files or network.

Reply: the returned value (strings as-is, objects as JSON; long replies are truncated at 60000 characters, so return summaries), followed by `flag:` lines from log(). Images are included only for handles passed to attach(handle, label). On failure: "SCRIPT ABORTED" with the script line, the function, the reason, a hint and the guide that covers it.

Vocabulary reminder: a Component is a definition, not a part; an anchor is not a Bezier control point. Verify with numbers (get_dof_report, get_resolved_values, check_design) before pictures. The user may use wrong terms; correct them in what you write and tell them.

Not available in scripts: async/await, spread inside braces {...a} (use Object.assign), private class fields, Date, Math.random, import/require.

Optional `time_limit`: seconds the script may run, default 120, at most 900. It covers the script, not the rebuild and checks after it.
