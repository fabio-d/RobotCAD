# revisions
Revisions, undo, saving, and git.

- The project lives in memory. Each successful edit, undo and redo is a revision: an immutable snapshot of the whole
  project, stored values included, so undo restores branches exactly.
- Undo and redo are global and in memory only; the history is lost when the project closes. list_revisions shows it.
- Outside git: files are written only by save (atomic writes). There is no autosave and no crash recovery: a crash
  loses everything since the last save. Save at sensible points and tell the user when work is unsaved.
- Git mode (the project is inside a git repository): files are written only when a revision is committed, so a git
  command run outside this program sees only committed files. The software never commits by itself. Commit and
  uncommit tools arrive in milestone 9; until then a project in git mode cannot be written from here.
- Resolved values are stored next to each Component in a sidecar file so that diffs of design intent stay readable.
