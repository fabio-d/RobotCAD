# revisions
Revisions, undo and saving.

- The project lives in memory. Each successful edit, undo and redo is a revision: an immutable snapshot of the whole
  project, stored values included, so undo restores branches exactly.
- Undo and redo are global and in memory only; the history is lost when the project closes. list_revisions shows it.
- Files are written only by save (atomic writes). There is no autosave and no crash recovery: a crash loses
  everything since the last save. Save at sensible points and tell the user when work is unsaved.
- The project is read from disk once, when it is opened. Files changed outside the program afterwards are not
  seen (nothing watches the disk), and a save writes the project in memory over them.
- The user can open another project at any time (File > New Project, Open Project; asked to save first) [PRJ-11]:
  later calls work on that one, with a new history. You cannot switch projects.
- Resolved values are stored next to each Component in a sidecar file so that diffs of design intent stay readable.
