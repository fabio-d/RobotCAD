Write the current revision of the project to disk (outside git mode). Writes are atomic. Nothing is saved automatically and there is no crash recovery: save at sensible points when the user wants it, and tell them when work is unsaved. In git mode (the project is in a git repository) files are written only by commits, and save refuses with an explanation. Cannot be called from scripts.

Reply: which revision was saved and where, or why nothing was written.
