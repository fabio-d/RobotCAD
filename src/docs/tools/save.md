Write the current revision of the project to disk. Writes are atomic and replace the files there: the project is read from disk once, when the program starts, and changes made to its files outside the program afterwards are not seen. Nothing is saved automatically and there is no crash recovery: save at sensible points when the user wants it, and tell them when work is unsaved. Cannot be called from scripts.

Reply: which revision was saved and where, or why nothing was written.
