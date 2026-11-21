Write a product's print plan as slicer project files (3MF for PrusaSlicer) [PLAN-5]: one file per print group (or just `group`), `print_plan/<Product path>/<group>.3mf` in the project directory [PLAN-8]. Each part of the group is one object named by its part id, turned onto its print face (the layer's `print_face` anchor, set with `set_print_face`; by default the largest planar face it can stand on) and coloured by its material; its copies are laid out in a grid on the bed.

**Written anew** (a group without a file, or `reset: true`): its printer, filament and print settings come from a template: the user's templates are global (Edit > Preferences); `template` names one, by default the user's default template. A reset moves the old file to the trash (the user's changes in the slicer are lost: ask first).

**Updated in place** (the file is there) [PLAN-7]: keeping what the user did in the slicer (placements, arrangement, settings, objects of their own): parts are matched by name; a part whose shape changed gets its new mesh where the old one lay (painted supports or seams on it are lost, and the reply says so); copies are added beside the bed or the last ones taken away; parts no longer in the group are removed; new parts are placed beside the bed; everything else in the file is kept byte for byte; when nothing changed the file is not touched. A part that grew into a neighbour is reported.

`check: true` writes nothing: per group, whether its file is out of date.

Refused when the product has no bill of materials or it is out of date (call `update_bom`, then check the plan with `print_plan(root)`), or the project has never been saved. Writing files is not an edit: no revision, nothing to save. Cannot be called from scripts.

Reply: per group what happened (written anew with which template, updated with what changed, up to date), which face each part lies on, and every warning (a part no longer in the product, a print face that does not find one planar face, more parts than fit one bed, no template). Tell the user to open the file in PrusaSlicer with **Open as project**: "Open as models only" drops the template's settings.
