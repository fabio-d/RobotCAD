# bom
How things are obtained (bought, made, assembled), products, the bill of materials and print plans.

## How a Component is obtained
Every Component says how it is obtained, with `supply_method` [BOM-1]. It is a required property of
`create_component`, and `set_supply_method` changes it:

| supply_method | For | manufacturing_process |
|---|---|---|
| `purchased` | a bought part: a screw, a servo, a board, a bearing | none |
| `manufactured` | a part you make | required: `fdm`, `resin`, `laser`, `cnc` or `other` |
| `none` | an assembly or a holder with no material bodies of its own | none |

```js
create_component("parts::Bracket", "A bracket. Origin at its base, Z up.",
                 {supply_method: "manufactured", manufacturing_process: "fdm"});
create_component("hw::M3x10", "M3x10 socket head screw. Origin at the head's seat, Z along the shank.",
                 {supply_method: "purchased"});
create_component("Robot", "The whole robot. Origin at the centre of its base, Z up.",
                 {supply_method: "none", will_generate_bom: true});
set_supply_method("parts::Bracket", "manufactured", "resin");
```

- A material does not imply a process (PLA can be printed or milled), so the two are separate.
- `fdm` and `resin` parts go to the print plan; `laser` and `cnc` exports come later.
- A **purchased** Component is a leaf of the bill of materials: it is counted, and nothing inside it is listed
  (a servo's case and horn are one bought servo).
- `none` is only for Components without material layers of their own; one with a material layer is purchased or
  manufactured.
- A Component that does not say (an older project) is an **error** in `check_design` and the Problems pane:
  `supply_method_missing`. It does not stop edits: fix the Components one at a time. A product lists the problems of
  every Component in it.

## Products
A product is a Component that gets a bill of materials and a print plan: `will_generate_bom: true` in
`create_component`, or `set_will_generate_bom(component, true)` [BOM-2]. Usually the top assembly (`Main`, `Dog`).
Templates (Components with parameters) cannot be products: mark a Component that instances one.

The products are `list_elements().filter(e => e.will_generate_bom)`; `list_elements()` also returns each
Component's `supply_method` and `manufacturing_process`.

## The print face
A printed part lies on the bed with one of its faces [BOM-4]. By default, the largest planar face it can stand on
(all of the part on one side of it). To choose another, declare a faces anchor that finds one planar face and name
it for the layer:

```js
declare_query("parts::Bracket", faces("base_face", {feature: "plate", role: "start"}), "The face it is printed on");
set_print_face("parts::Bracket", "body", "base_face");
set_print_face("parts::Bracket", "body");   // back to the default
```

`print_face_invalid` is reported when the named anchor is not a faces anchor of the Component. The print face is not
part of the BOM: changing it does not make the BOM out of date.

## The bill of materials
A product's BOM is a stored snapshot, because making it builds the whole product [BOM-8]:

- The **update_bom tool** makes it again from the design as it is now (not a script function, so it is never called
  in a loop). Its reply says what changed: new, removed and re-counted parts.
- **`bom(root)`** in a script reads the snapshot (cheap): its parts, problems, and `stale: true` with the reason when
  the design changed since. Call update_bom then.
- The window's **View > Bill of Materials** shows it, with a banner and an Update button when it is out of date.

What is a part [BOM-5]:

- A **final body**: one connected solid of a material layer, after layer merges and modifiers. A child merged into
  its parent's layer is part of the parent's body. Construction layers and reference instances are left out.
- A **purchased** Component is one item, counted per instance; nothing inside it is listed.
- Identical copies are one part with a quantity. A copy that a containing Component cuts differently (a modifier on
  that one instance) is a **variant**: `cut by <modifier>`, `plain`, or `variant 2` when that is the same. A mirrored
  copy is the other-hand part: `mirrored`. `part_variants` (info) lists them, in case it was not meant.
- Copies are the same part when one can be turned and moved onto the other [BOM-10], compared as shapes, not by
  their parameters: a copy bound to other values that comes out the same is the same part; a parameter that puts a
  feature on the other side makes the mirror image, another part (a `variant`). For a shape with no defined axes
  (round, or with two equal moments of inertia, like a pin), only a mirrored instance makes it another part.
- Part ids: `Component.layer` (`Component.layer#2` for a layer's second body), plus `@<first instance>` for a
  variant, e.g. `legs::Femur.shell@front_right.femur`; a purchased item's id is its Component.
- `parts_look_identical` (info): two different Components make parts with the same volume, area and moments (a
  duplicated Component?).

The snapshot and the part notes are kept **apart from the design's history**: undo and redo do not change them, the
user can change them in the window at any time (read before changing), and they reach disk only with save, together
with the design.

## Print plans
A product's print plan arranges its printed parts (manufactured with `fdm` or `resin`) in **groups**: one slicer
project each (a 3MF for PrusaSlicer), e.g. a plate, or a set of plates printed with the same settings [PLAN-1].
Each group has a name, a settings summary (free text) and a done mark. A group's name names its files, so it must be
a valid file name (no `/ \ : * ? " < > |`, no leading or trailing space or dot, not CON, NUL...) and unique ignoring
case [PLAN-8].

- `print_plan(root)` reads it: groups with their entries (part, count), the parts not fully assigned
  (`ungrouped`), and problems: `part_ungrouped`, `part_missing` (a group holds a part the BOM no longer has),
  `part_larger_than_bed` (no orientation fits the bed), `part_spares` (more than needed: info, not an error).
- The **edit_print_plan tool** changes it: operations applied in order, all or none: `add_group`, `rename_group`
  (its files are renamed too), `delete_group` (its files go to the trash), `set_group` (settings, done), `assign`
  (a part's count in a group; 0 removes it), `move` (from a group, or from Ungrouped when `from` is omitted, to a
  group).
- A part may be split across groups (4 of 8 feet on each of two plates). Counts are for one product; more is spares.
- After update_bom, entries keep their part ids; a part that is gone shows as missing until removed; new parts are
  ungrouped.
- The **set_part_note tool** keeps a note on a part (where to buy it, how to print it).

The user edits plans in View > Print Plan at any time: a 3D view of the selected group's bed on top (as in its 3MF, or
the layout an export would write), groups as icons on the left (drag a part onto one to move it), the group's files'
states, Export (update) with Export (reset from template) in its menu, Slice, Open in PrusaSlicer and Show in G-code
viewer, and its parts with their counts on the right (right-click: Set quantity..., Move to). So **read the plan before
changing it**.

**The files' states** (never saved) [PLAN-11]: per group, the 3MF is *not exported*, *out of date* (an export would
change it: shapes, parts, copies, renamed parts) or *ready*; the G-code is *not exported*, *out of date* (older than its
3MF, or the 3MF is not ready) or *ready*. `export_print_plan` with `check: true` gives the 3MF's. Slicing is done by the
user in the window (PrusaSlicer's own G-code, its print time and filament shown); every message PrusaSlicer prints is
kept among the window's problems. Like the BOM, plans
are kept apart from the design's history (undo does not touch them) and reach disk only with **save**, together with
the design.

**The print plan folder** [PLAN-8]: everything of a product's print plan lives in `print_plan/<Product path>/` in the
project (`print_plan/robots/Dog/` for `robots::Dog`): `plan.json` (BOM, notes, groups) and, per group,
`<group>.3mf` and its G-code. The top-level folder name `print_plan` is reserved: no element folder may use it.

## Export to 3MF
The **export_print_plan tool** writes a product's print plan for the slicer [PLAN-5]: one project file per group (or
just `group`), `print_plan/<Product>/<group>.3mf`.

- Each part of the group is one object named by its part id, lying on its print face, in its material's colour; its
  copies are build items in a grid on the bed (more than fit one bed: the reply says so; PrusaSlicer's Arrange, or
  split the group).
- **Templates** are the user's, global (Edit > Preferences, per slicer): project files saved from PrusaSlicer's
  window with the printer, filament and print settings chosen. A template is used only when a group's file is
  written **anew**: its first export, or a reset (`reset: true`, the old file goes to the trash). `template` names
  one; by default the user's default template. A group does not remember its template.
- It needs an up-to-date BOM: after design changes, update_bom, then check the plan.
- **Exporting again** (the user may have arranged, rotated, changed settings and saved in PrusaSlicer): the file is
  updated in place [PLAN-7]. Parts are matched by name; a changed part gets its new shape where it lay (its painted
  supports or seams are lost); added copies and new parts go beside the bed; parts that left the group are removed;
  the rest of the file is kept; unchanged parts leave the file untouched. A file written anew is in PrusaSlicer's
  own project form (its format version and object file, with each part's name and copies) [SLC-15], so PrusaSlicer
  keeps the names when it saves it. Files written before that lose the name of a single object (PrusaSlicer names
  it after the file): its part is then added again beside the bed; `reset: true` writes the file anew.
  Objects that are not the group's parts are the user's and kept; one named like a part that is not one of the
  design's (a deleted part, say) gets a warning, since it is printed with the rest [SLC-16].
- `check: true` writes nothing and says per group whether its file is out of date.
- Writing files is not an edit: no revision, nothing to save.
- Tell the user: in PrusaSlicer, open the file and choose **Open as project**. "Open as models only" drops the
  template's settings. Without a template, PrusaSlicer may ask whether the objects are one multi-part object
  ("positioned at multiple heights"): the answer is **No**.

Several beds [SLC-14]: PrusaSlicer 2.9 can put a group's parts on more than one bed (side by side in its project).
Slicing gives each bed its own G-code: `<group>.gcode` for the first, `<group>.bed2.gcode` and so on for the others
(the slicer's command line slices the first bed only, so each other bed is sliced from a copy of the project with
only its items, moved onto the first bed). They are renamed and deleted with their group, and the G-code is out of
date until every bed has one newer than the 3MF.

## As printed
View > As printed (the user's) shows each sliced part as its toolpaths from its group's G-code, in the Component views
(mapped back onto every copy, following poses) and on the Print Plan's bed; the "3D print preview" dock chooses features
and "printed up to %" [PLAN-12]. Toolpaths (and their mass) stand only for a body of the shape that was sliced
[BOM-10]: a part whose 3MF holds another shape (the design changed since the export), or a copy that is no longer that
shape (the bill of materials is out of date, e.g. a parameter made it the mirror image), is drawn as modelled, counts
as unknown mass, and `print_notes` says why: `update_bom`, then export and slice again. A part renamed by `update_bom`
(or split: it follows the new part with its first copy) is still found in the files under its old name until the
next export.

- `render_view(C, {as_printed: true})` draws the sliced printed parts as their toolpaths (no supports), coloured by
  feature; the reply's `as_printed` lists them with their group, print height, filament (mm) and grams, `stale` when
  the G-code is older than its 3MF. Parts not sliced are drawn as usual (`print_notes` says why).
- `render_view(C, {print_faces: true})` (or a colour) outlines the face each printed part stands on when printed.
- `bom(root, {print_faces: true})` adds `print_face` to printed parts: the face (the `print_face` anchor, "largest
  planar face" or "as modelled"), `down` (the outward normal put on the bed, in the part's own frame), `area_mm2`
  (what stands on the bed), `footprint` and `height_mm`. Both build the product: a few seconds.

## Mass and centre of mass
`mass_properties(C, {pose?, instance?})` counts known masses only [MASS-1]: printed parts from their sliced G-code
(plastic fed, no supports), purchased Components and others with `set_mass(C, grams, {centre?})` (a datasheet's mass;
the centre at an anchor, else the centre of their volume). Everything else is listed in `unknown` with why. The user
sees it with View > Centre of mass (of the selection, else of the active parts).

## Export for a laser cutter
The **export_laser tool** writes each laser part of a product (`manufacturing_process: "laser"`) as DXF (R12: lines,
arcs, circles on layer CUT) and SVG, `<part id>_x<quantity>`, in `exports/<Product>/laser` [LASER-1]: the outline
of the face it lies on (its print face, or its largest planar face), holes included, in mm. A part that is not a plain
plate (pockets, steps, bevels) is reported: only its outline is cut. Needs an up-to-date BOM. Laser parts are not in
print plans. The window's Bill of Materials has an Export laser parts button.
