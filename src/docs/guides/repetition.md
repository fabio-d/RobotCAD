# repetition
Repetition without patterns: loops in scripts, representative names, notes.

There is no pattern, array or repeat mechanism, for instances or for geometry. Four standoffs are four instances;
forty gear teeth are forty sets of sketch entities. The file lists every item explicitly.

Repetition is produced by loops in edit scripts:

```js
for (let i = 1; i <= 6; i++) {
  const name = "vent_slot_" + i + "_of_6";
  add_sketch_entity(C, "panel", line(name + "_left", {from: [10 * i, 5], to: [10 * i, 25]}));
}
add_note(C, "Six vent slots, numbered from the left, 10 mm pitch.");
```

Name repeated items representatively (`tooth_17`, `stage_3_of_5`) and leave a note describing the series. Changing a
count is a new edit by you. For large amounts of geometry, apply_component_text replaces a whole definition in one call.

The alternative that needs no mechanism is composition: a `DriveSide` with two wheel stations, used twice, gives four
wheels (instances arrive in milestone 2).
