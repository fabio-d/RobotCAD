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
declare_anchor("parts::Bracket", "base_face", "faces", "<a query that finds the face>", "The face it is printed on");
set_print_face("parts::Bracket", "body", "base_face");
set_print_face("parts::Bracket", "body");   // back to the default
```

`print_face_invalid` is reported when the named anchor is not a faces anchor of the Component.
