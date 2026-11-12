# layers
Layers, materials, and the "one Component, several outputs" pattern.

A layer is a named set of bodies in a Component. Each feature puts its result in one layer. Geometry in the same layer
fuses into bodies; geometry in different layers never fuses, even when it touches.

- Material layer: real bodies (parts). It refers to a material element by qualified name. Mixed materials need
  separate layers.
- Construction layer: never in the product. Role `operand` (used by modifiers to cut or intersect, milestone 3) or
  `keep_out` (a volume that must stay empty, tested by checks later).

Materials are elements, one file each, with a name and a colour only (create_material). No density or other physical
data exists; nothing physical is computed. Changing a colour rebuilds nothing.

## Several outputs from one Component
A through-hole shape used for subtraction belongs to the Component that owns the hole's position, as a construction
layer, exposed together with the main body. Whoever mounts that Component uses the exposed volume to cut matching holes,
so both sides line up by construction. Operands are never made "a bit longer"; the through extent sizes them
(milestone 3).
