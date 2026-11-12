# expressions
The expression language used by equations, checks, defaults and distances.

## Values and units
Every literal carries a unit: `3mm`, `2.5cm`, `1in`, `90deg`, `1.2rad`. A bare number is unitless (`2 * a`).
Units are checked when an expression is declared: `mm + deg` is rejected. Angles are their own quantity.
`pi` is the unitless constant.

## Operators
`+ - * / ^` (the exponent of a quantity with a unit must be an integer literal), comparisons `< <= > >= == !=`,
`and or not`, conditional `c ? a : b`, parentheses.

## Statements
- `lhs = rhs`: an equation, two-way, removes 1 DOF.
- `name := expr`: a one-way definition of a dimension; removes nothing from the values it uses.
- a test such as `hole_radius < wall - 2mm`: a check.

## Functions
sqrt, sin/cos/tan (of angles), asin/acos/atan (to angles), atan2, abs, min, max, floor, ceil, round, mod,
length(line), distance(point, point), distance(point, line), signed_distance(point, line), angle(line, line).

## Two phases
Parameters are bound before solving, dimensions are solved.
- Over parameters everything is allowed, including floor, round, mod and conditionals.
- Over dimensions and sketch geometry (equations): floor, ceil, round, mod, conditionals and comparisons are
  rejected. min, max and abs are accepted but discouraged: they have kinks where the solver can stall and DOF counts
  become unreliable.
- A parameter may depend only on other parameters, never on a dimension. "hole count = length / pitch" is legal only
  if length is a parameter.
- Checks are read-only tests and may use everything.

## Names
In a sketch: its entities (`outline.radius`, `l1.start.x`, `p`), `origin`, the Component's dimensions and parameters.
At Component level: dimensions, parameters, and `sketch.entity.member` paths. Enum parameters are tested as
`param.value` (true when it has that value). Unknown names get a "did you mean".
User-defined functions are not available.
