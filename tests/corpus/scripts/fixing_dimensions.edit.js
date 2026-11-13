// The examples of guide "constraints", section "Fixing a dimension".
const C = "Main";
declare_dimension(C, "outer_width", "mm", 80, "Outside width of the shell, across the long walls");
declare_dimension(C, "wall", "mm", 2, "Wall thickness of the shell, all four sides");
declare_dimension(C, "inner_width", "mm", 76, "Inside width of the shell, wall to wall");
add_constraint(C, equation("wall = 2mm"));
add_constraint(C, equation("outer_width = 80mm"));
add_constraint(C, equation("inner_width := outer_width - 2 * wall"));
return get_dof_report(C).design_dof;
