# problems
The catalogue of problems and what to do about each.

| Code | Meaning | What to do |
|---|---|---|
| redundant_constraint | The constraint removes fewer DOF than it should | Choose a finer constraint (guide "redundancy") |
| conflicting_constraint | It cannot hold together with the named constraints | Remove or change one of them |
| no_solution | The solver did not converge; not proof that no solution exists | set_start_value to move free elements nearer, retry |
| proposal | Several solutions, or a reconciliation | Choose a candidate deliberately (guide "ambiguity") |
| unknown_name / unknown_member / unknown_component | A name does not exist | Use the "did you mean"; get_outline lists members |
| still_referenced | A removal would leave references dangling | Remove or change the referrers first |
| duplicate_name | A name is taken | Choose another specific name |
| doc_required | A required doc is missing | Write what it is for, which way it points, what its zero means |
| unit_mismatch / invalid_expression / syntax_error | The expression is wrong | guide "expressions" |
| not_free | You tried to move a determined value | Change a constraint instead |
| profile_needed / profile_invalid | The extrude does not know which loops, or a loop is open | Name loops in `profile`; close loops with coincident |
| profile_self_crossing | A loop's outline crosses itself (a bow tie); the two curves and the point are named | Move the points (often two corners swapped) or fix the constraints that place them |
| unknown_layer / unknown_material | A feature or layer refers to something missing | declare_layer / create_material |
| geometry_invalid | The kernel produced no valid solid; likely a design error | Check the profile and the values that size it |
| kernel_failure | A kernel operation failed; likely a kernel limitation | Try a slightly different construction; report it |
| check_failed | A declared check does not hold | Change the design, or the check if it no longer applies |
| dof_unreliable | The DOF count may be wrong at this configuration | Avoid tangent, collinear or zero-size special cases, or note it |
| invalid_file | A project file failed validation on load | Fix the named file, line and element |
| unreadable_file | A project file or directory cannot be read | Check its permissions |
| supply_method_missing | A Component does not say how it is obtained (get_guide("bom")) | set_supply_method |
| manufacturing_process_missing / manufacturing_process_unexpected | Manufactured without a process, or a process on a purchased / none Component | set_supply_method with or without the process |
| supply_none_with_bodies | supply_method none, but the Component has a material layer | purchased or manufactured |
| bom_on_template | A template marked as a product | set_will_generate_bom(..., false); mark a Component that instances it |
| print_face_invalid | A layer's print face is not a faces anchor of its Component | set_print_face with a faces anchor, or without one |
| orphan_resolved_values | Resolved values on disk for a Component that does not exist | Delete the file, or restore the Component |
| timeout / memory | The script took too long or used too much memory | Split the work |
