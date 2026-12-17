# RobotCAD

## Overview

![RobotCAD desktop interface](screenshot.png)

RobotCAD is a parametric CAD application for mechanical parts and articulated robots where an AI model creates and edits the entire design over MCP. A companion desktop window lets the user watch the design take shape, inspect and measure the 3D geometry, scrub joints through their range of motion, and prepare parts for manufacturing. Under the hood, it pairs a numeric constraint solver and the OpenCASCADE solid modeling kernel with atomic undoable edits and exports for 3D printing, laser cutting, WebGL, and Gazebo.

## Architecture

RobotCAD splits CAD work cleanly between an AI author and a human reviewer:

- **Read-only desktop UI for the design:** The user cannot sketch, drag geometry, or edit constraints in the window. Instead, the Qt desktop application is built for inspection and review: orbiting the 3D view, toggling X-ray or printed toolpaths, taking measurements with a 3D ruler, scrubbing joint sliders and poses, inspecting problems and degrees of freedom, and watching incoming AI calls in the MCP Monitor.
- **AI-driven editing over MCP:** While the desktop application is running, it hosts a local MCP server. An AI model connects to it and drives every change to the design.
- **Atomic, undoable edits:** Each edit script runs as an all-or-nothing transaction. The script may pass through temporary intermediate states, and RobotCAD validates the full result at the end by solving constraints, rebuilding solids, and running checks. If anything fails or needs disambiguation, nothing is applied. If it succeeds, the whole edit becomes a single undoable revision, preserving exact solver branches across undo and redo.
- **Model-readable semantic documentation:** Every script runs in a fresh, stateless session, so RobotCAD treats names, descriptions, and notes as memory for the AI model's future self. Creation calls require descriptive documentation explaining what an element or feature is for, where its origin sits, and which way axes point, encourage place- and role-based naming, and support searchable design notes so later sessions immediately understand the design's intent.
- **Self-verification by the AI model:** Built-in checks let the model verify its own work with numbers and images rather than guessing—using `check_design` (interference, keep-outs, body validity, references, and cables), `get_dof_report` (remaining degrees of freedom), `check_motion` (collisions across poses), exact measurements, and rendered 2D or 3D views.

## Tools & JavaScript API

### MCP Tools

RobotCAD exposes two kinds of MCP tools (`src/mcp/`, `src/docs/tools/`):

- **Sandboxed scripting (`query` and `edit`):** The main way an AI model works with a design. Both run deterministic JavaScript in a closed sandbox. `query` inspects, measures, renders views, or tries "what-if" experiments on a discarded copy; `edit` commits changes as a single atomic revision.
- **Direct tools:** Handle operations outside the scripting sandbox:
  - **Discovery:** `list_api`, `describe_api`, and `get_guide` browse the JavaScript API and built-in conceptual guides (`src/docs/guides/`).
  - **History and saving:** `undo`, `redo`, and `save` manage revisions and write project XML files to disk.
  - **Blueprints:** `add_blueprint` imports calibrated reference images onto a component plane.
  - **Manufacturing and exports:** `update_bom`, `edit_print_plan`, `set_part_note`, `export_print_plan` (PrusaSlicer 3MF), `export_laser` (DXF and SVG), and `export_mesh` (STL, OBJ, interactive WebGL HTML, and Gazebo SDF).

### JavaScript API

The JavaScript API (`src/api/`) is the core modeling interface. Every function is registered centrally with its typed signature, documentation, and runnable example, and the build automatically checks that no function is undocumented. Functions are grouped by domain:

- **Project and materials:** Managing folders, renaming elements and members with automatic reference updates, searching documentation and notes, and defining materials by name and colour.
- **Components and values:** Creating reusable Components, declaring parameters and dimensions, applying bulk XML updates, and selectively exposing members to parent assemblies.
- **2D sketches and constraints:** Creating planar sketches, adding 2D curves, applying geometric and algebraic constraints, inspecting degrees of freedom, and moving free values.
- **3D features, layers, and modifiers:** Organizing material and construction layers, building 3D solids, applying ordered boolean cuts and intersections, and reordering build steps.
- **Anchors and provenance labels:** Declaring analytic reference geometry and querying faces and edges by provenance label.
- **Assemblies and kinematics:** Placing instances, adding rigid mates, defining joints and poses, solving inverse kinematics, and checking motion for collisions.
- **Cables:** Defining multi-wire or jacketed cables and routing them across moving joints.
- **Views and measurement:** Measuring distances and transforms, checking bounding boxes, and rendering 2D and 3D verification images.
- **Bill of materials and print plans:** Reading stored BOM snapshots, mass properties, and print plans.
- **Maths helpers:** Vector and plane utilities for geometric calculations inside scripts.

## How Shapes Are Constructed

Designs are built from **Components**—reusable definitions (like classes, not physical parts) organized in folder namespaces. Each Component can take top-down **parameters** (fixed at instantiation) and solve continuous, unit-checked **dimensions** (`mm`, `cm`, `m`, `in`, `deg`, `rad`) through a built-in expression language.

### 2D Sketches and Operations

Solid geometry starts from planar **sketches** placed on a plane anchor (`origin.xy`, `origin.xz`, `origin.yz`, or a custom plane). Closed loops of curves form profiles, and nested loops automatically become holes.

#### Supported 2D Entities
- **Point** (`point`) — A 2D reference point.
- **Line** (`line`) — A directed straight segment.
- **Rectangle** (`rectangle`) — An axis-aligned closed loop with named corners and sides.
- **Circle** (`circle`) — A full circle by centre and radius.
- **Arc** (`arc`) — A counter-clockwise circular arc.
- **Bezier curve** (`bezier`) — A curve of any degree defined by control points.
- **Expression curve** (`expression_curve`) — An analytical parametric curve $(x(t), y(t))$ sampled to a given tolerance (for example, gear teeth).

Any entity can be marked as construction geometry so it aids constraints without forming a solid profile.

#### 2D Constraints
Sketches are solved numerically with exact derivatives and strict redundancy checking: redundant constraints are rejected. When a constraint has multiple valid solutions (such as the two sides of a tangency), RobotCAD returns labeled visual candidates to the AI model, which inspects them and chooses a branch itself—the user is never involved.

- **Geometric:** `coincident`, `point_on_curve`, `horizontal`, `vertical`, `parallel`, `perpendicular`, `tangent`, `equal`, `symmetric`, `midpoint`, `concentric`.
- **Dimensional and algebraic:** `distance`, `angle`, `radius`, `diameter`, `offset`, and general `equation` constraints (`=` or one-way `:=`).

### 3D Features, Layers, and Boolean Modifiers

Every 3D feature places its solid into a named **layer**:
- **Material layers** hold real manufactured parts assigned to a material colour. Geometry in the same layer fuses automatically, while separate layers stay distinct unless explicitly merged.
- **Construction layers** hold non-manufactured `operand` volumes (for cuts and intersections) or `keep_out` zones (checked for clearance violations).

Within a Component, child instances and layer merges run first, followed by **features and boolean modifiers in one shared build order**. For example, cutting an enclosure cavity before adding internal screw bosses lets the bosses stay and fuse cleanly with the walls.

#### Supported 3D Operations
- **Extrude** (`extrude`) — Straight, symmetric, reversed, draft-tapered, or auto-sized `through` extrusions of sketch profiles.
- **Revolve** (`revolve`) — Full or partial revolution of a profile about a sketch line or axis anchor.
- **Path Sweep** (`sweep`) — Sweeps a closed profile along a connected curve path in another sketch.
- **Loft** (`loft`) — Skins a smooth or ruled solid through ordered cross-sections on different planes, optionally ending at a point tip.
- **Fillet** (`fillet`) — Rounds outer or inner edges selected by a query anchor.
- **Chamfer** (`chamfer`) — Cuts an equal-setback bevel strip along selected edges.
- **Bevel** (`bevel`) — Slopes whole faces by tilting them about a hinge plane or planar face.
- **Boolean Modifiers** (`add_modifier`) — Ordered `cut` (subtract) and `intersect` steps using an operand layer (own or exposed by a child instance) against one or more target layers.

### Anchors

**Anchors** are a central concept in RobotCAD: they are named points, axes, planes, coordinate frames, and analytic surfaces (`cylinder`, `sphere`) that make it possible to place geometry and relate different components and points to one another. Rather than pointing at fragile faces of a built solid, analytic anchors are defined symbolically from dimensions, sketch points, and geometric transforms (`offset`, `translate`, `rotate`, `mirror`, and more). Because they do not depend on B-Rep face indices, anchors reliably anchor sketch planes, rigid mates, kinematic joints, and cable routes—and continue working even when boolean operations fuse or split faces away.

### Provenance Labels and Query Anchors

When an operation genuinely needs to target built solid topology (such as rounding an edge or sloping a face), every face carries a provenance label (`[instance/]feature:entity:role`) that survives splits, fuses, and cuts, while edges are identified by the two faces meeting along them. **Query anchors** (`faces(...)` and `edges(...)`) select faces or edges by provenance with strict expected counts, catching unexpected splits or missing features during validation.

### Encapsulation and Assemblies

RobotCAD brings software-style **encapsulation** to mechanical design. Everything inside a Component is private by default. A Component selectively publishes a clean public interface using `expose_dimension`, `expose_anchor`, `expose_layer`, and `expose_joint` (optionally renaming members or remapping a joint's zero and direction).

Parent assemblies interact with an instance strictly through its public interface:
- Positioning it with rigid **mates** (`mate_fixed`, `mate_offset_frame`, `mate_coincident`, `mate_plane_coincident`, `mate_coaxial`, `mate_point_on_line`, `mate_point_on_plane`, `mate_parallel`, `mate_distance_*`, `mate_angle_about_axis`, `mate_tangent`, `mate_symmetric`) between exposed anchors.
- Cutting matching clearance holes in surrounding parts using an instance's exposed operand layer.
- Binding template parameters or **mirroring** an instance to produce left- and right-hand parts from a single definition.

Internal sketches, helper layers, and implementation details remain hidden and can be refactored without breaking the assemblies that depend on the Component.

### Joints and Mechanisms

Open-chain kinematic **joints** (`revolute`, `prismatic`, `cylindrical`, `spherical`, `universal`, `planar`, `free`) connect rigidly mated **links** (computed automatically from mates). Articulated Components define named **poses**, support inverse kinematics (`solve_pose`), and check sampled motion paths or grids for interference and keep-out violations (`check_motion`).

### Cables

Library Components can define multi-wire or jacketed cables (`define_cable`) with datasheet bend-radius and twist limits. Routes (`add_route`) lay those cables through corner arcs and smooth curves across moving joints, recomputing dynamically at every pose and checking bend radii, twist rate, cable length, kinks, and interference.

### Blueprints

Calibrated 2D reference images (`add_blueprint`) can be placed on standard orthographic planes or custom frame anchors for visual tracing, without ever becoming solid geometry.

### Manufacturing

Each product can generate a Bill of Materials separating purchased items from manufactured parts (including mirrored and cut variants), with masses taken from declarations or read back from sliced G-code. Print Plan 3MF projects update in place so placements and slicer settings adjusted in PrusaSlicer are preserved across design edits.

## Dependencies & License

### Dependencies

- CMake and a C++20 compiler
- Qt 6
- OpenCASCADE Technology (OCCT)
- Eigen3
- GNU Bison and Flex
- lib3mf
- libzip
- PrusaSlicer (optional runtime tool for slicing exported print plans into G-code and previewing toolpaths and filament mass)

### License

RobotCAD is licensed under the **GNU General Public License, version 3 (GPLv3)** (see [LICENSE](LICENSE)).
