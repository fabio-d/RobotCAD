# joints
Joints, links, poses, exposing joints, get_mechanism, solve_pose and check_motion: designs that move.

## Mate or joint
A mate removes freedom: the two sides never move relative to each other. A joint deliberately leaves motion between
two links: a servo shaft, a hinge, a slide. "Joint" is often used loosely for a rigid attachment; if nothing should
move, it is a mate. A design is finished when its design DOF is 0; joint DOF are allowed and reported separately.

## Links
Links are computed, never declared: everything mated together, at any level of the instance tree, is one link. A
joint connects two links. get_mechanism shows the links and which bodies are in each: call it after mating, to check
that what should move together does. The link holding the Component's own origin is fixed (L0). In this version
mechanisms are open chains: a joint inside one link (both sides already mated) or one that closes a loop is rejected.

## Declaring a joint
add_joint(C, name, type, a, b, {range, motor?, doc}) relates two frame anchors. b's frame is a's frame moved by the
joint value; at value 0 the frames coincide, so put both anchors where the parts meet at the joint's zero, with Z
along the axis. Do not also mate the moving side to the fixed side: the joint places it.
```
add_joint("Servo", "shaft", "revolute", "body.shaft_frame", "horn.hub_frame",
          {range: [-90, 90], motor: true, doc: "Output shaft; 0 is mid travel, positive counter-clockwise seen from the horn"});
define_pose("Servo", "home", {shaft: 0}, "Mid travel");
```
Direction: at value 0, b's frame equals a's frame; a positive angle turns b counter-clockwise seen from the tip of
a's Z axis (right-hand rule), so b's X axis then points at +angle from a's X. Check the zero direction and sign with
measure at two poses before writing docs and remaps.
To point a frame's Z along another axis, rotate it: `rotate(f, y, 90deg)` turns Z towards +X, `rotate(f, x, -90deg)`
turns Z towards +Y; the edit reply prints the resulting axes of every new frame.
Types and their variables (degrees for angles, mm for slides):
- revolute: one angle about a's Z. prismatic: one slide along a's Z. cylindrical: angle and slide.
- spherical: yaw, pitch, roll. universal: angle_x, angle_y. planar: x, y, angle.
- free: x, y, z, yaw, pitch, roll: a robot not attached to the world (its base then has no design DOF).
A one-variable joint is set by its name (`shaft`); others by joint.variable (`base.x`). Every variable needs a range
({range: [lo, hi]} or {range: {x: [...], y: [...]}}); wheels and propellers take {unbounded: true}. `motor` is a flag; `torque` (motor
joints only) is the motor's limit, N m for angles or N for slides (a servo's stall torque from its datasheet), used by
the Gazebo export. set_joint_motor(C, joint, {motor, torque}) changes both later.
set_joint_range(C, joint, {range: [lo, hi]}) changes a range later, keeping the joint's poses and exposures.

## Encapsulated mechanisms
A Component may hide its own joint: a servo has instances `body` and `horn`, the joint `shaft` between them, and
exposes anchors on both (body mounting frames, the horn's arm frame). A parent mates one part to the servo's body and
another to its horn, and gets a working mechanism without declaring a joint: the motion comes from inside the servo.
Expose the joint so the parent can set it: expose_joint("Servo", "shaft").

A parent sees only what a Component exposes, at every level: if Main contains `head`, Main can mate and measure only
the anchors `head` exposes, and pose only the joints it exposes.

## Exposing joints with a remap
expose_joint(C, "pan_servo.shaft", {as: "pan", remap: "pan = shaft - 90deg", range: [-90, 90]}) names the joint for
C's parents, moves its zero and may turn its sign: `tilt = -(shaft - 90deg)` makes tilt 0 where the shaft is at 90
degrees, positive the other way. In the remap the joint is written by its own last name (`shaft`). The range may only
narrow the joint's range, in the exposed units.
A joint inside a mirrored instance turns the other way (get_mechanism marks it `mirrored`): a remap with a minus sign,
`fold_r = -fold`, makes one name mean the same motion on both sides (guide "mirroring"). A joint between a mirrored
frame and an ordinary one is refused, as a fixed mate is.

## Poses
A pose is a named set of joint values. Every articulated Component needs `home`: geometry, measurements, checks and
views use it unless told otherwise. Joint values are never stored otherwise.
```
define_pose("PanTiltHead", "home", {pan: 0, tilt: 0}, "Camera level, looking forward");
define_pose("PanTiltHead", "look_left_up", {pan: 60, tilt: 40}, "Turned left and raised");
define_pose("Main", "parked", {head: "look_left_up", gripper: {opening: 20}}, "...");
```
A pose may name a child instance's pose (`head: "look_left_up"`) or set its exposed joints (`gripper: {opening: 20}`).
A Component's instances' poses are usable in it by "instance.pose": in Main, `head.look_left_up` is the head's pose
with everything else at home (check_motion(Main, {path: ["home", "head.look_left_up"]})). Main has only what it
defines itself plus these (`head.home` included: Main's home may put the head elsewhere); list_poses(Main) lists both, and its joints by the names Main sees (`head.pan`).
Joints a pose does not set keep their home values. Values outside a range are rejected. list_poses shows every pose
with all its values. Poses are saved only by you: the user's view never saves one.
An instance can be pinned to one of its poses with add_instance(..., {pose: "folded"}): it is then rigid there, and
its joints are not joint DOF of the parent.

## Looking at a pose
get_mechanism, measure, render_view and check_design accept {pose: "name"} or {pose: {pan: 30}}. render_view also takes
{poses: ["home", {pan: 60, tilt: 40}]} to overlay several poses, the later ones ghosted.

## Showing the user a pose
show_pose(C, pose, {note, allow_out_of_range}) in a query opens C in the user's window at that pose (a name such as
"head.look_left_up", or values combining instances' poses and joints: {head: "look_left_up", hinge: 30}), marked
"Pose set via MCP" with your note. Use it to point at a problem check_motion found, or a pose to judge. With
allow_out_of_range it shows values beyond the ranges (what a wider range would hit). Nothing is saved. render_view
takes the same pose forms for your own images.

## Pose solving
solve_pose(C, {goals: ["arm.tip_point = target_point"], free: ["shoulder", "elbow"]}) finds joint values that bring
point anchors together (or a point to "(x, y, z)" in C's frame). It stores nothing: define a pose from the result.
Several solutions come back as candidates (elbow up, elbow down), ordered by least joint travel. An unreachable goal
is not an error: `reached` is false and `residual` says how far off it stays; `limits_hit` names joints outside their
ranges.

## Checking motion
check_motion(C, {grid: {pan: 9, tilt: 7}}) runs the interference and keep-out tests at each sample and reports, for
each problem, the region of joint values where it occurs, plus the clear range of each joint around home.
{path: ["home", "open", "home"]} interpolates between poses and reports per segment (order matters). {random: 2000,
seed: 1} samples every joint over the range this Component sees (a child's exposure may narrow it); the reply's
sampled_ranges lists them. Joints are named as this Component sees them: `head.pan` for what `head` exposes. Each sample rebuilds the geometry (typically 20-100 ms) and a script has 120 s: keep to a
few hundred samples per call. A keep-out (a construction layer with role keep_out, e.g. a camera's field of view,
made as a loft from the lens point to a rectangle: guide "sketches") is checked against parts from outside the
instance that declares it. A grid count of 1 holds that
joint at home; joints the grid does not name also stay at home. Samples can step over a narrow collision band:
after setting a joint limit from a coarse grid, check near the limit with a fine grid over a narrow range (a path
between two poses either side of the limit) or check_design at fixed values. A clear result covers the samples only: it is not a proof, and contact is not
modelled (a part pushed by another must be posed by hand or with solve_pose).
