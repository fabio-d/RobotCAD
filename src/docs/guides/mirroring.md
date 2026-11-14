# mirroring
Left- and right-hand parts: mirrored instances, mirrored frames, mirror(), and what not to mirror.

## When to use it
A mirrored instance is the **mirror image** of a Component: the left-hand version of a right-hand part. Use it when
the other side needs a part that is the mirror image of this one and cannot be made by turning it. Write the
Component once; an edit to it changes both sides.

- A part that is symmetric (its own mirror image) is never mirrored: turn it (mate it with another frame) and it is
  the same part.
- Bought parts (servos, boards, bearings, screws) have no mirror image you can buy. Do not mirror them, and do not
  mirror an assembly that contains them: mirror only the parts you make (printed, machined), and place the bought
  parts on them with mirrored frames (below, "Hanging ordinary parts on a mirrored one").
- Two sides that must differ in more than handedness are two Components (a copy, then edit it).

## Making one
    add_instance(C, "bracket_r", "arm::Bracket", {mirror: "origin.xz", doc: "Right bracket"});

`mirror` names a plane of the **child's own origin frame**: "origin.xy", "origin.xz" or "origin.yz". There is no
default. The child's geometry, anchors and joints are reflected across that plane in the child's frame, and then the
instance is placed by its mates like any other. Any of the three planes gives the same shape (they differ by a turn
about the plane's normal); pick the one that makes the mates simplest, usually the plane across which "the other
side" lies in the child's own frame (a part built with +Y outward: origin.xz).

The reply says what mirroring means for that instance. The outline shows a mirror mark on it.

## Mirrored frames (the part that is easy to get wrong)
A frame is right-handed: z = x cross y. The mirror image of a frame is **left-handed**: its z is the opposite of
x cross y. Every frame of a mirrored instance, its origin included, is such a **mirrored frame**. The engine does not
flip an axis to repair it: each axis is the true mirror image of the original one, so the docs you wrote for the
Component's frames ("X along the arm, Z up") stay true on the mirrored side.

- list_anchors marks them `mirrored: true`.
- Points, axes and planes have no handedness: a mirrored instance's points are mirrored positions, its axes and plane
  normals mirrored directions, and they mate with anything as usual.
- `translate`, `rotate` and the members `.x .y .z .xy .xz .yz .origin` work on mirrored frames as on any frame.
  `rotate(F, z, a)` turns by a about F's z axis by the right-hand rule in space, which is clockwise in a
  mirrored frame's own terms (from its x towards its -y).

**A fixed mate (mate_fixed, mate_offset_frame) or a joint between a mirrored frame and an ordinary one is
impossible**: no rigid placement turns a left hand into a right hand. It is refused, with two ways out:

1. Mate it to a mirrored frame: declare the mirror image of an ordinary frame with `mirror(frame, plane)` and use that.
   For a symmetric design this is the natural form: the right mount is the left mount mirrored about the mid-plane.

       declare_anchor("Main", "right_mount_frame", "frame", "mirror(left_mount_frame, origin.xz)",
                      "Right mount: left_mount_frame mirrored about the XZ mid-plane (a mirrored frame)");
       add_constraint("Main", mate_fixed("bracket_r.mount_frame", "right_mount_frame"));

   Then bracket_r is exactly the mirror image of the left bracket about that plane.
2. Mate with anchors that have no handedness: points, axes and planes (for example mate_coincident on the origins,
   mate_coaxial on an axis, mate_parallel on a plane), as many as it takes to remove the 6 DOF.

## mirror(anchor, plane)
The mirror image of any anchor about any plane, in the anchor vocabulary: `mirror(A, P)`. P is a plane: a plane
anchor, `origin.xz`, a frame's plane like `hip_servo.arm_seat_frame.xz`, an `offset(...)`. A frame becomes mirrored;
mirroring a mirrored frame gives an ordinary frame again. Points, axes and planes are simply reflected.

Which plane: the one the two sides are mirror images about. Mirroring a frame about one of its OWN planes keeps its
origin and reverses one axis: `mirror(F, F.xz)` is F with its y reversed, `mirror(F, F.xy)` F with its z reversed.

## Hanging ordinary parts on a mirrored one
A mirrored printed part often carries bought parts (a servo in its pocket, a pin in its socket). Those stay ordinary,
right-handed parts, so mirror the mirrored part's frame back before mating, about the mirrored part's own mid-plane:

    declare_anchor(L, "servo_seat", "frame", "mirror(yoke.shoulder_servo_frame, yoke.hip_horn_seat_frame.yz)",
                   "yoke.shoulder_servo_frame mirrored back about the yoke's own mid-plane: where the servo sits");
    add_constraint(L, mate_fixed("shoulder_servo.bottom_frame", "servo_seat"));

The servo is then exactly where it would be in a hand-made right-hand yoke, and is not mirrored.

**Holes for bought parts belong to the assembly, not to the mirrored part.** Cut the servo's pocket, its screw holes
and a pin's socket in the parent, with the bought part's own clearance layers as the operand
(`add_modifier(L, "servo_screw_holes", "cut", "shoulder_servo.screw_clearance", ["yoke.body"], ...)`). Then the
holes follow the bought part wherever it sits, and the mirrored part never carries holes drawn for the other side's
handedness. Holes drawn inside the mirrored Component are mirrored with it: right only for features that are
themselves symmetric about the bought part.

## Joints inside a mirrored instance
The same joint value gives the mirror image of the original motion. Seen from outside, a revolute joint turns
**clockwise** about its reported axis: get_mechanism marks such joints `mirrored` and gives the axis. The engine does
not compensate. When you expose the joint, choose the sign so that one name means the same motion on both sides:

    expose_joint(C, "bracket_r.fold", {as: "fold_r", remap: "fold_r = -fold"});

Check it: pose both sides with the same value and measure that they moved alike (or as mirror images, if that is the
convention you want); say the convention in the joint's doc.

## Names
The same member names exist on both sides, so a name that mentions a side is wrong on one of them. Name members by
their role: `inboard_hole`, `outer_flange`, `rear_mount`, not `left_hole`. Only words for the mirrored direction go
wrong: in a left-right mirror, front/back and top/bottom stay true. Put the side in the **instance** name:
`bracket_l`, `bracket_r`. Do this from the start in any Component that may be mirrored later.

## A different part
A mirrored instance is a different manufactured part from its Component [MIR-1]. export_mesh marks it "(mirrored)"
and writes the mirrored solid (an STL of the right-hand part is the right-hand part). Count it separately in a parts
list.

## Checking
- list_anchors on the parent: the frames you derived with mirror() say `mirrored: true`.
- measure points that tell the sides apart (a hole that is only on one side of the part).
- get_mechanism: the mirrored joints, their axes and the clockwise note.
- render_view: the two sides look like mirror images.
