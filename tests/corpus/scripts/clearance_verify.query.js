// A point in the middle of the left plate, on the left screw's axis: inside a hole, so away from the plate.
// The same point on the right plate is inside solid metal.
const M = "demo::Mount";
const hole = measure(M, "servo.screw_left_axis.origin", {instance: "left_plate"});
const plain = measure("demo::Plate", "translate(origin, 15mm, 20mm, 2.5mm)", {layer: "solid"});
return [hole.min_distance > 1.5 && hole.min_distance < 2.6, plain.min_distance].join(",");
