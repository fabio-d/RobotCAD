const cd = check_design("shapes::Cylinder");
const top = list_anchors("shapes::Cylinder").find(a => a.name === "top_frame");
return [cd.problems.length, cd.parts, top.origin[2]].join(",");
