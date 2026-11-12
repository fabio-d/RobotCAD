// The stack as one body: the parent merges the two exposed PLA layers [LAY-6, KRN-2].
expose_layer("shapes::Cylinder", "solid");
expose_layer("shapes::Cone", "solid");
declare_layer("shapes::Stack", "solid", "material", "materials::plastics::PLA", "The stack as one body",
              {merge: ["cyl.solid", "cone.solid"]});
const d = check_design("shapes::Stack");
return d.bodies + "," + d.problems.length;
