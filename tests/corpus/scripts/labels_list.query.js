// Sorted labels of every face of every body of a Component, one body per line.
const C = __COMPONENT__;
return list_labels(C).map(b => b.body + ": " + b.faces.map(f => f.labels.join("+")).sort().join(", ")).join("\n");
