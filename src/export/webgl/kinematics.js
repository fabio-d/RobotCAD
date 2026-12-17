// RobotCAD HTML export: how the links move with the joint values (open chains only; closed loops are not supported yet).
// No DOM: the WebGL test (tests/sandbox) runs this file in QJSEngine against the C++ solver.
//
// Keep in sync with the joint composition in ComponentSystem::addJoint (src/eval/ComponentSystem.cpp):
// translations along anchor a's axes, then rotations about the turned axes.
//
// Matrices are 4x4, column-major arrays of 16 numbers (as WebGL takes them).

function m4identity() { return [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]; }

function m4mul(a, b) {
    var o = new Array(16);
    for (var c = 0; c < 4; ++c)
        for (var r = 0; r < 4; ++r)
            o[c * 4 + r] = a[r] * b[c * 4] + a[4 + r] * b[c * 4 + 1] + a[8 + r] * b[c * 4 + 2] + a[12 + r] * b[c * 4 + 3];
    return o;
}

// Inverse of an affine matrix (the 3x3 part may be a reflection).
function m4inverse(m) {
    var a = m[0], b = m[4], c = m[8], d = m[1], e = m[5], f = m[9], g = m[2], h = m[6], k = m[10];
    var A = e * k - f * h, B = f * g - d * k, C = d * h - e * g;
    var det = a * A + b * B + c * C;
    var i00 = A / det, i01 = (c * h - b * k) / det, i02 = (b * f - c * e) / det;
    var i10 = B / det, i11 = (a * k - c * g) / det, i12 = (c * d - a * f) / det;
    var i20 = C / det, i21 = (b * g - a * h) / det, i22 = (a * e - b * d) / det;
    var tx = m[12], ty = m[13], tz = m[14];
    return [i00, i10, i20, 0, i01, i11, i21, 0, i02, i12, i22, 0,
            -(i00 * tx + i01 * ty + i02 * tz), -(i10 * tx + i11 * ty + i12 * tz), -(i20 * tx + i21 * ty + i22 * tz), 1];
}

function m4point(m, p) {
    return [m[0] * p[0] + m[4] * p[1] + m[8] * p[2] + m[12], m[1] * p[0] + m[5] * p[1] + m[9] * p[2] + m[13],
            m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + m[14]];
}

function m4vector(m, v) {
    return [m[0] * v[0] + m[4] * v[1] + m[8] * v[2], m[1] * v[0] + m[5] * v[1] + m[9] * v[2], m[2] * v[0] + m[6] * v[1] + m[10] * v[2]];
}

function m4translate(x, y, z) { return [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, y, z, 1]; }
function m4rotZ(t) { var c = Math.cos(t), s = Math.sin(t); return [c, s, 0, 0, -s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]; }
function m4rotY(t) { var c = Math.cos(t), s = Math.sin(t); return [c, 0, -s, 0, 0, 1, 0, 0, s, 0, c, 0, 0, 0, 0, 1]; }
function m4rotX(t) { var c = Math.cos(t), s = Math.sin(t); return [1, 0, 0, 0, 0, c, s, 0, 0, -s, c, 0, 0, 0, 0, 1]; }

// Where anchor a's frame goes at joint values q, in a's own coordinates (b's frame lies on the moved one).
function jointMotion(type, q) {
    var m = m4identity();
    if (type === "revolute") m = m4rotZ(q[0]);
    else if (type === "prismatic") m = m4translate(0, 0, q[0]);
    else if (type === "cylindrical") m = m4mul(m4translate(0, 0, q[1]), m4rotZ(q[0]));
    else if (type === "spherical") m = m4mul(m4mul(m4rotZ(q[0]), m4rotY(q[1])), m4rotX(q[2]));
    else if (type === "universal") m = m4mul(m4rotX(q[0]), m4rotY(q[1]));
    else if (type === "planar") m = m4mul(m4translate(q[0], q[1], 0), m4rotZ(q[2]));
    else if (type === "free") m = m4mul(m4mul(m4mul(m4translate(q[0], q[1], q[2]), m4rotZ(q[3])), m4rotY(q[4])), m4rotX(q[5]));
    return m;
}

// Each link's move from the exported pose (identity there), at joint values `values` (canonical path -> internal
// value, rad or mm). A joint takes link b along with a: K = Fa M(q) M(q0)^-1 Fa^-1, Fa its anchor a's frame where
// it was exported. `model.tree` lists, outward from the fixed link, each link and the joint that carries it.
function linkMotions(model, values) {
    var D = [];
    for (var i = 0; i < model.links.length; ++i) D.push(m4identity());
    for (var k = 0; k < model.tree.length; ++k) {
        var step = model.tree[k], j = model.joints[step.joint];
        var q = [];
        for (var v = 0; v < j.vars.length; ++v) {
            var x = values[j.vars[v]];
            q.push(x === undefined ? j.q0[v] : x);
        }
        var K = m4mul(m4mul(j.frame, jointMotion(j.type, q)), m4mul(m4inverse(jointMotion(j.type, j.q0)), m4inverse(j.frame)));
        D[step.link] = m4mul(D[step.from], step.forward ? K : m4inverse(K));
    }
    return D;
}
