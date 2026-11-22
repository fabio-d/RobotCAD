// RobotCAD HTML export: the viewer. Plain WebGL 2, no libraries. Needs kinematics.js and cables.js.
// MODEL is filled in by the export (api/ExportHtml.cpp); opened from the source tree it is null and a small sample
// is shown, so the page can be worked on without rebuilding.
(function () {
"use strict";

var model = (typeof MODEL !== "undefined" && MODEL) || sampleModel();
document.title = model.title || document.title;

// ---- Data -------------------------------------------------------------------------------------------------------

function bytesOf(b64) {
    var s = atob(b64), out = new Uint8Array(s.length);
    for (var i = 0; i < s.length; ++i) out[i] = s.charCodeAt(i);
    return out;
}

// Positions are 16-bit steps across the mesh's box; normals are made here from the triangles (each face of a part
// has its own vertices, so its edges stay sharp).
function decodeMesh(m) {
    var q = new Uint16Array(bytesOf(m.p).buffer), idx = new Uint32Array(bytesOf(m.i).buffer);
    var pos = new Float32Array(q.length), nrm = new Float32Array(q.length);
    for (var i = 0; i < q.length; ++i) {
        var c = i % 3;
        pos[i] = m.lo[c] + (m.hi[c] - m.lo[c]) * q[i] / 65535;
    }
    for (i = 0; i < idx.length; i += 3) {
        var a = 3 * idx[i], b = 3 * idx[i + 1], cc = 3 * idx[i + 2];
        var ux = pos[b] - pos[a], uy = pos[b + 1] - pos[a + 1], uz = pos[b + 2] - pos[a + 2];
        var vx = pos[cc] - pos[a], vy = pos[cc + 1] - pos[a + 1], vz = pos[cc + 2] - pos[a + 2];
        var nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
        for (var k = 0; k < 3; ++k) {
            var v = 3 * idx[i + k];
            nrm[v] += nx; nrm[v + 1] += ny; nrm[v + 2] += nz;
        }
    }
    return {positions: pos, normals: nrm, indices: idx, lo: m.lo, hi: m.hi};
}

function colourOf(hex) {
    var n = parseInt((hex || "#b0b0b0").slice(1), 16);
    return [(n >> 16 & 255) / 255, (n >> 8 & 255) / 255, (n & 255) / 255];
}

// ---- GL ---------------------------------------------------------------------------------------------------------

var canvas = document.getElementById("view");
var gl = canvas.getContext("webgl2", {antialias: true, preserveDrawingBuffer: true});
if (!gl) {
    document.getElementById("status").textContent = "This browser has no WebGL 2.";
    return;
}

function shader(type, src) {
    var s = gl.createShader(type);
    gl.shaderSource(s, src);
    gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
    return s;
}
function program(vs, fs) {
    var p = gl.createProgram();
    gl.attachShader(p, shader(gl.VERTEX_SHADER, vs));
    gl.attachShader(p, shader(gl.FRAGMENT_SHADER, fs));
    gl.linkProgram(p);
    if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(p));
    return p;
}
var VS = "#version 300 es\nin vec3 aPos; in vec3 aNrm; uniform mat4 uModel, uView, uProj;\n" +
    "out vec3 vN; out vec3 vP;\n" +
    "void main() { vec4 w = uModel * vec4(aPos, 1.0); vec4 e = uView * w; vP = e.xyz;\n" +
    "  vN = mat3(uView) * mat3(uModel) * aNrm; gl_Position = uProj * e; }\n";
// Lit from the eye; both sides of a face (a mirrored part's triangles wind the other way).
var FS = "#version 300 es\nprecision highp float; in vec3 vN; in vec3 vP; uniform vec3 uColour; uniform bool uOrtho; out vec4 o;\n" +
    "void main() { vec3 n = normalize(vN); vec3 e = uOrtho ? vec3(0.0, 0.0, 1.0) : normalize(-vP);\n" +
    "  if (dot(n, e) < 0.0) n = -n; float d = max(dot(n, e), 0.0);\n" +
    "  o = vec4(uColour * (0.3 + 0.7 * d) + vec3(0.12) * pow(d, 24.0), 1.0); }\n";
var PICK_FS = "#version 300 es\nprecision highp float; uniform vec3 uColour; out vec4 o; void main() { o = vec4(uColour, 1.0); }\n";
var prog = program(VS, FS), pickProg = program(VS, PICK_FS);

function upload(mesh) {
    var vao = gl.createVertexArray();
    gl.bindVertexArray(vao);
    var buffers = [];
    [mesh.positions, mesh.normals].forEach(function (data, loc) {   // locations 0 aPos, 1 aNrm
        var b = gl.createBuffer();
        buffers.push(b);
        gl.bindBuffer(gl.ARRAY_BUFFER, b);
        gl.bufferData(gl.ARRAY_BUFFER, data instanceof Float32Array ? data : new Float32Array(data), gl.STATIC_DRAW);
        gl.enableVertexAttribArray(loc);
        gl.vertexAttribPointer(loc, 3, gl.FLOAT, false, 0, 0);
    });
    var ib = gl.createBuffer();
    buffers.push(ib);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ib);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, mesh.indices instanceof Uint32Array ? mesh.indices : new Uint32Array(mesh.indices), gl.STATIC_DRAW);
    gl.bindVertexArray(null);
    return {vao: vao, count: mesh.indices.length, buffers: buffers};
}
[prog, pickProg].forEach(function (p) {
    gl.bindAttribLocation(p, 0, "aPos");
    gl.bindAttribLocation(p, 1, "aNrm");
    gl.linkProgram(p);
});

var meshes = model.meshes.map(function (m) { var d = decodeMesh(m); var g = upload(d); g.lo = d.lo; g.hi = d.hi; return g; });
var bodies = model.bodies.map(function (b) { return {name: b.name, mesh: meshes[b.mesh], link: b.link, m: b.m, colour: colourOf(b.colour)}; });

// ---- Pose -------------------------------------------------------------------------------------------------------

var values = {};       // canonical path -> internal value (rad, mm)
for (var key in model.values) values[key] = model.values[key];
var D = linkMotions(model, values);
var cables = [];       // GL meshes of the wires at the current pose
var cableNote = "";

function layCables() {
    cables.forEach(function (c) { gl.deleteVertexArray(c.vao); c.buffers.forEach(function (b) { gl.deleteBuffer(b); }); });
    cables = [];
    var failed = [];
    (model.routes || []).forEach(function (r) {
        var path = routeAtPose(r, D);
        if (!path) { failed.push(r.name); return; }
        r.wires.forEach(function (w) {
            var g = upload(wireMesh(path, w));
            g.colour = colourOf(w.colour);
            g.name = r.name + "." + w.name;
            cables.push(g);
        });
    });
    cableNote = failed.length ? "Cable " + failed.join(", ") + " cannot be laid at this pose." : "";
}

var dirty = true;
function setValues(v) {
    for (var k in v) values[k] = v[k];
    D = linkMotions(model, values);
    layCables();
    syncSliders();
    status(picked);
    dirty = true;
}

// ---- Camera (as the app's 3D view: Z up, left drag orbits, right or middle drag pans, wheel zooms) ---------------

var cam = {right: [1, 0, 0], up: [0, 0, 1], back: [0, -1, 0], target: [0, 0, 0], distance: 100, ortho: false, view: ""};
var kHalfFov = 25 * Math.PI / 180;

function setAxes(right, up, back) { cam.right = right; cam.up = up; cam.back = back; }
function viewAngles(yawDeg, pitchDeg) {
    var y = yawDeg * Math.PI / 180, p = pitchDeg * Math.PI / 180;
    var back = [Math.sin(y) * Math.cos(p), -Math.cos(y) * Math.cos(p), Math.sin(p)];
    var right = v3unit(v3cross([0, 0, 1], back));
    setAxes(right, v3cross(back, right), back);
}
var VIEWS = {
    front: [[1, 0, 0], [0, 0, 1], [0, -1, 0]], back: [[-1, 0, 0], [0, 0, 1], [0, 1, 0]],
    right: [[0, 1, 0], [0, 0, 1], [1, 0, 0]], left: [[0, -1, 0], [0, 0, 1], [-1, 0, 0]],
    top: [[1, 0, 0], [0, 1, 0], [0, 0, 1]], bottom: [[1, 0, 0], [0, -1, 0], [0, 0, -1]]
};
function standardView(name) {
    if (name === "iso") viewAngles(-45, 30);
    else setAxes.apply(null, VIEWS[name]);
    cam.view = name;
    fit();
}

function sceneBox() {
    var lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
    bodies.forEach(function (b) {
        var M = m4mul(D[b.link], b.m);
        for (var c = 0; c < 8; ++c) {
            var p = m4point(M, [c & 1 ? b.mesh.hi[0] : b.mesh.lo[0], c & 2 ? b.mesh.hi[1] : b.mesh.lo[1], c & 4 ? b.mesh.hi[2] : b.mesh.lo[2]]);
            for (var k = 0; k < 3; ++k) { lo[k] = Math.min(lo[k], p[k]); hi[k] = Math.max(hi[k], p[k]); }
        }
    });
    if (lo[0] > hi[0]) return [[-10, -10, -10], [10, 10, 10]];
    return [lo, hi];
}
function fit() {
    var box = sceneBox(), lo = box[0], hi = box[1];
    cam.target = v3scale(v3add(lo, hi), 0.5);
    var aspect = canvas.clientWidth / Math.max(1, canvas.clientHeight), tv = Math.tan(kHalfFov), th = tv * aspect;
    var d = 0;
    for (var i = 0; i < 8; ++i) {
        var v = v3sub([i & 1 ? hi[0] : lo[0], i & 2 ? hi[1] : lo[1], i & 4 ? hi[2] : lo[2]], cam.target);
        var x = Math.abs(v3dot(v, cam.right)) * 1.08, y = Math.abs(v3dot(v, cam.up)) * 1.08;
        d = Math.max(d, Math.max(x / th, y / tv) + v3dot(v, cam.back));
    }
    cam.distance = Math.max(d, 1e-3);
    dirty = true;
    syncButtons();
}

function viewMatrix() {
    var R = cam.right, U = cam.up, B = cam.back, eye = v3add(cam.target, v3scale(B, cam.distance));
    return [R[0], U[0], B[0], 0, R[1], U[1], B[1], 0, R[2], U[2], B[2], 0, -v3dot(R, eye), -v3dot(U, eye), -v3dot(B, eye), 1];
}
function projMatrix() {
    var aspect = canvas.width / Math.max(1, canvas.height);
    var box = sceneBox(), size = v3norm(v3sub(box[1], box[0])) + cam.distance;
    var near = cam.ortho ? -size : Math.max(cam.distance / 1000, cam.distance - size), far = cam.distance + size;
    if (cam.ortho) {
        var h = cam.distance * Math.tan(kHalfFov), w = h * aspect;
        return [1 / w, 0, 0, 0, 0, 1 / h, 0, 0, 0, 0, -2 / (far - near), 0, 0, 0, -(far + near) / (far - near), 1];
    }
    var f = 1 / Math.tan(kHalfFov);
    return [f / aspect, 0, 0, 0, 0, f, 0, 0, 0, 0, (far + near) / (near - far), -1, 0, 0, 2 * far * near / (near - far), 0];
}

// ---- Drawing ----------------------------------------------------------------------------------------------------

function resize() {
    var r = window.devicePixelRatio || 1, w = Math.round(canvas.clientWidth * r), h = Math.round(canvas.clientHeight * r);
    if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; dirty = true; }
}

function drawAll(p, pickColours) {
    gl.useProgram(p);
    gl.uniformMatrix4fv(gl.getUniformLocation(p, "uView"), false, new Float32Array(viewMatrix()));
    gl.uniformMatrix4fv(gl.getUniformLocation(p, "uProj"), false, new Float32Array(projMatrix()));
    var oLoc = gl.getUniformLocation(p, "uOrtho");
    if (oLoc) gl.uniform1i(oLoc, cam.ortho ? 1 : 0);
    var uModel = gl.getUniformLocation(p, "uModel"), uColour = gl.getUniformLocation(p, "uColour");
    var all = bodies.concat(cables), id = 0;
    all.forEach(function (b) {
        ++id;
        gl.uniformMatrix4fv(uModel, false, new Float32Array(b.mesh ? m4mul(D[b.link], b.m) : m4identity()));
        gl.uniform3fv(uColour, pickColours ? [(id & 255) / 255, (id >> 8 & 255) / 255, (id >> 16 & 255) / 255] : b.colour);
        var g = b.mesh || b;
        gl.bindVertexArray(g.vao);
        gl.drawElements(gl.TRIANGLES, g.count, gl.UNSIGNED_INT, 0);
    });
    gl.bindVertexArray(null);
    return all;
}

function frame() {
    resize();
    if (dirty) {
        dirty = false;
        gl.viewport(0, 0, canvas.width, canvas.height);
        gl.clearColor(0.93, 0.94, 0.95, 1);
        gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
        gl.enable(gl.DEPTH_TEST);
        drawAll(prog, false);
    }
    requestAnimationFrame(frame);
}

// What is under a pixel: everything drawn once more in colours that number it.
function pick(x, y) {
    var r = window.devicePixelRatio || 1, px = Math.round(x * r), py = canvas.height - Math.round(y * r);
    var fb = gl.createFramebuffer(), tex = gl.createRenderbuffer(), depth = gl.createRenderbuffer();
    gl.bindRenderbuffer(gl.RENDERBUFFER, tex);
    gl.renderbufferStorage(gl.RENDERBUFFER, gl.RGBA8, canvas.width, canvas.height);
    gl.bindRenderbuffer(gl.RENDERBUFFER, depth);
    gl.renderbufferStorage(gl.RENDERBUFFER, gl.DEPTH_COMPONENT24, canvas.width, canvas.height);
    gl.bindFramebuffer(gl.FRAMEBUFFER, fb);
    gl.framebufferRenderbuffer(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.RENDERBUFFER, tex);
    gl.framebufferRenderbuffer(gl.FRAMEBUFFER, gl.DEPTH_ATTACHMENT, gl.RENDERBUFFER, depth);
    gl.viewport(0, 0, canvas.width, canvas.height);
    gl.clearColor(0, 0, 0, 1);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    var all = drawAll(pickProg, true), px4 = new Uint8Array(4);
    gl.readPixels(px, py, 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, px4);
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.deleteFramebuffer(fb);
    gl.deleteRenderbuffer(tex);
    gl.deleteRenderbuffer(depth);
    dirty = true;
    var id = px4[0] | px4[1] << 8 | px4[2] << 16;
    return id ? all[id - 1] : null;
}

// ---- Mouse ------------------------------------------------------------------------------------------------------

var drag = null;
canvas.addEventListener("contextmenu", function (e) { e.preventDefault(); });
canvas.addEventListener("mousedown", function (e) { drag = {x: e.clientX, y: e.clientY, button: e.button, moved: false}; });
window.addEventListener("mouseup", function (e) {
    if (drag && !drag.moved && drag.button === 0) {
        var rect = canvas.getBoundingClientRect(), hit = pick(e.clientX - rect.left, e.clientY - rect.top);
        status(hit ? hit.name : "");
    }
    drag = null;
});
window.addEventListener("mousemove", function (e) {
    if (!drag) return;
    var dx = e.clientX - drag.x, dy = e.clientY - drag.y;
    if (!drag.moved && Math.abs(dx) + Math.abs(dy) < 3) return;
    drag.moved = true;
    drag.x = e.clientX;
    drag.y = e.clientY;
    if (drag.button === 0) {   // orbit: about Z (the world's up), then about the camera's right
        var yaw = -dx * 0.01, pitch = -dy * 0.01, Z = [0, 0, 1];
        cam.right = rotateAbout(cam.right, Z, yaw);
        cam.up = rotateAbout(cam.up, Z, yaw);
        cam.back = rotateAbout(cam.back, Z, yaw);
        var up = rotateAbout(cam.up, cam.right, pitch), back = rotateAbout(cam.back, cam.right, pitch);
        if (Math.abs(back[2]) < 0.9999) { cam.up = up; cam.back = back; }
    } else {   // pan: the point under the cursor follows it
        var s = 2 * cam.distance * Math.tan(kHalfFov) / Math.max(1, canvas.clientHeight);
        cam.target = v3add(cam.target, v3add(v3scale(cam.right, -dx * s), v3scale(cam.up, dy * s)));
    }
    cam.view = "";
    syncButtons();
    dirty = true;
});
canvas.addEventListener("wheel", function (e) {
    e.preventDefault();
    cam.distance *= Math.pow(1.001, e.deltaMode === 1 ? e.deltaY * 33 : e.deltaY);
    dirty = true;
}, {passive: false});

// ---- Tool bar (the app's View tool bar: Ortho, then Fit all and the standard views, in its order) ----------------

// The app's own icon files (src/icons/*.svg), put in by the export; the template opened as it is has text instead.
var icons = (typeof ICONS !== "undefined" && ICONS) || {};

var bar = document.getElementById("tools"), buttons = {};
function button(name, tip, act, text) {
    var b = document.createElement("button");
    var file = name === "ortho" || name === "fit" ? name : "view-" + name;
    if (icons[file]) b.innerHTML = icons[file];
    else b.textContent = text;
    b.title = tip;
    b.onclick = act;
    bar.appendChild(b);
    buttons[name] = b;
}
button("ortho", "Orthographic projection instead of perspective (5)", function () { cam.ortho = !cam.ortho; syncButtons(); dirty = true; }, "Ortho");
bar.appendChild(document.createTextNode(" "));
button("fit", "Frame the whole Component (F)", fit, "Fit");
[["iso", "Iso", "1"], ["front", "Front", "2"], ["back", "Back", "Ctrl+2"], ["left", "Left", "Ctrl+4"], ["right", "Right", "4"],
 ["top", "Top", "3"], ["bottom", "Bottom", "Ctrl+3"]].forEach(function (v) {
    button(v[0], v[1] + " view (" + v[2] + ")", function () { standardView(v[0]); }, v[1]);
});
function syncButtons() {
    for (var n in buttons) buttons[n].className = (n === "ortho" ? cam.ortho : n === cam.view) ? "on" : "";
}
window.addEventListener("keydown", function (e) {
    if (e.target.tagName === "INPUT" || e.target.tagName === "SELECT") return;
    var keys = {"1": "iso", "2": e.ctrlKey ? "back" : "front", "3": e.ctrlKey ? "bottom" : "top", "4": e.ctrlKey ? "left" : "right"};
    if (keys[e.key]) { standardView(keys[e.key]); e.preventDefault(); }
    else if (e.key === "5") buttons.ortho.onclick();
    else if (e.key === "f" || e.key === "F") fit();
});

// ---- Pose panel (as the app's Motion panel: one pose chooser, then one slider per joint) ------------------------

var side = document.getElementById("side"), sliders = [], chooser = null, shownPose = model.pose || "", picked = "";
function status(text) {
    picked = text;
    document.getElementById("status").textContent = [text, cableNote].filter(function (t) { return t; }).join("  ");
}

function animateTo(target) {
    var from = {}, t0 = performance.now();
    for (var k in target) from[k] = values[k] === undefined ? target[k] : values[k];
    function step(now) {
        var u = Math.min(1, (now - t0) / 600);
        u = u * u * (3 - 2 * u);
        var v = {};
        for (var k in target) v[k] = from[k] + u * (target[k] - from[k]);
        setValues(v);
        if (u < 1) requestAnimationFrame(step);
    }
    requestAnimationFrame(step);
}

function buildPanel() {
    if (!model.variables.length) {
        side.textContent = "No joints: nothing moves.";
        return;
    }
    var row = document.createElement("div");
    row.appendChild(document.createTextNode("Pose "));
    chooser = document.createElement("select");
    var custom = document.createElement("option");
    custom.textContent = "(custom)";
    custom.value = "";
    chooser.appendChild(custom);
    model.poses.forEach(function (p, i) {
        var o = document.createElement("option");
        o.textContent = p.name;
        o.value = String(i);
        o.title = p.doc || "";
        chooser.appendChild(o);
    });
    chooser.onchange = function () {
        if (chooser.value === "") return;
        var p = model.poses[+chooser.value];
        shownPose = p.name;
        animateTo(p.values);
    };
    row.appendChild(chooser);
    side.appendChild(row);
    model.variables.forEach(function (v) {
        var f = v.angle ? 180 / Math.PI : 1;
        var label = document.createElement("div");
        label.textContent = v.label;
        label.title = v.doc || "";
        var s = document.createElement("input");
        s.type = "range";
        s.min = v.lo * f;
        s.max = v.hi * f;
        s.step = 0.1;
        var out = document.createElement("span");
        s.oninput = function () {
            var x = {};
            x[v.path] = v.scale * (+s.value / f) + v.offset;
            shownPose = "";
            setValues(x);
        };
        var line = document.createElement("div");
        line.appendChild(s);
        line.appendChild(out);
        side.appendChild(label);
        side.appendChild(line);
        sliders.push({v: v, input: s, out: out, f: f});
    });
}
function syncSliders() {
    sliders.forEach(function (s) {
        var x = (values[s.v.path] - s.v.offset) / s.v.scale * s.f;
        if (document.activeElement !== s.input) s.input.value = x;
        s.out.textContent = " " + x.toFixed(1) + (s.v.angle ? " deg" : " mm");
    });
    if (chooser) {
        var i = -1;
        model.poses.forEach(function (p, k) { if (p.name === shownPose) i = k; });
        chooser.value = i < 0 ? "" : String(i);
    }
}

buildPanel();
layCables();
syncSliders();
status("");
resize();
standardView("iso");
requestAnimationFrame(frame);

// ---- A sample, when the template is opened as it is ------------------------------------------------------------

function sampleModel() {
    // Two boxes: one fixed, one on a revolute joint about Z at x = 10.
    function box(lo, hi) {
        var p = [], i = [];
        for (var f = 0; f < 6; ++f) {
            var ax = f >> 1, sgn = f & 1, u = (ax + 1) % 3, w = (ax + 2) % 3, base = p.length / 3;
            for (var k = 0; k < 4; ++k) {
                var c = [0, 0, 0];
                c[ax] = sgn ? 65535 : 0;
                c[u] = (k & 1) ? 65535 : 0;
                c[w] = (k & 2) ? 65535 : 0;
                p.push(c[0], c[1], c[2]);
            }
            if (sgn) i.push(base, base + 1, base + 3, base, base + 3, base + 2);
            else i.push(base, base + 3, base + 1, base, base + 2, base + 3);
        }
        function b64(arr) { var s = "", b = new Uint8Array(arr.buffer); for (var j = 0; j < b.length; ++j) s += String.fromCharCode(b[j]); return btoa(s); }
        return {lo: lo, hi: hi, p: b64(new Uint16Array(p)), i: b64(new Uint32Array(i))};
    }
    var I = m4identity();
    return {
        title: "Sample (template opened as it is)", pose: "home",
        meshes: [box([-10, -10, -2], [10, 10, 0]), box([10, -2, 0], [40, 2, 4])],
        bodies: [{name: "base/plate", mesh: 0, link: 0, colour: "#8899aa", m: I}, {name: "arm/bar", mesh: 1, link: 1, colour: "#d08040", m: I}],
        links: [{name: "L0"}, {name: "L1"}],
        joints: [{name: "pivot", type: "revolute", vars: ["pivot"], q0: [0], frame: m4translate(10, 0, 0)}],
        tree: [{link: 1, from: 0, joint: 0, forward: true}],
        variables: [{path: "pivot", label: "pivot", angle: true, lo: -Math.PI / 2, hi: Math.PI / 2, scale: 1, offset: 0}],
        values: {pivot: 0},
        poses: [{name: "home", values: {pivot: 0}}, {name: "up", values: {pivot: 1}}],
        routes: []
    };
}
})();
